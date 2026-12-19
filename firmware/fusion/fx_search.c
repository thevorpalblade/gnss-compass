#include "fx_search.h"

#include <math.h>
#include <stdlib.h>

#ifdef FX_ON_PICO
#define FX_HOT __attribute__((noinline, section(".time_critical.fx_search")))   /* RAM, not XIP flash */
#else
#define FX_HOT
#endif

#define PI 3.14159265358979323846
#define ONE (1 << FXS_FBITS)
#define MASK (ONE - 1)
#define HALF (ONE / 2)

static uint32_t sum[FXS_NCELL];              /* the stack's sum of per-epoch mean-square residuals */
static int32_t qtab[FXS_NTILT][FXS_MAXDD];   /* per tilt row: phi - L sinT gU (+ rounding), 1/(ONE * 2^14) cycle */
static uint8_t minbits[(FXS_NCELL + 7) / 8];

static double rad(double d) { return d * (PI / 180.0); }

void fxs_init(fxs_cfg_t *c, double baseline_m, int min_dd, double stack_agree_ratio) {
    c->baseline_m = baseline_m;
    c->min_dd = min_dd;
    c->stack_agree_ratio = stack_agree_ratio;
    for (int a = 0; a < FXS_NAZ; a++) {
        double A = rad(a * FXS_STEP_DEG);
        c->sin_azd[a] = sin(A);
        c->cos_azd[a] = cos(A);
        c->sin_az[a] = (int32_t)lrint(c->sin_azd[a] * 16384.0);
        c->cos_az[a] = (int32_t)lrint(c->cos_azd[a] * 16384.0);
    }
    for (int t = 0; t < FXS_NTILT; t++) {
        double T = rad(FXS_TILT0_DEG + t * FXS_STEP_DEG);
        c->sin_td[t] = sin(T);
        c->cos_td[t] = cos(T);
        c->cos_t[t] = (int32_t)lrint(c->cos_td[t] * 16384.0);
        c->sin_t[t] = (int32_t)lrint(c->sin_td[t] * 16384.0);
    }
    c->cos_far = cos(rad(2 * FXS_STEP_DEG + 1e-6));
}

void fxs_cell_unit(int cell, double u[3]) {
    double A = rad((cell / FXS_NTILT) * FXS_STEP_DEG), T = rad(FXS_TILT0_DEG + (cell % FXS_NTILT) * FXS_STEP_DEG);
    u[0] = cos(T) * sin(A);
    u[1] = cos(T) * cos(A);
    u[2] = sin(T);
}

/* compass.search.window_mask, per axis */
static void window_masks(const fxs_window_t *w, uint8_t maz[FXS_NAZ], uint8_t mt[FXS_NTILT]) {
    for (int a = 0; a < FXS_NAZ; a++) {
        double d = fmod(a * FXS_STEP_DEG - w->az + 180.0, 360.0);
        if (d < 0) d += 360.0;
        maz[a] = fabs(d - 180.0) <= w->ha;
    }
    for (int t = 0; t < FXS_NTILT; t++) mt[t] = fabs(FXS_TILT0_DEG + t * FXS_STEP_DEG - w->tilt) <= w->ht;
}

/* One epoch's mean-square fractional residual, added to sum (or replacing it when first); returns the cell of its
 * own minimum inside the window, and its value in *minv. Integer only: the geometry in 1/(ONE * 16) cycle against Q14 azimuth tables gives,
 * per azimuth, p = L (gE sinA + gN cosA) in 1/ONE cycle; per tilt row, q = phi - L sinT gU (+ rounding) in
 * 1/(ONE * 2^14) cycle, so the inner loop is q - cosT * p, whose fractional cycle is its low 22 bits: shift them to
 * the top, sign-extend back down. Azimuth is the outer loop so only one row of p is held (qtab is the smaller
 * table), and cells outside the window are skipped: nothing reads them (find_minima and the scans stay inside). */
#define SH 14
#define UP (32 - SH - FXS_FBITS)
static FX_HOT int epoch_surface(const fxs_cfg_t *c, const fxs_epoch_t *e, const uint8_t *maz, const uint8_t *mt,
                                int first, uint32_t *minv) {
    static int32_t ph[FXS_MAXDD], ge[FXS_MAXDD], gn[FXS_MAXDD], gu[FXS_MAXDD];   /* off core 1's stack */
    static int16_t p[FXS_MAXDD];
    int n = e->n;
    double s = c->baseline_m * ONE;
    for (int k = 0; k < n; k++) {
        ph[k] = (int32_t)lrint((e->phi[k] - floor(e->phi[k])) * ONE) & MASK;
        ge[k] = (int32_t)lrint(s * 16.0 * e->g[k][0]);
        gn[k] = (int32_t)lrint(s * 16.0 * e->g[k][1]);
        gu[k] = (int32_t)lrint(s * e->g[k][2]);
    }
    for (int t = 0; t < FXS_NTILT; t++) {
        if (!mt[t]) continue;
        int32_t st = c->sin_t[t];
        for (int k = 0; k < n; k++) qtab[t][k] = (ph[k] << SH) - st * gu[k] + (1 << (SH - 1));
    }
    int best = 0;
    uint32_t bv = UINT32_MAX;
    for (int a = 0; a < FXS_NAZ; a++) {
        if (!maz[a]) continue;
        int32_t sa = c->sin_az[a], ca = c->cos_az[a];
        for (int k = 0; k < n; k++) p[k] = (int16_t)((ge[k] * sa + gn[k] * ca + (1 << 17)) >> 18);
        for (int t = 0; t < FXS_NTILT; t++) {
            if (!mt[t]) continue;
            int32_t ct = c->cos_t[t];
            const int32_t *q = qtab[t];
            uint32_t acc = 0;
            int k = 0;
            for (; k + 1 < n; k += 2) {      /* unrolled by two: the loop overhead is a third of the work */
                int32_t r0 = (int32_t)((uint32_t)(q[k] - ct * p[k]) << UP) >> (32 - FXS_FBITS);
                int32_t r1 = (int32_t)((uint32_t)(q[k + 1] - ct * p[k + 1]) << UP) >> (32 - FXS_FBITS);
                acc += (uint32_t)(r0 * r0) + (uint32_t)(r1 * r1);
            }
            if (k < n) {
                int32_t r = (int32_t)((uint32_t)(q[k] - ct * p[k]) << UP) >> (32 - FXS_FBITS);
                acc += (uint32_t)(r * r);
            }
            int cell = a * FXS_NTILT + t;
            uint32_t m = n ? acc / (uint32_t)n : 0;
            sum[cell] = first ? m : sum[cell] + m;
            if (m < bv || (m == bv && cell < best)) {
                bv = m;
                best = cell;
            }
        }
    }
    *minv = bv;
    return best;
}

void fxs_make_rot(const double M[3][3], const double u1[3], fxs_rot_t *r) {
    double a1 = atan2(u1[1], u1[0]);
    r->c1 = cos(a1), r->s1 = sin(a1);
    for (int i = 0; i < 3; i++) {
        r->mh[i] = M[i][0] * r->c1 + M[i][1] * r->s1;
        r->mv[i] = -M[i][2];
    }
}

/* epoch_surface for gyro-rotated candidates: per azimuth the two turned vectors (Q14) project the double
 * differences' geometry, and the tilt loop takes one more multiply (q - cosT p - sinT v). */
static FX_HOT int epoch_surface_rot(const fxs_cfg_t *c, const fxs_epoch_t *e, const fxs_rot_t *rot,
                                    const uint8_t *maz, const uint8_t *mt, int first, uint32_t *minv) {
    /* static: kept off core 1's small stack (one search runs at a time) */
    static int32_t ph[FXS_MAXDD], gn[FXS_MAXDD], ge[FXS_MAXDD], gd[FXS_MAXDD], p[FXS_MAXDD], v[FXS_MAXDD];
    int n = e->n;
    double s = c->baseline_m * ONE;
    for (int k = 0; k < n; k++) {                 /* NED, 1/(ONE * 16) cycle per unit */
        ph[k] = (((int32_t)lrint((e->phi[k] - floor(e->phi[k])) * ONE) & MASK) << SH) + (1 << (SH - 1));
        gn[k] = (int32_t)lrint(s * 16.0 * e->g[k][1]);
        ge[k] = (int32_t)lrint(s * 16.0 * e->g[k][0]);
        gd[k] = (int32_t)lrint(-s * 16.0 * e->g[k][2]);
    }
    int best = 0;
    uint32_t bv = UINT32_MAX;
    for (int a = 0; a < FXS_NAZ; a++) {
        if (!maz[a]) continue;
        double cd = c->cos_azd[a] * rot->c1 + c->sin_azd[a] * rot->s1;     /* d = A - a1, by angle subtraction */
        double sd = c->sin_azd[a] * rot->c1 - c->cos_azd[a] * rot->s1;
        int32_t P[3], V[3];
        P[0] = (int32_t)lrint((cd * rot->mh[0] - sd * rot->mh[1]) * 16384.0);
        P[1] = (int32_t)lrint((sd * rot->mh[0] + cd * rot->mh[1]) * 16384.0);
        P[2] = (int32_t)lrint(rot->mh[2] * 16384.0);
        V[0] = (int32_t)lrint((cd * rot->mv[0] - sd * rot->mv[1]) * 16384.0);
        V[1] = (int32_t)lrint((sd * rot->mv[0] + cd * rot->mv[1]) * 16384.0);
        V[2] = (int32_t)lrint(rot->mv[2] * 16384.0);
        for (int k = 0; k < n; k++) {
            p[k] = (gn[k] * P[0] + ge[k] * P[1] + gd[k] * P[2] + (1 << 17)) >> 18;
            v[k] = (gn[k] * V[0] + ge[k] * V[1] + gd[k] * V[2] + (1 << 17)) >> 18;
        }
        for (int t = 0; t < FXS_NTILT; t++) {
            if (!mt[t]) continue;
            int32_t ct = c->cos_t[t], st = c->sin_t[t];
            uint32_t acc = 0;
            for (int k = 0; k < n; k++) {
                int32_t r = (int32_t)((uint32_t)(ph[k] - ct * p[k] - st * v[k]) << UP) >> (32 - FXS_FBITS);
                acc += (uint32_t)(r * r);
            }
            int cell = a * FXS_NTILT + t;
            uint32_t m = n ? acc / (uint32_t)n : 0;
            sum[cell] = first ? m : sum[cell] + m;
            if (m < bv || (m == bv && cell < best)) {
                bv = m;
                best = cell;
            }
        }
    }
    *minv = bv;
    return best;
}

/* One epoch's value at one cell, by exactly the arithmetic of epoch_surface (for the stacking decision: each
 * epoch's value at the stack's best). */
static uint32_t epoch_cell(const fxs_cfg_t *c, const fxs_epoch_t *e, int cell) {
    int a = cell / FXS_NTILT, t = cell % FXS_NTILT, n = e->n;
    double s = c->baseline_m * ONE;
    int32_t sa = c->sin_az[a], ca = c->cos_az[a], st = c->sin_t[t], ct = c->cos_t[t];
    uint32_t acc = 0;
    for (int k = 0; k < n; k++) {
        int32_t ph = (int32_t)lrint((e->phi[k] - floor(e->phi[k])) * ONE) & MASK;
        int32_t ge = (int32_t)lrint(s * 16.0 * e->g[k][0]), gn = (int32_t)lrint(s * 16.0 * e->g[k][1]);
        int32_t gu = (int32_t)lrint(s * e->g[k][2]);
        int32_t q = (ph << SH) - st * gu + (1 << (SH - 1));
        int16_t p = (int16_t)((ge * sa + gn * ca + (1 << 17)) >> 18);
        int32_t r = (int32_t)((uint32_t)(q - ct * p) << UP) >> (32 - FXS_FBITS);
        acc += (uint32_t)(r * r);
    }
    return n ? acc / (uint32_t)n : 0;
}

/* ... and of epoch_surface_rot */
static uint32_t epoch_cell_rot(const fxs_cfg_t *c, const fxs_epoch_t *e, const fxs_rot_t *rot, int cell) {
    int a = cell / FXS_NTILT, t = cell % FXS_NTILT, n = e->n;
    double s = c->baseline_m * ONE;
    double cd = c->cos_azd[a] * rot->c1 + c->sin_azd[a] * rot->s1;
    double sd = c->sin_azd[a] * rot->c1 - c->cos_azd[a] * rot->s1;
    int32_t P[3], V[3];
    P[0] = (int32_t)lrint((cd * rot->mh[0] - sd * rot->mh[1]) * 16384.0);
    P[1] = (int32_t)lrint((sd * rot->mh[0] + cd * rot->mh[1]) * 16384.0);
    P[2] = (int32_t)lrint(rot->mh[2] * 16384.0);
    V[0] = (int32_t)lrint((cd * rot->mv[0] - sd * rot->mv[1]) * 16384.0);
    V[1] = (int32_t)lrint((sd * rot->mv[0] + cd * rot->mv[1]) * 16384.0);
    V[2] = (int32_t)lrint(rot->mv[2] * 16384.0);
    int32_t ct = c->cos_t[t], st = c->sin_t[t];
    uint32_t acc = 0;
    for (int k = 0; k < n; k++) {
        int32_t ph = (((int32_t)lrint((e->phi[k] - floor(e->phi[k])) * ONE) & MASK) << SH) + (1 << (SH - 1));
        int32_t gn = (int32_t)lrint(s * 16.0 * e->g[k][1]), ge = (int32_t)lrint(s * 16.0 * e->g[k][0]);
        int32_t gd = (int32_t)lrint(-s * 16.0 * e->g[k][2]);
        int32_t p = (gn * P[0] + ge * P[1] + gd * P[2] + (1 << 17)) >> 18;
        int32_t v = (gn * V[0] + ge * V[1] + gd * V[2] + (1 << 17)) >> 18;
        int32_t r = (int32_t)((uint32_t)(ph - ct * p - st * v) << UP) >> (32 - FXS_FBITS);
        acc += (uint32_t)(r * r);
    }
    return n ? acc / (uint32_t)n : 0;
}

/* compass.search.minima: cells <= all 8 neighbours (azimuth wraps, tilt does not; cells outside the window count
 * as +inf), inside the window */
static FX_HOT void find_minima(const uint8_t *maz, const uint8_t *mt) {
    for (int i = 0; i < (int)sizeof minbits; i++) minbits[i] = 0;
    for (int a = 0; a < FXS_NAZ; a++) {
        if (!maz[a]) continue;
        int rows[3] = {a ? a - 1 : FXS_NAZ - 1, a, a + 1 < FXS_NAZ ? a + 1 : 0};
        for (int t = 0; t < FXS_NTILT; t++) {
            if (!mt[t]) continue;
            int cell = a * FXS_NTILT + t;
            uint32_t v = sum[cell];
            int t0 = t ? t - 1 : 0, t1 = t + 1 < FXS_NTILT ? t + 1 : t, ok = 1;
            for (int i = 0; i < 3 && ok; i++) {
                if (!maz[rows[i]]) continue;
                const uint32_t *row = &sum[rows[i] * FXS_NTILT];
                for (int t2 = t0; t2 <= t1; t2++)
                    if (mt[t2] && v > row[t2]) {
                        ok = 0;
                        break;
                    }
            }
            if (ok) minbits[cell >> 3] |= (uint8_t)(1u << (cell & 7));
        }
    }
}

static int is_min(int cell) { return minbits[cell >> 3] >> (cell & 7) & 1; }

/* more than 2 grid steps apart (compass.search.rank's runner-up rule), by dot product: no trig per call */
static int far_apart(const fxs_cfg_t *c, int c1, int c2) {
    int a1 = c1 / FXS_NTILT, t1 = c1 % FXS_NTILT, a2 = c2 / FXS_NTILT, t2 = c2 % FXS_NTILT;
    double d = c->cos_td[t1] * c->cos_td[t2] * (c->cos_azd[a1] * c->cos_azd[a2] + c->sin_azd[a1] * c->sin_azd[a2]) +
               c->sin_td[t1] * c->sin_td[t2];
    return d < c->cos_far;
}

void fxs_search(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n, const fxs_window_t *win,
                fxs_result_t *out) {
    fxs_search_rot(c, stack, NULL, n, win, out);
}

void fxs_search_rot(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, const fxs_rot_t *const *rot, int n,
                    const fxs_window_t *win, fxs_result_t *out) {
    *out = (fxs_result_t){.status = FXS_COUNT, .best = -1, .s1 = UINT32_MAX, .s2 = UINT32_MAX, .ratio = 0.0};
    if (n < 1 || stack[n - 1]->n < c->min_dd) return;
    if (n > FXS_MAXSTACK) {
        stack += n - FXS_MAXSTACK;
        if (rot) rot += n - FXS_MAXSTACK;
        n = FXS_MAXSTACK;
    }
    uint8_t maz[FXS_NAZ], mt[FXS_NTILT];
    if (win) {
        window_masks(win, maz, mt);
    } else {
        for (int a = 0; a < FXS_NAZ; a++) maz[a] = 1;
        for (int t = 0; t < FXS_NTILT; t++) mt[t] = 1;
    }
    uint32_t mins[FXS_MAXSTACK];
    for (int i = 0; i < n; i++) {
        if (rot && rot[i])
            epoch_surface_rot(c, stack[i], rot[i], maz, mt, i == 0, &mins[i]);
        else
            epoch_surface(c, stack[i], maz, mt, i == 0, &mins[i]);
    }
    /* compass.search.stack_agrees: stack only while every epoch's value at the stack's best is within
       stack_agree_ratio (rms) of its own minimum; else (turning smears the stack) use the current epoch alone */
    int agree = 1;
    if (n > 1) {
        int cs = -1;
        for (int a = 0; a < FXS_NAZ; a++)
            for (int t = 0; t < FXS_NTILT; t++) {
                int cell = a * FXS_NTILT + t;
                if (maz[a] && mt[t] && (cs < 0 || sum[cell] < sum[cs])) cs = cell;
            }
        double lim = c->stack_agree_ratio * c->stack_agree_ratio;
        for (int i = 0; cs >= 0 && i < n && agree; i++) {
            uint32_t v = rot && rot[i] ? epoch_cell_rot(c, stack[i], rot[i], cs) : epoch_cell(c, stack[i], cs);
            agree = (double)v <= lim * (double)(mins[i] ? mins[i] : 1);
        }
    }
    if (!agree) {
        uint32_t m;
        if (rot && rot[n - 1])
            epoch_surface_rot(c, stack[n - 1], rot[n - 1], maz, mt, 1, &m);
        else
            epoch_surface(c, stack[n - 1], maz, mt, 1, &m);
    }     /* rare: recomputing beats keeping a copy (10.6 KB) */

    find_minima(maz, mt);
    int b1 = -1;
    for (int j = 0; j < FXS_NCELL; j++)
        if (is_min(j) && (b1 < 0 || sum[j] < sum[b1])) b1 = j;
    if (b1 < 0) {
        out->status = FXS_WINDOW;
        return;
    }
    int b2 = -1;
    for (int j = 0; j < FXS_NCELL; j++)
        if (is_min(j) && j != b1 && (b2 < 0 || sum[j] < sum[b2]) && far_apart(c, b1, j))
            b2 = j;
    out->status = FXS_OK;
    out->best = b1;
    out->s1 = sum[b1];
    if (b2 >= 0) {
        out->s2 = sum[b2];
        out->ratio = sqrt((double)out->s2 / (double)(out->s1 ? out->s1 : 1));
    } else {
        out->ratio = INFINITY;
    }
}
