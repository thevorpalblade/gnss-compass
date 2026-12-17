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
static int16_t ptab[FXS_MAXDD][FXS_NAZ];     /* L (gE sinA + gN cosA), 1/ONE cycle */
static uint8_t minbits[(FXS_NCELL + 7) / 8];

static double rad(double d) { return d * (PI / 180.0); }

void fxs_init(fxs_cfg_t *c, double baseline_m, int min_dd, double stack_spread_deg) {
    c->baseline_m = baseline_m;
    c->min_dd = min_dd;
    c->stack_spread_deg = stack_spread_deg;
    for (int a = 0; a < FXS_NAZ; a++) {
        c->sin_az[a] = (float)sin(rad(a * FXS_STEP_DEG));
        c->cos_az[a] = (float)cos(rad(a * FXS_STEP_DEG));
    }
    for (int t = 0; t < FXS_NTILT; t++) {
        double T = rad(FXS_TILT0_DEG + t * FXS_STEP_DEG);
        c->cos_t[t] = (int32_t)lrint(cos(T) * 16384.0);
        c->sin_t[t] = (int32_t)lrint(sin(T) * 16384.0);
    }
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
 * own minimum inside the window. */
static FX_HOT int epoch_surface(const fxs_cfg_t *c, const fxs_epoch_t *e, const uint8_t *maz, const uint8_t *mt,
                                int first) {
    int32_t ph[FXS_MAXDD], gu[FXS_MAXDD];
    int n = e->n;
    float s = (float)(c->baseline_m * ONE);
    for (int k = 0; k < n; k++) {
        ph[k] = (int32_t)lrint((e->phi[k] - floor(e->phi[k])) * ONE);
        gu[k] = (int32_t)lrintf(s * e->g[k][2]);
        for (int a = 0; a < FXS_NAZ; a++)
            ptab[k][a] = (int16_t)lrintf(s * (e->g[k][0] * c->sin_az[a] + e->g[k][1] * c->cos_az[a]));
    }
    int best = 0;
    uint32_t bv = UINT32_MAX;
    for (int a = 0; a < FXS_NAZ; a++) {
        for (int t = 0; t < FXS_NTILT; t++) {
            int32_t ct = c->cos_t[t], st = c->sin_t[t];
            uint32_t acc = 0;
            for (int k = 0; k < n; k++) {
                /* B.g in 1/ONE cycle; the mask keeps the fractional part (two's complement wraps for free) */
                int32_t x = ph[k] - ((ct * ptab[k][a] + st * gu[k] + 8192) >> 14);
                int32_t r = ((x + HALF) & MASK) - HALF;
                acc += (uint32_t)(r * r);
            }
            int cell = a * FXS_NTILT + t;
            uint32_t m = n ? acc / (uint32_t)n : 0;
            sum[cell] = first ? m : sum[cell] + m;
            if (maz[a] && mt[t] && m < bv) {
                bv = m;
                best = cell;
            }
        }
    }
    return best;
}

static uint32_t val(const uint8_t *maz, const uint8_t *mt, int a, int t) {
    return maz[a] && mt[t] ? sum[a * FXS_NTILT + t] : UINT32_MAX;
}

/* compass.search.minima: cells <= all 8 neighbours (azimuth wraps, tilt does not), inside the window */
static void find_minima(const uint8_t *maz, const uint8_t *mt) {
    for (int i = 0; i < (int)sizeof minbits; i++) minbits[i] = 0;
    for (int a = 0; a < FXS_NAZ; a++)
        for (int t = 0; t < FXS_NTILT; t++) {
            if (!maz[a] || !mt[t]) continue;
            uint32_t v = sum[a * FXS_NTILT + t];
            int is_min = 1;
            for (int da = -1; da <= 1 && is_min; da++)
                for (int dt = -1; dt <= 1; dt++) {
                    int t2 = t + dt, a2 = (a + da + FXS_NAZ) % FXS_NAZ;
                    if ((da || dt) && t2 >= 0 && t2 < FXS_NTILT && v > val(maz, mt, a2, t2)) {
                        is_min = 0;
                        break;
                    }
                }
            int cell = a * FXS_NTILT + t;
            if (is_min) minbits[cell >> 3] |= (uint8_t)(1u << (cell & 7));
        }
}

static int is_min(int cell) { return minbits[cell >> 3] >> (cell & 7) & 1; }

static double angle_deg(int c1, int c2) {
    double u[3], v[3];
    fxs_cell_unit(c1, u);
    fxs_cell_unit(c2, v);
    double d = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    return acos(d > 1 ? 1 : d < -1 ? -1 : d) * (180.0 / PI);
}

void fxs_search(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n, const fxs_window_t *win,
                fxs_result_t *out) {
    *out = (fxs_result_t){.status = FXS_COUNT, .best = -1, .s1 = UINT32_MAX, .s2 = UINT32_MAX, .ratio = 0.0};
    if (n < 1 || stack[n - 1]->n < c->min_dd) return;
    if (n > FXS_MAXSTACK) {
        stack += n - FXS_MAXSTACK;
        n = FXS_MAXSTACK;
    }
    uint8_t maz[FXS_NAZ], mt[FXS_NTILT];
    if (win) {
        window_masks(win, maz, mt);
    } else {
        for (int a = 0; a < FXS_NAZ; a++) maz[a] = 1;
        for (int t = 0; t < FXS_NTILT; t++) mt[t] = 1;
    }
    int bests[FXS_MAXSTACK];
    for (int i = 0; i < n; i++) bests[i] = epoch_surface(c, stack[i], maz, mt, i == 0) / FXS_NTILT;
    /* stacking while the best azimuths disagree (turning) smears the surface: use the current epoch alone */
    int spread = 0;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            int d = abs(bests[i] - bests[j]);
            if (d > FXS_NAZ - d) d = FXS_NAZ - d;
            if (d > spread) spread = d;
        }
    if (n > 1 && spread * FXS_STEP_DEG > c->stack_spread_deg)
        epoch_surface(c, stack[n - 1], maz, mt, 1);     /* rare: recomputing beats keeping a copy (10.6 KB) */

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
        if (is_min(j) && j != b1 && (b2 < 0 || sum[j] < sum[b2]) && angle_deg(b1, j) > 2 * FXS_STEP_DEG + 1e-6)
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
