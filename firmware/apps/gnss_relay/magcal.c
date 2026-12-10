#include "magcal.h"

#include <math.h>
#include <string.h>

#define GOLDEN_ITERS 60
#define DIP_MAX (89.0 * M_PI / 180.0)
#define RIDGE_REL 1e-4
#define PRIOR_SCALE 0.5

void mc_bins_reset(mc_bins_t *b) { memset(b, 0, sizeof *b); }

static int bin_of(double psi) {
    double a = fmod(psi, 2 * M_PI);
    if (a < 0) a += 2 * M_PI;
    int k = (int)(a / (2 * M_PI / MC_NBINS));
    return k % MC_NBINS;
}

void mc_bins_add(mc_bins_t *b, const mc_sample_t *s) {
    int k = bin_of(s->psi);
    b->s[k][(b->head[k] + b->n[k]) % MC_PER_BIN] = *s;
    if (b->n[k] < MC_PER_BIN) {
        b->n[k]++;
    } else {
        b->head[k] = (uint8_t)((b->head[k] + 1) % MC_PER_BIN);
    }
}

int mc_bins_filled(const mc_bins_t *b) {
    int f = 0;
    for (int k = 0; k < MC_NBINS; k++) f += b->n[k] >= MC_MIN_PER_BIN;
    return f;
}

/* first (u = R^T e_x) and third (w = R^T e_z) rows of R = Rz Ry Rx */
static void rows(double psi, double pitch, double roll, double u[3], double w[3]) {
    double cy = cos(psi), sy = sin(psi), cp = cos(pitch), sp = sin(pitch), cr = cos(roll), sr = sin(roll);
    u[0] = cy * cp;
    u[1] = cy * sp * sr - sy * cr;
    u[2] = cy * sp * cr + sy * sr;
    w[0] = -sp;
    w[1] = cp * sr;
    w[2] = cp * cr;
}

typedef struct {
    double uu[9], ww[9], uw[9], um[9], wm[9], u[3], w[3], m[3], mm;
    double n;
} sums_t;

static void sums_build(const mc_bins_t *b, sums_t *S) {
    memset(S, 0, sizeof *S);
    for (int k = 0; k < MC_NBINS; k++)
        for (int j = 0; j < b->n[k]; j++) {
            const mc_sample_t *s = &b->s[k][(b->head[k] + j) % MC_PER_BIN];
            double u[3], w[3];
            rows(s->psi, s->pitch, s->roll, u, w);
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) {
                    S->uu[r * 3 + c] += u[r] * u[c];
                    S->ww[r * 3 + c] += w[r] * w[c];
                    S->uw[r * 3 + c] += u[r] * w[c];
                    S->um[r * 3 + c] += u[r] * s->m[c];
                    S->wm[r * 3 + c] += w[r] * s->m[c];
                }
                S->u[r] += u[r];
                S->w[r] += w[r];
                S->m[r] += s->m[r];
                S->mm += s->m[r] * s->m[r];
            }
            S->n += 1;
        }
}

/* Solve the 4x4 system N X = R for 3 right-hand sides (Gaussian elimination, partial pivoting). */
static bool solve4x3(double N[16], double R[12], double X[12]) {
    double a[4][7];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) a[i][j] = N[i * 4 + j];
        for (int c = 0; c < 3; c++) a[i][4 + c] = R[i * 3 + c];
    }
    for (int col = 0; col < 4; col++) {
        int piv = col;
        for (int i = col + 1; i < 4; i++)
            if (fabs(a[i][col]) > fabs(a[piv][col])) piv = i;
        if (fabs(a[piv][col]) < 1e-300) return false;
        if (piv != col)
            for (int j = 0; j < 7; j++) {
                double t = a[col][j];
                a[col][j] = a[piv][j];
                a[piv][j] = t;
            }
        for (int i = 0; i < 4; i++) {
            if (i == col) continue;
            double f = a[i][col] / a[col][col];
            for (int j = col; j < 7; j++) a[i][j] -= f * a[col][j];
        }
    }
    for (int i = 0; i < 4; i++)
        for (int c = 0; c < 3; c++) X[i * 3 + c] = a[i][4 + c] / a[i][i];
    return true;
}

/* X layout: X[i*3+c], i = 0..2 coefficient of g_i, i = 3 constant; c = output channel. */
static double objective(const sums_t *S, const double X0[12], double dip, double X[12]) {
    double c = cos(dip), s = sin(dip), lam = RIDGE_REL * S->n;
    double N[16], R[12];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++)
            N[i * 4 + j] = c * c * S->uu[i * 3 + j] + s * s * S->ww[i * 3 + j] + c * s * (S->uw[i * 3 + j] + S->uw[j * 3 + i]);
        N[i * 4 + 3] = N[3 * 4 + i] = c * S->u[i] + s * S->w[i];
        for (int ch = 0; ch < 3; ch++) R[i * 3 + ch] = c * S->um[i * 3 + ch] + s * S->wm[i * 3 + ch];
    }
    N[15] = S->n;
    for (int ch = 0; ch < 3; ch++) R[9 + ch] = S->m[ch];
    double x0sq = 0;
    for (int i = 0; i < 4; i++) N[i * 4 + i] += lam;
    for (int i = 0; i < 12; i++) {
        R[i] += lam * X0[i];
        x0sq += X0[i] * X0[i];
    }
    if (!solve4x3(N, R, X)) return INFINITY;
    double j = S->mm + lam * x0sq;
    for (int i = 0; i < 12; i++) j -= X[i] * R[i];
    return j;
}

bool mc_fit(const mc_bins_t *b, const mc_cal_t *prior, mc_cal_t *out) {
    if (mc_bins_filled(b) < MC_MIN_BINS) return false;
    static sums_t S;
    sums_build(b, &S);
    double X0[12] = {0}, X[12];
    if (prior && prior->kind != MC_NONE) {
        for (int i = 0; i < 3; i++)
            for (int c = 0; c < 3; c++) X0[i * 3 + c] = prior->A[c * 3 + i];
        for (int c = 0; c < 3; c++) X0[9 + c] = prior->b[c];
    } else {
        X0[0] = X0[4] = X0[8] = PRIOR_SCALE;
    }
    double lo = 0, hi = DIP_MAX, g = (sqrt(5.0) - 1) / 2;
    for (int it = 0; it < GOLDEN_ITERS; it++) {
        double a = hi - g * (hi - lo), bb = lo + g * (hi - lo);
        if (objective(&S, X0, a, X) < objective(&S, X0, bb, X)) {
            hi = bb;
        } else {
            lo = a;
        }
    }
    out->dip = (lo + hi) / 2;
    if (!isfinite(objective(&S, X0, out->dip, X))) return false;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++) out->A[r * 3 + c] = X[c * 3 + r];
    for (int c = 0; c < 3; c++) out->b[c] = X[9 + c];
    out->kind = MC_TRUTH;
    return true;
}

static bool inv3(const double A[9], double I[9]) {
    double d = A[0] * (A[4] * A[8] - A[5] * A[7]) - A[1] * (A[3] * A[8] - A[5] * A[6]) + A[2] * (A[3] * A[7] - A[4] * A[6]);
    if (fabs(d) < 1e-300) return false;
    I[0] = (A[4] * A[8] - A[5] * A[7]) / d;
    I[1] = (A[2] * A[7] - A[1] * A[8]) / d;
    I[2] = (A[1] * A[5] - A[2] * A[4]) / d;
    I[3] = (A[5] * A[6] - A[3] * A[8]) / d;
    I[4] = (A[0] * A[8] - A[2] * A[6]) / d;
    I[5] = (A[2] * A[3] - A[0] * A[5]) / d;
    I[6] = (A[3] * A[7] - A[4] * A[6]) / d;
    I[7] = (A[1] * A[6] - A[0] * A[7]) / d;
    I[8] = (A[0] * A[4] - A[1] * A[3]) / d;
    return true;
}

double mc_heading(const mc_cal_t *c, const double m[3], double pitch, double roll) {
    double I[9], d[3] = {m[0] - c->b[0], m[1] - c->b[1], m[2] - c->b[2]}, h[3];
    if (!inv3(c->A, I)) return NAN;
    for (int r = 0; r < 3; r++) h[r] = I[r * 3] * d[0] + I[r * 3 + 1] * d[1] + I[r * 3 + 2] * d[2];
    double cr = cos(roll), sr = sin(roll), cp = cos(pitch), sp = sin(pitch);
    double u0 = h[0], u1 = cr * h[1] - sr * h[2], u2 = sr * h[1] + cr * h[2];
    return atan2(-u1, cp * u0 + sp * u2);
}

double mc_rms_deg(const mc_cal_t *c, const mc_bins_t *b) {
    double se = 0;
    int n = 0;
    for (int k = 0; k < MC_NBINS; k++)
        for (int j = 0; j < b->n[k]; j++) {
            const mc_sample_t *s = &b->s[k][(b->head[k] + j) % MC_PER_BIN];
            double e = remainder(mc_heading(c, s->m, s->pitch, s->roll) - s->psi, 2 * M_PI);
            se += e * e;
            n++;
        }
    return n ? sqrt(se / n) * 180 / M_PI : NAN;
}

void mc_swing_reset(mc_swing_t *s) { memset(s, 0, sizeof *s); }

void mc_swing_add(mc_swing_t *s, const double m[3], double dangle) {
    double d[4] = {m[0] * m[0], m[1] * m[1], m[0], m[1]};
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) s->N[i * 4 + j] += d[i] * d[j];
        s->r[i] += d[i];
    }
    s->angle += fabs(dangle);
    s->n++;
}

bool mc_swing_done(const mc_swing_t *s) { return s->angle >= 2 * M_PI * 1.05 && s->n >= 100; }

bool mc_swing_fit(const mc_swing_t *s, mc_cal_t *out) {
    double N[16], R[12] = {0}, X[12];
    memcpy(N, s->N, sizeof N);
    for (int i = 0; i < 4; i++) R[i * 3] = s->r[i];
    if (!solve4x3(N, R, X)) return false;
    double a = X[0], b = X[3], d = X[6], e = X[9];
    if (a <= 0 || b <= 0) return false;
    double cx = -d / (2 * a), cy = -e / (2 * b), K = 1 + a * cx * cx + b * cy * cy;
    double sx = sqrt(K / a), sy = sqrt(K / b);
    memset(out, 0, sizeof *out);
    out->A[0] = sx;
    out->A[4] = sy;
    out->A[8] = (sx + sy) / 2;
    out->b[0] = cx;
    out->b[1] = cy;
    out->kind = MC_SWING;
    return true;
}

void mc_monitor_add(mc_monitor_t *m, double err_deg) {
    const double alpha = 1.0 / 600.0;
    m->ms += alpha * (err_deg * err_deg - m->ms);
    m->count++;
}

bool mc_monitor_bad(const mc_monitor_t *m) { return m->count >= 600 && sqrt(m->ms) > 3.0; }
