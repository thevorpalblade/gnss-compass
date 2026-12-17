#include "fx_lsq.h"

#include <math.h>

static double norm3(const double v[3]) { return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

static void mul3(const double m[3][3], const double v[3], double out[3]) {
    for (int i = 0; i < 3; i++) out[i] = m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2];
}

/* 3x3 inverse by the adjugate; returns -1 when singular */
static int inv3(const double m[3][3], double r[3][3]) {
    double c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    double c10 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    double c20 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    double det = m[0][0] * c00 + m[0][1] * c10 + m[0][2] * c20;
    if (!(fabs(det) > 0.0) || !isfinite(det)) return -1;
    r[0][0] = c00 / det;
    r[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
    r[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;
    r[1][0] = c10 / det;
    r[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
    r[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;
    r[2][0] = c20 / det;
    r[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
    r[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;
    return 0;
}

/* H^T H of the stacked system [A / sp; e^T / sl], e = b / |b| */
static void normal(const double ata[3][3], const double e[3], double w, double wl, double out[3][3]) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) out[i][j] = ata[i][j] * w + e[i] * e[j] * wl;
}

int fxl_solve(int n, const double a[][3], const double *y, double L, double sigma_phase, double sigma_len,
              const double *b0, fxl_fit_t *out) {
    double ata[3][3] = {{0}}, aty[3] = {0}, inv[3][3], bf[3], b[3];
    for (int k = 0; k < n; k++)
        for (int i = 0; i < 3; i++) {
            aty[i] += a[k][i] * y[k];
            for (int j = 0; j < 3; j++) ata[i][j] += a[k][i] * a[k][j];
        }
    if (inv3(ata, inv)) return -1;
    mul3(inv, aty, bf);
    for (int i = 0; i < 3; i++) b[i] = b0 ? b0[i] : bf[i];
    if (!isfinite(b[0]) || !isfinite(b[1]) || !isfinite(b[2]) || norm3(b) < 1e-6) {
        b[0] = 0.0;
        b[1] = L;
        b[2] = 0.0;
    }
    double w = 1.0 / (sigma_phase * sigma_phase), wl = 1.0 / (sigma_len * sigma_len);
    double nm[3][3], e[3], ab[3], r[3], db[3];
    for (int it = 0; it < 8; it++) {
        double nb = norm3(b);
        for (int i = 0; i < 3; i++) e[i] = b[i] / nb;
        mul3(ata, b, ab);
        for (int i = 0; i < 3; i++) r[i] = (aty[i] - ab[i]) * w + e[i] * (L - nb) * wl;
        normal(ata, e, w, wl, nm);
        if (inv3(nm, inv)) return -1;
        mul3(inv, r, db);
        for (int i = 0; i < 3; i++) b[i] += db[i];
        if (norm3(db) < 1e-8) break;
    }
    double nb = norm3(b);
    for (int i = 0; i < 3; i++) e[i] = b[i] / nb;
    normal(ata, e, w, wl, nm);
    if (inv3(nm, out->cov)) return -1;
    for (int i = 0; i < 3; i++) out->b[i] = b[i];
    for (int k = 0; k < n; k++) out->res[k] = y[k] - (a[k][0] * b[0] + a[k][1] * b[1] + a[k][2] * b[2]);
    out->n = n;
    out->free_len = norm3(bf);
    return 0;
}
