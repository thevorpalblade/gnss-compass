/* compass.lsq.solve_baseline: weighted least squares for the baseline with fixed integers and a length
 * pseudo-observation, by normal equations (3 unknowns: A^T A and A^T y are formed once, and every Gauss-Newton
 * iteration is a 3x3 solve). */
#ifndef FX_LSQ_H
#define FX_LSQ_H

#include "fx_search.h"

typedef struct {
    double b[3];
    double cov[3][3];
    double res[FXS_MAXDD];       /* phase residuals, cycles */
    int n;
    double free_len;             /* |b| of the unconstrained solution */
} fxl_fit_t;

/* a: rows u / lam (n >= 3, n <= FXS_MAXDD); y: phase minus integers, cycles; b0 may be NULL (start from the
 * unconstrained solution). Returns 0, or -1 when a normal matrix is singular. */
int fxl_solve(int n, const double a[][3], const double *y, double L, double sigma_phase, double sigma_len,
              const double *b0, fxl_fit_t *out);

#endif
