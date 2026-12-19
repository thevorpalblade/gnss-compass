/* Fixed-point code-free sphere search: the ranking of compass/search.py (rank) in integer arithmetic.
 * Design: docs/superpowers/specs/2026-12-17-pico-fusion-design.md. Pure C (no Pico SDK): the host tests build it.
 * Not reentrant: fxs_search() works in static scratch (about 36 KB). */
#ifndef FX_SEARCH_H
#define FX_SEARCH_H

#include <stdint.h>

#define FXS_NAZ 144                       /* azimuth 0 .. 357.5 deg (Config.grid_step_deg = 2.5) */
#define FXS_NTILT 37                      /* tilt -45 .. 45 deg (Config.max_tilt_deg = 45) */
#define FXS_NCELL (FXS_NAZ * FXS_NTILT)   /* cell = ia * FXS_NTILT + it, as numpy's ravel of (az, tilt) */
#define FXS_STEP_DEG 2.5
#define FXS_TILT0_DEG (-45.0)
#define FXS_MAXDD 48                      /* double differences per epoch */
#define FXS_MAXSTACK 5                    /* Config.stack_k; older epochs beyond this are ignored */
#define FXS_FBITS 8                       /* phase resolution: 1/256 cycle */

typedef struct {
    int n;
    float g[FXS_MAXDD][3];      /* DDSet.u / DDSet.lam: ENU, cycles per metre; needs |g| < 16 / baseline_m (int32
                                   range; physically |g| <= 2 / 0.19 m, 9.4 cycles over 0.893 m) */
    double phi[FXS_MAXDD];      /* DDSet.phi, cycles; only the fractional part is used */
} fxs_epoch_t;

typedef struct {
    double baseline_m;          /* Config.baseline_m */
    int min_dd;                 /* Config.min_dd */
    double stack_agree_ratio;   /* Config.stack_agree_ratio */
    int32_t sin_az[FXS_NAZ], cos_az[FXS_NAZ];     /* Q14 */
    int32_t cos_t[FXS_NTILT], sin_t[FXS_NTILT];   /* Q14 */
    double sin_azd[FXS_NAZ], cos_azd[FXS_NAZ], sin_td[FXS_NTILT], cos_td[FXS_NTILT];
    double cos_far;             /* cos(2 grid steps + 1e-6 deg): runner-ups must be farther than this */
} fxs_cfg_t;

typedef struct {
    double az, tilt, ha, ht;    /* degrees: centre and half-widths, as compass.fusion.aid.window() */
} fxs_window_t;

typedef enum { FXS_OK = 0, FXS_COUNT = 1, FXS_WINDOW = 2 } fxs_status_t;

typedef struct {
    fxs_status_t status;        /* FXS_COUNT: the current epoch has fewer than min_dd rows;
                                   FXS_WINDOW: no candidate inside the window */
    int best;                   /* cell of the best candidate */
    uint32_t s1, s2;            /* stacked mean-square residual (units 2^-2F cycle^2) of the best candidate and
                                   of the best local minimum more than 2 grid steps away (UINT32_MAX: none) */
    double ratio;               /* sqrt(s2 / s1), as SearchResult.ratio; INFINITY without s2 */
} fxs_result_t;

/* An older epoch's candidates turned with the gyro (compass.fusion.aid.StackAid.rotate): candidate U at the current
 * epoch -> Rz(d) M Rz(-d) U at that epoch (NED), d = U's azimuth - u1's. For a grid cell (A, T) that is
 * cosT Rz(A - a1) mh + sinT Rz(A - a1) mv with mh = M (cos a1, sin a1, 0), mv = M (0, 0, -1): two fixed vectors
 * turned per azimuth (fxs_make_rot). */
typedef struct {
    double mh[3], mv[3];        /* NED */
    double c1, s1;              /* cos, sin of u1's azimuth */
} fxs_rot_t;

void fxs_make_rot(const double M[3][3], const double u1[3], fxs_rot_t *r);

void fxs_init(fxs_cfg_t *c, double baseline_m, int min_dd, double stack_agree_ratio);
/* stack: oldest first, the last epoch is the current one; win may be NULL. */
void fxs_search(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n, const fxs_window_t *win,
                fxs_result_t *out);
/* the same with rot[i] (NULL: as is) for each stacked epoch; rot may be NULL */
void fxs_search_rot(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, const fxs_rot_t *const *rot, int n,
                    const fxs_window_t *win, fxs_result_t *out);
void fxs_cell_unit(int cell, double u[3]);   /* the cell's unit baseline, ENU */

#endif
