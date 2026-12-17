/* compass.solver.Solver without the gyro aid: SEARCH -> TRACK -> HOLD state machine producing Solutions.
 * Design: docs/superpowers/specs/2026-12-17-pico-fusion-design.md (phase 2). */
#ifndef FX_SOLVER_H
#define FX_SOLVER_H

#include "fx_track.h"

enum { FX_SEARCH = 0, FX_TRACK = 1, FX_HOLD = 2 };
#define FX_MAXAGREE 8

typedef struct {
    int32_t tow_ms;
    int state;                   /* FX_SEARCH / FX_TRACK / FX_HOLD, as Solution.state */
    int has_fix;                 /* heading .. length_err are set (not None in Python) */
    double heading_deg, roll_deg, sigma_heading_deg, sigma_roll_deg, baseline[3], length_err_m;
    int n_dd;
    char systems[4];
    int has_ratio;
    double ratio;
    char flags[192];             /* Solution.flags joined by ';' */
} fx_solution_t;

/* The search ranking; fxs_search unless a test replaces it (to replay the Python's). */
typedef void (*fx_search_fn)(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n,
                             fxs_result_t *out);

typedef struct {                 /* compass.search.SearchResult */
    int accepted;
    fxl_fit_t fit;
    int32_t N[FXS_MAXDD];
    double ratio;
    int n_dd;
    char systems[4];
    char reasons[64];            /* joined by ';' */
} fx_search_result_t;

typedef struct {
    fx_cfg_t cfg;
    fxs_cfg_t scfg;
    fx_search_fn search;
    void *search_ctx;
    fxt_t tracker;
    fxt_result_t tr;
    fx_search_result_t sr;
    int state;
    int n_stack;
    fxs_epoch_t stack[FXS_MAXSTACK];       /* oldest first */
    fxs_epoch_t xcheck;
    int n_agree;
    double agree_b[FX_MAXAGREE][3];
    int fail, n_track, has_hold;
    int32_t hold_since;
    double a[FXS_MAXDD][3], y[FXS_MAXDD];
} fx_solver_t;

void fx_cfg_default(fx_cfg_t *c);
void fx_solver_init(fx_solver_t *s, const fx_cfg_t *cfg);
void fx_solver_reset(fx_solver_t *s);      /* Solver.reset: forget integers, e.g. after a gap */
/* One epoch: dd as compass.epochs.form_dd makes it, or NULL without a receiver position ("no-position"). */
void fx_solver_step(fx_solver_t *s, int32_t tow_ms, const fxd_t *dd, fx_solution_t *out);

#endif
