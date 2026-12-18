/* compass.solver.Solver: SEARCH -> TRACK -> HOLD state machine producing Solutions, with the optional gyro aid
 * (rotated stacking, the aided window, confirmation of aided fixes).
 * Design: docs/superpowers/specs/2026-12-17-pico-fusion-design.md (phases 2 and 4). */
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

/* The search ranking; fxs_search_rot unless a test replaces it (to replay the Python's). rot and win may be NULL. */
typedef void (*fx_search_fn)(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack,
                             const fxs_rot_t *const *rot, int n, const fxs_window_t *win, fxs_result_t *out);

/* compass.fusion.aid.StackAid as the solver sees it. predict: the filter's baseline at the epoch (0), or -1 for
 * None. rotation: what StackAid.rotate applies for tow_to -> tow_from (M and the filter's baseline u1, NED), or
 * -1 for None (not ready). On the Pico both come from fx_fusion; the host test replays the Python's. */
typedef struct {
    void *ctx;
    int (*predict)(void *ctx, int32_t tow_ms, fx_pred_t *out);
    int (*rotation)(void *ctx, int32_t tow_from_ms, int32_t tow_to_ms, double M[3][3], double u1[3]);
} fx_aid_t;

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
    fx_search_result_t sr, win;            /* the unaided search; the aided (windowed) one */
    int state;
    int n_stack;
    fxs_epoch_t stack[FXS_MAXSTACK];       /* oldest first */
    int32_t stack_tow[FXS_MAXSTACK];
    fxs_epoch_t xcheck;                    /* also the screened epoch of the aided search */
    int n_agree;
    double agree_b[FX_MAXAGREE][3];
    int32_t agree_t[FX_MAXAGREE];
    uint8_t agree_aided[FX_MAXAGREE];
    int fail, n_track, has_hold;
    int32_t hold_since;
    int has_unconfirmed;                   /* an aided fix the unaided search has not confirmed yet */
    int32_t unconfirmed_since;
    double a[FXS_MAXDD][3], y[FXS_MAXDD];
} fx_solver_t;

void fx_cfg_default(fx_cfg_t *c);
void fx_solver_init(fx_solver_t *s, const fx_cfg_t *cfg);
void fx_solver_reset(fx_solver_t *s);      /* Solver.reset: forget integers, e.g. after a gap */
/* One epoch: dd as compass.epochs.form_dd makes it, or NULL without a receiver position ("no-position");
 * aid NULL keeps the unaided behaviour exactly. */
void fx_solver_step(fx_solver_t *s, int32_t tow_ms, const fxd_t *dd, const fx_aid_t *aid, fx_solution_t *out);

#endif
