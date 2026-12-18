/* compass.track.Tracker: fixed-integer baseline per epoch, slip detection (receiver lock flags, geometry-free
 * jumps, residuals, and with a usable gyro prediction the per-epoch check against it) and repair by rounding. */
#ifndef FX_TRACK_H
#define FX_TRACK_H

#include "fx_cfg.h"
#include "fx_dd.h"
#include "fx_lsq.h"

#define FXT_MAXN 160             /* carried integers, one per (system, frequency, satellite) */

typedef struct {                           /* compass.fusion.aid.Prediction */
    double b_enu[3];                       /* unit baseline direction at the epoch, ENU */
    double az_deg, tilt_deg, sig_az_deg, sig_tilt_deg;
    int usable;
} fx_pred_t;

typedef struct {
    char sys;
    uint8_t prn;
    double freq;
    int32_t n;
} fxt_int_t;

typedef struct {
    char sys;
    uint8_t sat, ref;
    double gf;                   /* geometry-free combination L1 - L5, metres */
} fxt_gf_t;

typedef struct {
    int ok;
    int has_fit;
    fxl_fit_t fit;
    int n_used;
    char systems[4];             /* sorted system letters of the rows used */
    int n_slipped, n_refixed;
    fx_sat_t slipped[FXT_MAXN], refixed[FXS_MAXDD];
    char reason[48];             /* "few", or validate.check's reasons joined by ',' */
    int aid_mismatch;            /* the prediction disagreed with most carried integers and was ignored */
} fxt_result_t;

typedef struct {
    const fx_cfg_t *cfg;
    int n_int;
    fxt_int_t M[FXT_MAXN];       /* Tracker.M; the reference of each group carries 0 at start */
    int n_gf;
    fxt_gf_t gf[FXS_MAXDD], gf_new[FXS_MAXDD];
    int has_b;
    double b[3];                 /* last fitted baseline: the next fit starts from it */
    fxd_t work;                  /* this epoch after re-referencing (kept here: too big for the Pico's stack) */
    double a[FXS_MAXDD][3], y[FXS_MAXDD];
} fxt_t;

void fxt_init(fxt_t *t, const fx_cfg_t *cfg);
void fxt_reset(fxt_t *t);
void fxt_start(fxt_t *t, const fxd_t *dd, const int32_t *N);            /* Tracker.init */
/* Tracker.step(dd, pred): pred NULL, or a usable prediction for the per-epoch slip check */
void fxt_step(fxt_t *t, const fxd_t *dd, const fx_pred_t *pred, fxt_result_t *out);
/* compass.fusion.aid._threshold: allowed |phase - predicted| in cycles for a double difference of wavelength lam */
double fxt_aid_threshold(const fx_cfg_t *c, const fx_pred_t *pred, double lam);
/* compass.validate.check; reasons joined by sep into out */
void fxt_check(const fx_cfg_t *c, const fxl_fit_t *fit, const char *systems, int min_dd, char sep, char *out,
               int cap);

#endif
