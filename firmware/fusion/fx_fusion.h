/* compass.fusion.fusion.Fusion, compass.fusion.screen and compass.fusion.aid.StackAid's filter side in C: solver
 * Solutions screened and given to the filter, the published bow heading, and the aid the solver asks. */
#ifndef FX_FUSION_H
#define FX_FUSION_H

#include "fx_filter.h"
#include "fx_solver.h"

#define FXU_WINDOW_N 10                    /* WindowCheck(n=10, p=1e-4) */

typedef struct {
    int fixes, accepted, gated, unusable, resets, aid_resets, unconfirmed;
} fxu_counts_t;

typedef struct {
    fxf_t filter;
    double coast_out_deg;
    /* WindowCheck */
    double window_limit;
    int n_nis;
    double nis[FXU_WINDOW_N];
    /* StackAid */
    double bias_max, aid_sigma_deg;
    int64_t aid_max_us;
    int has_confirmed;
    int64_t confirmed_t;
    fxu_counts_t counts;
} fxu_t;

typedef struct {
    int used;                              /* on_solution returned a FixResult (not None) */
    fxf_fix_t r;
} fxu_result_t;

void fxu_init(fxu_t *u, int starboard, double heading_offset_deg, double coast_out_sigma_deg,
              const fxf_params_t *p);
void fxu_imu(fxu_t *u, const fx_imu_t *smp);
void fxu_set_speed(fxu_t *u, double mps);
fxu_result_t fxu_on_solution(fxu_t *u, const fx_solution_t *sol);
/* Fusion.heading(): 1 with the bow heading and its 1-sigma (deg) while the filter knows it to coast_out */
int fxu_heading(fxu_t *u, double *heading_deg, double *sigma_deg);
int fxu_has_aid(const fxu_t *u);           /* Fusion.aid is not None */

/* StackAid */
int fxu_predict(fxu_t *u, int32_t tow_ms, fx_pred_t *out);     /* 0, or -1 for None */
int fxu_ready(fxu_t *u);
/* the rotation StackAid.rotate applies: M and the filter's baseline u1 (NED) for tow_to -> tow_from; -1: None */
int fxu_rotation(fxu_t *u, int32_t tow_from_ms, int32_t tow_to_ms, double M[3][3], double u1[3]);

/* the solver's aid (Fusion.aid), backed by this filter */
void fxu_aid(fxu_t *u, fx_aid_t *aid);

/* compass.fusion.screen */
const char *fxu_fix_problem(const fx_solution_t *sol);         /* NULL when usable */
double fxu_chi2_threshold(int dof, double p);
int fx_has_flag(const char *flags, const char *flag);         /* flag is one of the ';'-joined flags */

#endif
