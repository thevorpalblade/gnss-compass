/* compass.fusion.fusion.Fusion / screen / aid.StackAid (filter side) in C (fx_fusion.h). */
#include "fx_fusion.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846
#define RAD(d) ((d) * (PI / 180.0))
#define DEG(r) ((r) * (180.0 / PI))

int fx_has_flag(const char *flags, const char *flag) {
    size_t n = strlen(flag);
    for (const char *p = flags; *p;) {
        const char *e = strchr(p, ';');
        size_t len = e ? (size_t)(e - p) : strlen(p);
        if (len == n && !strncmp(p, flag, n)) return 1;
        if (!e) break;
        p = e + 1;
    }
    return 0;
}

/* Upper p-quantile of chi-square (Wilson-Hilferty; exact for 2 dof). The normal quantile is the one WindowCheck
 * uses, NormalDist().inv_cdf(1 - 1e-4); other p are not needed. */
double fxu_chi2_threshold(int dof, double p) {
    if (dof == 2) return -2.0 * log(p);
    double z = 3.7190164854557084, a = 2.0 / (9.0 * dof), v = 1.0 - a + z * sqrt(a);
    return dof * v * v * v;
}

const char *fxu_fix_problem(const fx_solution_t *sol) {
    if (sol->state != FX_TRACK || !sol->has_fix) return "no-fix";
    if (sol->sigma_heading_deg > 4.0 || sol->sigma_roll_deg > 4.0) return "sigma";
    if (fabs(sol->length_err_m) > 0.06) return "length";
    return NULL;
}

void fxu_init(fxu_t *u, int starboard, double heading_offset_deg, double coast_out_sigma_deg,
              const fxf_params_t *p) {
    memset(u, 0, sizeof *u);
    double b[3];
    fx_baseline_body(starboard, heading_offset_deg, 0.0, b);
    fxf_init(&u->filter, b, p);
    u->coast_out_deg = coast_out_sigma_deg;
    u->window_limit = fxu_chi2_threshold(2 * FXU_WINDOW_N, 1e-4);
    u->bias_max = RAD(0.1), u->aid_sigma_deg = 1.0, u->aid_max_us = 60000000;
}

void fxu_imu(fxu_t *u, const fx_imu_t *smp) { fxf_step(&u->filter, smp); }
void fxu_set_speed(fxu_t *u, double mps) { u->filter.speed = mps; }
int fxu_has_aid(const fxu_t *u) { return u->filter.state != FXF_OFF; }

static int window_add(fxu_t *u, double nis) {     /* WindowCheck.add */
    if (u->n_nis == FXU_WINDOW_N) {
        memmove(u->nis, u->nis + 1, sizeof u->nis[0] * (FXU_WINDOW_N - 1));
        u->n_nis--;
    }
    u->nis[u->n_nis++] = nis;
    if (u->n_nis == FXU_WINDOW_N) {
        double s = 0.0;
        for (int i = 0; i < FXU_WINDOW_N; i++) s += u->nis[i];
        if (s > u->window_limit) {
            u->n_nis = 0;
            return 1;
        }
    }
    return 0;
}

fxu_result_t fxu_on_solution(fxu_t *u, const fx_solution_t *sol) {
    fxu_result_t out = {0};
    const char *why = fxu_fix_problem(sol);
    if (why) {
        if (strcmp(why, "no-fix")) u->counts.unusable++;
        return out;
    }
    if (fx_has_flag(sol->flags, "unconfirmed")) {    /* made with the filter's own prediction: no feedback */
        u->counts.unconfirmed++;
        return out;
    }
    u->counts.fixes++;
    int reset = 0;
    if (fx_has_flag(sol->flags, "aid-disagree") && u->filter.state == FXF_HEADING) {
        reset = 1;                                   /* applied inside update_fix as the Python's rewind does */
        u->counts.aid_resets++;
    }
    out.used = 1;
    out.r = fxf_update_fix(&u->filter, sol->tow_ms, sol->baseline, RAD(sol->sigma_heading_deg),
                           RAD(sol->sigma_roll_deg), 1, reset);
    if (out.r.accepted) {
        u->counts.accepted++;
        u->has_confirmed = u->filter.has_last_fix;
        u->confirmed_t = u->filter.last_fix_t;
        if (window_add(u, out.r.nis)) {
            fxf_reset_heading(&u->filter);
            u->counts.resets++;
        }
    } else if (out.r.reason == FXF_GATE) {
        u->counts.gated++;
    }
    return out;
}

int fxu_heading(fxu_t *u, double *heading_deg, double *sigma_deg) {
    fxf_t *f = &u->filter;
    if (f->state != FXF_HEADING) return 0;
    double sg = fxf_sigma_heading_deg(f), rph[3];
    if (sg > u->coast_out_deg) return 0;
    fxf_attitude_deg(f, rph);
    *heading_deg = rph[2], *sigma_deg = sg;
    return 1;
}

static double pymod(double x, double m) {
    double r = fmod(x, m);
    if (r != 0.0 && ((r < 0) != (m < 0))) r += m;
    return r;
}

int fxu_predict(fxu_t *u, int32_t tow_ms, fx_pred_t *out) {
    fxf_t *f = &u->filter;
    if (f->state != FXF_HEADING || !f->has_t) return -1;
    int64_t t = fxf_abs_time(f, tow_ms);
    double un[3], sa, st;
    if (fxf_predict_baseline(f, t, un, &sa, &st)) return -1;
    double *b = out->b_enu;
    b[0] = un[1], b[1] = un[0], b[2] = -un[2];
    out->sig_az_deg = DEG(sa), out->sig_tilt_deg = DEG(st);
    out->az_deg = pymod(DEG(atan2(b[0], b[1])), 360.0);
    out->tilt_deg = DEG(atan2(b[2], hypot(b[0], b[1])));
    out->usable = out->sig_az_deg <= u->aid_sigma_deg && u->has_confirmed && t - u->confirmed_t <= u->aid_max_us;
    return 0;
}

int fxu_ready(fxu_t *u) {
    if (u->filter.state == FXF_OFF) return 0;
    double s[3];
    fxf_bias_sigma(&u->filter, s);
    return fmax(s[0], fmax(s[1], s[2])) <= u->bias_max;
}

int fxu_rotation(fxu_t *u, int32_t tow_from_ms, int32_t tow_to_ms, double M[3][3], double u1[3]) {
    if (!fxu_ready(u)) return -1;
    fxf_t *f = &u->filter;
    return fxf_relative_world(f, fxf_abs_time(f, tow_from_ms), fxf_abs_time(f, tow_to_ms), M, u1);
}

static int aid_predict(void *ctx, int32_t tow_ms, fx_pred_t *out) { return fxu_predict(ctx, tow_ms, out); }
static int aid_rotation(void *ctx, int32_t from, int32_t to, double M[3][3], double u1[3]) {
    return fxu_rotation(ctx, from, to, M, u1);
}

void fxu_aid(fxu_t *u, fx_aid_t *aid) { *aid = (fx_aid_t){u, aid_predict, aid_rotation}; }
