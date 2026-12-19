#include "fx_solver.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846
#define WEEK_MS 604800000LL

void fx_cfg_default(fx_cfg_t *c) {
    *c = (fx_cfg_t){.baseline_m = 0.893, .stack_k = 5, .stack_agree_ratio = 1.5, .ratio_min = 1.5,
                    .sigma_phase_cyc = 0.02, .sigma_len_m = 0.01, .len_tol_m = 0.03, .res_rms_max_cyc = 0.1,
                    .max_tilt_deg = 45.0, .min_dd = 6, .min_systems = 2, .agree_n = 3, .agree_deg = 2.0,
                    .res_slip_cyc = 0.25, .refix_res_max_cyc = 0.1, .gf_jump_m = 0.05, .hold_min_sats = 5,
                    .hold_timeout_s = 30.0, .xcheck_every = 10, .xcheck_ratio = 2.0, .xcheck_deg = 5.0,
                    .aid_window_deg = 3.0, .aid_window_tilt_deg = 6.0, .aid_window_sigmas = 3.0,
                    .aid_screen_sigmas = 3.0, .aid_confirm_s = 60.0, .rover_side = FX_MOUNT_RAW,
                    .heading_offset_deg = 0.0};
}

static double deg(double r) { return r * (180.0 / PI); }
static double pymod(double a, double m) {          /* Python's a % m for m > 0 */
    double r = fmod(a, m);
    return r < 0 ? r + m : r;
}
static double azimuth_deg(const double b[3]) { return pymod(deg(atan2(b[0], b[1])), 360.0); }
static double tilt_deg(const double b[3]) { return deg(atan2(b[2], hypot(b[0], b[1]))); }
static double angdiff(double a, double b) { return fabs(pymod(a - b + 180.0, 360.0) - 180.0); }

static void add(char *out, int cap, const char *item) {
    size_t l = strlen(out);
    snprintf(out + l, (size_t)cap - l, "%s%s", l ? ";" : "", item);
}

static void default_search(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack,
                           const fxs_rot_t *const *rot, int n, const fxs_window_t *win, fxs_result_t *out) {
    (void)ctx;
    fxs_search_rot(c, stack, rot, n, win, out);
}

static void to_search(fx_solver_t *s) {
    s->state = FX_SEARCH;
    fxt_reset(&s->tracker);
    s->n_stack = 0;
    s->n_agree = 0;
    s->fail = 0;
    s->has_hold = 0;
    s->n_track = 0;
    s->has_unconfirmed = 0;
}

void fx_solver_init(fx_solver_t *s, const fx_cfg_t *cfg) {
    s->cfg = *cfg;
    fxs_init(&s->scfg, cfg->baseline_m, cfg->min_dd, cfg->stack_agree_ratio);
    s->search = default_search;
    s->search_ctx = NULL;
    fxt_init(&s->tracker, &s->cfg);
    to_search(s);
}

void fx_solver_reset(fx_solver_t *s) { to_search(s); }

static void to_epoch(const fxd_t *d, fxs_epoch_t *e) {
    e->n = d->n;
    for (int k = 0; k < d->n; k++) {
        for (int i = 0; i < 3; i++) e->g[k][i] = (float)(d->u[k][i] / d->lam[k]);
        e->phi[k] = d->phi[k];
    }
}

static void systems_all(const fxd_t *d, char out[4]) {
    static const char order[] = "CEG";
    int n = 0;
    for (int s = 0; s < 3; s++)
        for (int k = 0; k < d->n; k++)
            if (d->sat[k].sys == order[s]) {
                out[n++] = order[s];
                break;
            }
    out[n] = 0;
}

/* compass.search.search into r: the ranking (s->search), then integers and the constrained fit from the best
 * candidate. dd is the newest stacked epoch's double differences. */
static void search(fx_solver_t *s, const fxd_t *dd, const fxs_epoch_t *const *stack, const fxs_rot_t *const *rot,
                   int n, const fxs_window_t *win, fx_search_result_t *r) {
    const fx_cfg_t *c = &s->cfg;
    r->accepted = 0;
    r->ratio = 0.0;
    r->n_dd = dd->n;
    r->reasons[0] = 0;
    systems_all(dd, r->systems);
    fxs_result_t fr;
    s->search(s->search_ctx, &s->scfg, stack, rot, n, win, &fr);
    if (fr.status == FXS_COUNT || fr.status == FXS_WINDOW) {
        add(r->reasons, sizeof r->reasons, fr.status == FXS_COUNT ? "count" : "window");
        return;
    }
    r->ratio = fr.ratio;
    double u[3], b[3];
    fxs_cell_unit(fr.best, u);
    for (int i = 0; i < 3; i++) b[i] = c->baseline_m * u[i];
    for (int it = 0; it < 2; it++) {
        for (int k = 0; k < dd->n; k++) {
            r->N[k] = (int32_t)nearbyint(
                dd->phi[k] - (dd->u[k][0] * b[0] + dd->u[k][1] * b[1] + dd->u[k][2] * b[2]) / dd->lam[k]);
            for (int i = 0; i < 3; i++) s->a[k][i] = dd->u[k][i] / dd->lam[k];
            s->y[k] = dd->phi[k] - (double)r->N[k];
        }
        if (fxl_solve(dd->n, (const double(*)[3])s->a, s->y, c->baseline_m, c->sigma_phase_cyc, c->sigma_len_m, b,
                      &r->fit)) {
            add(r->reasons, sizeof r->reasons, "singular");
            return;
        }
        for (int i = 0; i < 3; i++) b[i] = r->fit.b[i];
    }
    fxt_check(c, &r->fit, r->systems, c->min_dd, ';', r->reasons, sizeof r->reasons);
    if (r->ratio < c->ratio_min) add(r->reasons, sizeof r->reasons, "ratio");
    r->accepted = r->reasons[0] == 0;
}

/* Solver._out */
static void out_fix(const fx_solver_t *s, fx_solution_t *o, int state, const fxl_fit_t *f, int n_dd,
                    const char *systems) {
    const fx_cfg_t *c = &s->cfg;
    const double *b = f->b;
    double a = azimuth_deg(b), t = tilt_deg(b);
    if (c->rover_side == FX_MOUNT_STARBOARD) {
        a = pymod(a - 90.0 - c->heading_offset_deg, 360.0);
        t = -t;
    } else if (c->rover_side == FX_MOUNT_PORT) {
        a = pymod(a + 90.0 - c->heading_offset_deg, 360.0);
    }
    double E = b[0], N = b[1], U = b[2], H2 = E * E + N * N, H = sqrt(H2);
    double ja[3] = {N / H2, -E / H2, 0.0};
    double jt[3] = {-E * U / (H * (H2 + U * U)), -N * U / (H * (H2 + U * U)), H2 / (H * (H2 + U * U))};
    double va = 0.0, vt = 0.0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            va += ja[i] * f->cov[i][j] * ja[j];
            vt += jt[i] * f->cov[i][j] * jt[j];
        }
    o->state = state;
    o->has_fix = 1;
    o->heading_deg = a;
    o->roll_deg = t;
    o->sigma_heading_deg = deg(sqrt(va > 0.0 ? va : 0.0));
    o->sigma_roll_deg = deg(sqrt(vt > 0.0 ? vt : 0.0));
    for (int i = 0; i < 3; i++) o->baseline[i] = b[i];
    o->length_err_m = f->free_len - c->baseline_m;
    o->n_dd = n_dd;
    snprintf(o->systems, sizeof o->systems, "%s", systems);
}

static void out_plain(fx_solution_t *o, int state, int n_dd, const char *systems) {
    o->state = state;
    o->n_dd = n_dd;
    snprintf(o->systems, sizeof o->systems, "%s", systems);
}

static double spread(const double *az, int n) {      /* geo.circ_spread */
    double m = 0.0;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) m = fmax(m, angdiff(az[i], az[j]));
    return m;
}

/* -- the gyro aid (compass.fusion.aid) ---------------------------------------------------------------------- */
static void pred_window(const fx_cfg_t *c, const fx_pred_t *p, fxs_window_t *w) {      /* aid.window */
    w->az = p->az_deg;
    w->tilt = p->tilt_deg;
    w->ha = fmax(c->aid_window_deg, c->aid_window_sigmas * p->sig_az_deg);
    w->ht = fmax(c->aid_window_tilt_deg, c->aid_window_sigmas * p->sig_tilt_deg);
}

static int outside(const fx_cfg_t *c, const double b[3], const fx_pred_t *p) {           /* aid.outside */
    fxs_window_t w;
    pred_window(c, p, &w);
    return angdiff(azimuth_deg(b), w.az) > w.ha || fabs(tilt_deg(b) - w.tilt) > w.ht;
}

/* aid.screen_dd: the rows whose fractional phase agrees with the prediction, into out; -1 for None */
static int screen_dd(const fx_cfg_t *c, const fxd_t *dd, const fx_pred_t *p, fxd_t *out) {
    double b[3];
    for (int i = 0; i < 3; i++) b[i] = p->b_enu[i] * c->baseline_m;
    int n = 0;
    *out = *dd;
    for (int k = 0; k < dd->n; k++) {
        double x = dd->phi[k] - (dd->u[k][0] * b[0] + dd->u[k][1] * b[1] + dd->u[k][2] * b[2]) / dd->lam[k];
        if (fabs(x - nearbyint(x)) > fxt_aid_threshold(c, p, dd->lam[k])) continue;
        out->sat[n] = dd->sat[k], out->ref[n] = dd->ref[k], out->freq[n] = dd->freq[k], out->lam[n] = dd->lam[k];
        for (int i = 0; i < 3; i++) out->u[n][i] = dd->u[k][i];
        out->phi[n] = dd->phi[k], out->el[n] = dd->el[k], out->slip[n] = dd->slip[k];
        n++;
    }
    out->n = n;
    if (n < c->min_dd || 3 * n < 2 * dd->n) return -1;
    return 0;
}

/* StackAid.rotate for one baseline (ENU): b at the current epoch -> the same antenna pair at the older one */
static void rotate_one(const double M[3][3], const double u1[3], const double b[3], double out[3]) {
    double U[3] = {b[1], b[0], -b[2]};
    double d = atan2(U[1], U[0]) - atan2(u1[1], u1[0]), c = cos(d), s = sin(d);
    double X[3] = {c * U[0] + s * U[1], -s * U[0] + c * U[1], U[2]}, Y[3];
    for (int i = 0; i < 3; i++) Y[i] = M[i][0] * X[0] + M[i][1] * X[1] + M[i][2] * X[2];
    double Z[3] = {c * Y[0] - s * Y[1], s * Y[0] + c * Y[1], Y[2]};
    out[0] = Z[1], out[1] = Z[0], out[2] = -Z[2];
}

static void push_stack(fx_solver_t *s, int32_t t, const fxd_t *dd) {     /* deque(maxlen=stack_k).append */
    if (s->n_stack == s->cfg.stack_k) {
        memmove(&s->stack[0], &s->stack[1], (size_t)(s->n_stack - 1) * sizeof s->stack[0]);
        memmove(&s->stack_tow[0], &s->stack_tow[1], (size_t)(s->n_stack - 1) * sizeof s->stack_tow[0]);
        s->n_stack--;
    }
    s->stack_tow[s->n_stack] = t;
    to_epoch(dd, &s->stack[s->n_stack++]);
}

/* Solver._stacked: the stack, the older epochs rotated by the gyro where it can (rot[i] NULL: as unaided) */
static void stacked(fx_solver_t *s, int32_t t, const fx_aid_t *aid, const fxs_epoch_t **ptr, fxs_rot_t *rots,
                    const fxs_rot_t **rot) {
    for (int i = 0; i < s->n_stack; i++) {
        ptr[i] = &s->stack[i];
        rot[i] = NULL;
    }
    if (!aid || s->n_stack < 2) return;
    for (int i = 0; i < s->n_stack - 1; i++) {      /* the newest is this epoch: not rotated */
        double M[3][3], u1[3];
        if (aid->rotation(aid->ctx, s->stack_tow[i], t, M, u1)) continue;
        fxs_make_rot((const double(*)[3])M, u1, &rots[i]);
        rot[i] = &rots[i];
    }
}

/* Solver._agreeing: with the aid, the current fix carried back to each earlier fix's epoch */
static int agreeing(const fx_solver_t *s, int32_t t, const fx_aid_t *aid) {
    double az[FX_MAXAGREE];
    int n = s->n_agree;
    if (aid) {
        const double *b_now = s->agree_b[n - 1];
        double a_now = azimuth_deg(b_now);
        int ok = 1;
        az[0] = a_now;
        for (int i = 0; i < n - 1; i++) {
            double M[3][3], u1[3], m[3];
            if (aid->rotation(aid->ctx, s->agree_t[i], t, M, u1)) {
                ok = 0;
                break;
            }
            rotate_one((const double(*)[3])M, u1, b_now, m);
            az[i + 1] = pymod(a_now + azimuth_deg(s->agree_b[i]) - azimuth_deg(m), 360.0);
        }
        if (ok) return spread(az, n) <= s->cfg.agree_deg;
    }
    for (int i = 0; i < n; i++) az[i] = azimuth_deg(s->agree_b[i]);
    return spread(az, n) <= s->cfg.agree_deg;
}

static void st_search(fx_solver_t *s, int32_t t, const fxd_t *dd, const fx_aid_t *aid, const fx_pred_t *pred,
                      fx_solution_t *o) {
    const fx_cfg_t *c = &s->cfg;
    if (dd->n == 0) {
        s->n_agree = 0;
        o->state = FX_SEARCH;
        add(o->flags, sizeof o->flags, "no-dd");
        return;
    }
    push_stack(s, t, dd);
    const fxs_epoch_t *ptr[FXS_MAXSTACK];
    const fxs_rot_t *rot[FXS_MAXSTACK];
    fxs_rot_t rots[FXS_MAXSTACK];
    stacked(s, t, aid, ptr, rots, rot);
    int n = s->n_stack;
    search(s, dd, ptr, rot, n, NULL, &s->sr);
    fx_search_result_t *r = &s->sr;
    int aided = 0, usable = pred && pred->usable;
    if (usable && r->accepted && r->ratio < c->xcheck_ratio && outside(c, r->fit.b, pred)) {
        r->accepted = 0;
        add(r->reasons, sizeof r->reasons, "gyro");
    }
    /* the tracker's work buffer holds the screened epoch: the tracker is idle while searching */
    fxd_t *screened = &s->tracker.work;
    if (usable && !r->accepted && screen_dd(c, dd, pred, screened) == 0) {
        fxs_window_t w;
        pred_window(c, pred, &w);
        to_epoch(screened, &s->xcheck);
        ptr[n - 1] = &s->xcheck;
        rot[n - 1] = NULL;
        search(s, screened, ptr, rot, n, &w, &s->win);
        if (s->win.accepted && !outside(c, s->win.fit.b, pred)) {   /* the fit can leave the window */
            r = &s->win;
            dd = screened;
            aided = 1;
        }
    }
    o->has_ratio = 1;
    o->ratio = r->ratio;
    if (!r->accepted) {
        s->n_agree = 0;
        out_plain(o, FX_SEARCH, r->n_dd, r->systems);
        snprintf(o->flags, sizeof o->flags, "%s", r->reasons);
        return;
    }
    if (s->n_agree == c->agree_n) {
        memmove(&s->agree_b[0], &s->agree_b[1], (size_t)(s->n_agree - 1) * sizeof s->agree_b[0]);
        memmove(&s->agree_t[0], &s->agree_t[1], (size_t)(s->n_agree - 1) * sizeof s->agree_t[0]);
        memmove(&s->agree_aided[0], &s->agree_aided[1], (size_t)(s->n_agree - 1) * sizeof s->agree_aided[0]);
        s->n_agree--;
    }
    for (int i = 0; i < 3; i++) s->agree_b[s->n_agree][i] = r->fit.b[i];
    s->agree_t[s->n_agree] = t;
    s->agree_aided[s->n_agree] = (uint8_t)aided;
    s->n_agree++;
    if (s->n_agree == c->agree_n && agreeing(s, t, aid)) {
        fxt_start(&s->tracker, dd, r->N);
        for (int i = 0; i < 3; i++) s->tracker.b[i] = r->fit.b[i];
        s->tracker.has_b = 1;
        s->state = FX_TRACK;
        s->n_track = 0;
        out_fix(s, o, FX_TRACK, &r->fit, r->n_dd, r->systems);
        add(o->flags, sizeof o->flags, "fixed");
        int any_aided = 0;
        for (int i = 0; i < s->n_agree; i++) any_aided |= s->agree_aided[i];
        if (any_aided) {
            s->has_unconfirmed = 1;
            s->unconfirmed_since = t;
            add(o->flags, sizeof o->flags, "unconfirmed");
        } else if (pred && r->ratio >= c->xcheck_ratio && outside(c, r->fit.b, pred)) {
            add(o->flags, sizeof o->flags, "aid-disagree");     /* a strong unaided fix the filter disagrees with */
        }
        return;
    }
    out_plain(o, FX_SEARCH, r->n_dd, r->systems);
    add(o->flags, sizeof o->flags, "agreeing");
    if (aided) add(o->flags, sizeof o->flags, "aided");
}

/* Solver._confirm: an aided track is confirmed by the unaided search, contradicted, or times out */
static const char *confirm(fx_solver_t *s, int32_t t, const fxd_t *dd, const fx_aid_t *aid, const fxl_fit_t *fit) {
    const fx_cfg_t *c = &s->cfg;
    push_stack(s, t, dd);
    const fxs_epoch_t *ptr[FXS_MAXSTACK];
    const fxs_rot_t *rot[FXS_MAXSTACK];
    fxs_rot_t rots[FXS_MAXSTACK];
    stacked(s, t, aid, ptr, rots, rot);
    search(s, dd, ptr, rot, s->n_stack, NULL, &s->sr);
    if (s->sr.accepted) {
        if (angdiff(azimuth_deg(s->sr.fit.b), azimuth_deg(fit->b)) <= c->agree_deg) {
            s->has_unconfirmed = 0;
            return "confirmed";
        }
        return "confirm-disagree";
    }
    long long dt = (((long long)t - s->unconfirmed_since) % WEEK_MS + WEEK_MS) % WEEK_MS;
    if ((double)dt > c->aid_confirm_s * 1000.0) return "unconfirmed-timeout";
    return "unconfirmed";
}

static void sat_list(char *out, int cap, const char *head, const fx_sat_t *sats, int n) {
    char item[192];
    int l = snprintf(item, sizeof item, "%s", head);
    for (int i = 0; i < n && l < (int)sizeof item; i++)
        l += snprintf(item + l, sizeof item - (size_t)l, "%s%c%02d", i ? "," : "", sats[i].sys, sats[i].prn);
    add(out, cap, item);
}

static void st_track(fx_solver_t *s, int32_t t, const fxd_t *dd, const fx_aid_t *aid, const fx_pred_t *pred,
                     fx_solution_t *o) {
    const fx_cfg_t *c = &s->cfg;
    fxt_result_t *tr = &s->tr;
    fxt_step(&s->tracker, dd, pred && pred->usable ? pred : NULL, tr);
    if (tr->ok) {
        s->state = FX_TRACK;
        s->fail = 0;
        s->has_hold = 0;
        s->n_track++;
        char extra[48] = "";
        if (tr->aid_mismatch) add(extra, sizeof extra, "aid-mismatch");
        if (s->has_unconfirmed) {
            const char *how = confirm(s, t, dd, aid, &tr->fit);
            if (!strcmp(how, "confirm-disagree") || !strcmp(how, "unconfirmed-timeout")) {
                to_search(s);
                o->state = FX_SEARCH;
                add(o->flags, sizeof o->flags, how);
                return;
            }
            add(extra, sizeof extra, how);
        } else if (s->n_track % c->xcheck_every == 0) {
            to_epoch(dd, &s->xcheck);
            const fxs_epoch_t *ptr[1] = {&s->xcheck};
            search(s, dd, ptr, NULL, 1, NULL, &s->sr);
            fx_search_result_t *r = &s->sr;
            if (r->accepted && r->ratio >= c->xcheck_ratio &&
                angdiff(azimuth_deg(r->fit.b), azimuth_deg(tr->fit.b)) > c->xcheck_deg) {
                to_search(s);
                o->state = FX_SEARCH;
                add(o->flags, sizeof o->flags, "xcheck-disagree");
                return;
            }
        }
        out_fix(s, o, FX_TRACK, &tr->fit, tr->n_used, tr->systems);
        if (tr->n_refixed) sat_list(o->flags, sizeof o->flags, "refixed:", tr->refixed, tr->n_refixed);
        if (tr->n_slipped) sat_list(o->flags, sizeof o->flags, "slipped:", tr->slipped, tr->n_slipped);
        if (extra[0]) add(o->flags, sizeof o->flags, extra);
        return;
    }
    if (!strcmp(tr->reason, "few")) {
        s->state = FX_HOLD;
        if (!s->has_hold) {
            s->hold_since = t;
            s->has_hold = 1;
        }
        long long dt = (((long long)t - s->hold_since) % WEEK_MS + WEEK_MS) % WEEK_MS;
        if ((double)dt > c->hold_timeout_s * 1000.0) {
            to_search(s);
            o->state = FX_SEARCH;
            add(o->flags, sizeof o->flags, "hold-timeout");
            return;
        }
        out_plain(o, FX_HOLD, tr->n_used, "");
        add(o->flags, sizeof o->flags, "few");
        return;
    }
    s->fail++;
    if (s->fail >= 2) {
        to_search(s);
        o->state = FX_SEARCH;
        add(o->flags, sizeof o->flags, "track-failed");
        add(o->flags, sizeof o->flags, tr->reason);
        return;
    }
    out_plain(o, FX_TRACK, tr->n_used, "");     /* the state itself is left as it was (TRACK or HOLD) */
    add(o->flags, sizeof o->flags, "invalid");
    add(o->flags, sizeof o->flags, tr->reason);
}

void fx_solver_step(fx_solver_t *s, int32_t tow_ms, const fxd_t *dd, const fx_aid_t *aid, fx_solution_t *o) {
    memset(o, 0, sizeof *o);
    o->tow_ms = tow_ms;
    if (!dd) {
        o->state = s->state;
        add(o->flags, sizeof o->flags, "no-position");
        return;
    }
    fx_pred_t p;
    const fx_pred_t *pred = aid && aid->predict(aid->ctx, tow_ms, &p) == 0 ? &p : NULL;
    if (s->state == FX_TRACK || s->state == FX_HOLD)
        st_track(s, tow_ms, dd, aid, pred, o);
    else
        st_search(s, tow_ms, dd, aid, pred, o);
}
