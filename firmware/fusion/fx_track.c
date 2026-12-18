#include "fx_track.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846

static int same_group(const fxd_t *d, int k, char sys, double freq) { return d->sat[k].sys == sys && d->freq[k] == freq; }

static int find(const fxt_t *t, char sys, double freq, uint8_t prn) {
    for (int i = 0; i < t->n_int; i++)
        if (t->M[i].sys == sys && t->M[i].prn == prn && t->M[i].freq == freq) return i;
    return -1;
}

static void set_int(fxt_t *t, char sys, double freq, uint8_t prn, int32_t n) {
    int i = find(t, sys, freq, prn);
    if (i < 0) {
        if (t->n_int == FXT_MAXN) return;
        i = t->n_int++;
        t->M[i] = (fxt_int_t){sys, prn, freq, 0};
    }
    t->M[i].n = n;
}

static int known(const fxt_t *t, const fxd_t *d, int k) {
    return find(t, d->sat[k].sys, d->freq[k], d->sat[k].prn) >= 0 && find(t, d->sat[k].sys, d->freq[k], d->ref[k].prn) >= 0;
}

static int32_t carried(const fxt_t *t, const fxd_t *d, int k) {
    return t->M[find(t, d->sat[k].sys, d->freq[k], d->sat[k].prn)].n -
           t->M[find(t, d->sat[k].sys, d->freq[k], d->ref[k].prn)].n;
}

/* Tracker._drop: forget the row's satellite integer, and report it */
static void drop(fxt_t *t, const fxd_t *d, int k, fxt_result_t *o) {
    int i = find(t, d->sat[k].sys, d->freq[k], d->sat[k].prn);
    if (i < 0) return;
    t->M[i] = t->M[--t->n_int];
    if (o->n_slipped < FXT_MAXN) o->slipped[o->n_slipped++] = d->sat[k];
}

void fxt_init(fxt_t *t, const fx_cfg_t *cfg) {
    t->cfg = cfg;
    fxt_reset(t);
}

void fxt_reset(fxt_t *t) {
    t->n_int = 0;
    t->n_gf = 0;
    t->has_b = 0;
}

void fxt_start(fxt_t *t, const fxd_t *dd, const int32_t *N) {
    fxt_reset(t);
    for (int k = 0; k < dd->n; k++) {
        set_int(t, dd->sat[k].sys, dd->freq[k], dd->ref[k].prn, 0);
        set_int(t, dd->sat[k].sys, dd->freq[k], dd->sat[k].prn, N[k]);
    }
}

/* Tracker._gf_check: a jump in L1 - L5 (metres) between epochs is a slip on one of them: drop both */
static void gf_check(fxt_t *t, const fxd_t *d, fxt_result_t *o) {
    int nn = 0;
    for (int k = 0; k < d->n; k++) {
        if (d->freq[k] == FX_L5_HZ) continue;
        for (int j = 0; j < d->n; j++) {
            if (!(d->freq[j] == FX_L5_HZ && d->sat[j].sys == d->sat[k].sys && d->sat[j].prn == d->sat[k].prn &&
                  d->ref[j].prn == d->ref[k].prn))
                continue;
            char sys = d->sat[k].sys;
            uint8_t sat = d->sat[k].prn, ref = d->ref[k].prn;
            double gf = d->lam[k] * d->phi[k] - d->lam[j] * d->phi[j];
            for (int i = 0; i < t->n_gf; i++)
                if (t->gf[i].sys == sys && t->gf[i].sat == sat && t->gf[i].ref == ref &&
                    fabs(gf - t->gf[i].gf) > t->cfg->gf_jump_m) {
                    drop(t, d, k, o);
                    drop(t, d, j, o);
                }
            int i = 0;
            while (i < nn && !(t->gf_new[i].sys == sys && t->gf_new[i].sat == sat && t->gf_new[i].ref == ref)) i++;
            if (i == nn) {
                if (nn == FXS_MAXDD) continue;
                nn++;
            }
            t->gf_new[i] = (fxt_gf_t){sys, sat, ref, gf};
        }
    }
    memcpy(t->gf, t->gf_new, (size_t)nn * sizeof t->gf[0]);
    t->n_gf = nn;
}

/* DDSet.rereference: express the (sys, freq) group relative to new_ref, one of its row satellites */
static void rereference(fxd_t *d, char sys, double freq, uint8_t new_ref) {
    int kn = -1;
    for (int k = 0; k < d->n && kn < 0; k++)
        if (same_group(d, k, sys, freq) && d->sat[k].prn == new_ref) kn = k;
    if (kn < 0) return;
    fx_sat_t old = d->ref[kn];
    double un[3] = {d->u[kn][0], d->u[kn][1], d->u[kn][2]}, phn = d->phi[kn];
    for (int k = 0; k < d->n; k++) {
        if (!same_group(d, k, sys, freq)) continue;
        d->ref[k] = (fx_sat_t){sys, new_ref};
        if (k == kn) {                       /* this row becomes (old ref - new ref); its el is left as is */
            d->sat[k] = old;
            for (int i = 0; i < 3; i++) d->u[k][i] = -un[i];
            d->phi[k] = -phn;
        } else {
            for (int i = 0; i < 3; i++) d->u[k][i] -= un[i];
            d->phi[k] -= phn;
        }
    }
}

/* Tracker._rebase: a group whose reference has no carried integer moves to its highest row satellite that has one */
static void rebase(fxt_t *t, fxd_t *d) {
    char gs[FXS_MAXDD];
    double gfq[FXS_MAXDD];
    int ng = 0;
    for (int k = 0; k < d->n; k++) {
        int i = 0;
        while (i < ng && !(gs[i] == d->sat[k].sys && gfq[i] == d->freq[k])) i++;
        if (i == ng) {
            gs[ng] = d->sat[k].sys;
            gfq[ng++] = d->freq[k];
        }
    }
    for (int i = 1; i < ng; i++)             /* sorted by (system, frequency), as Python's sorted() */
        for (int j = i; j > 0 && (gs[j - 1] > gs[j] || (gs[j - 1] == gs[j] && gfq[j - 1] > gfq[j])); j--) {
            char c = gs[j];
            gs[j] = gs[j - 1];
            gs[j - 1] = c;
            double f = gfq[j];
            gfq[j] = gfq[j - 1];
            gfq[j - 1] = f;
        }
    for (int g = 0; g < ng; g++) {
        int first = -1, best = -1;
        for (int k = 0; k < d->n; k++) {
            if (!same_group(d, k, gs[g], gfq[g])) continue;
            if (first < 0) first = k;
        }
        if (find(t, gs[g], gfq[g], d->ref[first].prn) >= 0) continue;
        for (int k = 0; k < d->n; k++)
            if (same_group(d, k, gs[g], gfq[g]) && find(t, gs[g], gfq[g], d->sat[k].prn) >= 0 &&
                (best < 0 || d->el[k] > d->el[best]))
                best = k;
        if (best >= 0) rereference(d, gs[g], gfq[g], d->sat[best].prn);
    }
}

static int solve(fxt_t *t, const fxd_t *d, const int *rows, int nr, fxl_fit_t *fit) {
    const fx_cfg_t *c = t->cfg;
    for (int i = 0; i < nr; i++) {
        int k = rows[i];
        for (int j = 0; j < 3; j++) t->a[i][j] = d->u[k][j] / d->lam[k];
        t->y[i] = d->phi[k] - (double)carried(t, d, k);
    }
    return fxl_solve(nr, (const double(*)[3])t->a, t->y, c->baseline_m, c->sigma_phase_cyc, c->sigma_len_m,
                     t->has_b ? t->b : NULL, fit);
}

static void systems_of(const fxd_t *d, const int *rows, int nr, char out[4]) {
    static const char order[] = "CEG";
    int n = 0;
    for (int s = 0; s < 3; s++)
        for (int i = 0; i < nr; i++)
            if (d->sat[rows[i]].sys == order[s]) {
                out[n++] = order[s];
                break;
            }
    out[n] = 0;
}

static void add(char *out, int cap, char sep, const char *item) {
    size_t l = strlen(out);
    snprintf(out + l, (size_t)cap - l, "%s%s", l ? (char[]){sep, 0} : "", item);
}

void fxt_check(const fx_cfg_t *c, const fxl_fit_t *fit, const char *systems, int min_dd, char sep, char *out,
               int cap) {
    out[0] = 0;
    if (fabs(fit->free_len - c->baseline_m) > c->len_tol_m) add(out, cap, sep, "length");
    const double *b = fit->b;
    if (fabs(atan2(b[2], hypot(b[0], b[1])) * (180.0 / PI)) > c->max_tilt_deg) add(out, cap, sep, "tilt");
    if (fit->n < min_dd) {
        add(out, cap, sep, "count");
    } else {
        double s = 0.0;
        for (int k = 0; k < fit->n; k++) s += fit->res[k] * fit->res[k];
        if (sqrt(s / fit->n) > c->res_rms_max_cyc) add(out, cap, sep, "residual");
    }
    if ((int)strlen(systems) < c->min_systems) add(out, cap, sep, "systems");
}

double fxt_aid_threshold(const fx_cfg_t *c, const fx_pred_t *pred, double lam) {
    double sig = fmax(pred->sig_az_deg, pred->sig_tilt_deg);
    double sp = c->baseline_m * (sig * (PI / 180.0)) / lam;
    return fmax(c->res_slip_cyc, c->aid_screen_sigmas * sqrt(c->sigma_phase_cyc * c->sigma_phase_cyc + sp * sp));
}

/* Tracker._pred_check with compass.fusion.aid.off_carried: carried integers off the prediction are slips, unless
 * over a third are off (then the prediction is wrong: 1, and nothing is dropped) */
static int pred_check(fxt_t *t, const fxd_t *d, const fx_pred_t *pred, fxt_result_t *o) {
    const fx_cfg_t *c = t->cfg;
    double b[3];
    for (int i = 0; i < 3; i++) b[i] = pred->b_enu[i] * c->baseline_m;
    int rows[FXS_MAXDD], nr = 0, n_bad = 0;
    uint8_t bad[FXS_MAXDD];
    for (int k = 0; k < d->n; k++)
        if (known(t, d, k)) rows[nr++] = k;
    if (!nr) return 0;
    for (int i = 0; i < nr; i++) {
        int k = rows[i];
        double x = d->phi[k] - (double)carried(t, d, k) -
                   (d->u[k][0] * b[0] + d->u[k][1] * b[1] + d->u[k][2] * b[2]) / d->lam[k];
        bad[i] = fabs(x) > fxt_aid_threshold(c, pred, d->lam[k]);
        n_bad += bad[i];
    }
    if (3 * n_bad > nr) return 1;
    for (int i = 0; i < nr; i++)       /* known() is re-evaluated by drop(): rows were listed first, as in Python */
        if (bad[i]) drop(t, d, rows[i], o);
    return 0;
}

void fxt_step(fxt_t *t, const fxd_t *dd, const fx_pred_t *pred, fxt_result_t *o) {
    const fx_cfg_t *c = t->cfg;
    o->ok = 0;
    o->has_fit = 0;
    o->n_used = 0;
    o->n_slipped = o->n_refixed = 0;
    o->systems[0] = o->reason[0] = 0;
    o->aid_mismatch = 0;
    for (int k = 0; k < dd->n; k++)
        if (dd->slip[k]) drop(t, dd, k, o);
    gf_check(t, dd, o);
    t->work = *dd;
    fxd_t *d = &t->work;
    rebase(t, d);
    if (pred) o->aid_mismatch = pred_check(t, d, pred, o);
    int rows[FXS_MAXDD], nr = 0;
    for (int k = 0; k < d->n; k++)
        if (known(t, d, k)) rows[nr++] = k;
    int have = 0;
    while (nr >= c->hold_min_sats) {
        if (solve(t, d, rows, nr, &o->fit)) break;
        int w = 0;
        for (int i = 1; i < nr; i++)
            if (fabs(o->fit.res[i]) > fabs(o->fit.res[w])) w = i;
        if (fabs(o->fit.res[w]) <= c->res_slip_cyc) {
            have = 1;
            break;
        }
        drop(t, d, rows[w], o);
        memmove(&rows[w], &rows[w + 1], (size_t)(nr - w - 1) * sizeof rows[0]);
        nr--;
    }
    if (!have) {
        o->n_used = nr;
        snprintf(o->reason, sizeof o->reason, "few");
        return;
    }
    for (int k = 0; k < d->n; k++) {
        int used = 0;
        for (int i = 0; i < nr && !used; i++) used = rows[i] == k;
        int r = find(t, d->sat[k].sys, d->freq[k], d->ref[k].prn);
        if (used || r < 0) continue;
        const double *b = o->fit.b;
        double x = d->phi[k] - (d->u[k][0] * b[0] + d->u[k][1] * b[1] + d->u[k][2] * b[2]) / d->lam[k];
        double nk = nearbyint(x);
        if (fabs(x - nk) <= c->refix_res_max_cyc) {
            set_int(t, d->sat[k].sys, d->freq[k], d->sat[k].prn, t->M[r].n + (int32_t)nk);
            rows[nr++] = k;
            o->refixed[o->n_refixed++] = d->sat[k];
        }
    }
    if (o->n_refixed && solve(t, d, rows, nr, &o->fit)) {
        o->n_used = nr;
        snprintf(o->reason, sizeof o->reason, "singular");
        return;
    }
    o->has_fit = 1;
    for (int i = 0; i < 3; i++) t->b[i] = o->fit.b[i];
    t->has_b = 1;
    o->n_used = nr;
    systems_of(d, rows, nr, o->systems);
    fxt_check(c, &o->fit, o->systems, c->hold_min_sats, ',', o->reason, sizeof o->reason);
    o->ok = o->reason[0] == 0;
}
