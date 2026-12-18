/* The C filter and fusion (fx_filter.c, fx_fusion.c) against compass.fusion.Fusion, from the vectors of
 * tools/make_fusion_vectors.py. The C is not bit-exact by design (clones instead of rewind and replay, a lazy
 * covariance, preintegrated rotations), so this measures the differences per scenario and prints them; the
 * pytest wrapper (tests/test_fx_fusion.py) holds the limits. Usage: test_fusion VECTORS.csv */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_fusion.h"

static char *field(char **p) {
    char *s = *p;
    if (!s) return "";
    char *c = strchr(s, ',');
    if (c) {
        *c = 0;
        *p = c + 1;
    } else {
        *p = NULL;
    }
    return s;
}
static double num(char **p) {
    const char *s = field(p);
    return strcmp(s, "none") ? strtod(s, NULL) : NAN;
}
static double angdiff(double a, double b) { return fabs(fmod(fmod(a - b + 180.0, 360.0) + 360.0, 360.0) - 180.0); }
static double vangle_deg(const double a[3], const double b[3]) {
    double d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    double na = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), nb = sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    double c = d / (na * nb), x[3] = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    return atan2(sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) / (na * nb), c) * 180.0 / M_PI;
}

typedef struct {                      /* per scenario */
    char name[96];
    int sols, used_diff, acc_diff, reason_diff, state_diff, fused_diff, counts_diff;
    int preds, pred_ok_diff, usable_diff, rots, rot_ok_diff;
    int both_heading, both_fused;
    double max_nis_rel, max_hdg, max_sig_rel, max_bias_dps, max_e_deg, max_fused, max_pred_deg, max_pred_sig,
        max_rot, max_u1_deg, max_roll, max_pitch;
    char first[200];                  /* the first decision that differed */
} stats_t;

static double hd[400000];             /* this scenario's heading differences, both in "heading" */
static int nhd;
static double last_hdg;
static int cmpd(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}
static double pct(double q) {
    if (!nhd) return 0.0;
    qsort(hd, nhd, sizeof hd[0], cmpd);
    return hd[(int)(q * (nhd - 1) + 0.5)];
}

static void report(const stats_t *s) {
    printf("HEADING %s n=%d p50=%.3g p95=%.3g final=%.3g\n", s->name, nhd, pct(0.5), pct(0.95), last_hdg);
    printf("SCENARIO %s sols=%d used_diff=%d acc_diff=%d reason_diff=%d state_diff=%d fused_diff=%d counts_diff=%d "
           "preds=%d pred_ok_diff=%d usable_diff=%d rots=%d rot_ok_diff=%d both_heading=%d max_nis_rel=%.3g "
           "max_hdg=%.3g max_roll=%.3g max_pitch=%.3g max_sig_rel=%.3g max_bias_dps=%.3g max_e_deg=%.3g "
           "max_fused=%.3g max_pred_deg=%.3g max_pred_sig=%.3g max_rot=%.3g max_u1_deg=%.3g\n",
           s->name, s->sols, s->used_diff, s->acc_diff, s->reason_diff, s->state_diff, s->fused_diff,
           s->counts_diff, s->preds, s->pred_ok_diff, s->usable_diff, s->rots, s->rot_ok_diff, s->both_heading,
           s->max_nis_rel, s->max_hdg, s->max_roll, s->max_pitch, s->max_sig_rel, s->max_bias_dps, s->max_e_deg,
           s->max_fused, s->max_pred_deg, s->max_pred_sig, s->max_rot, s->max_u1_deg);
    if (s->first[0]) printf("  first difference: %s\n", s->first);
}

static fxu_t fu;
static fxf_params_t prm;

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: test_fusion VECTORS.csv\n");
        return 2;
    }
    FILE *in = fopen(argv[1], "r");
    if (!in) {
        printf("cannot open %s\n", argv[1]);
        return 2;
    }
    fxf_params_default(&prm);
    int trace = argc > 2 && !strcmp(argv[2], "--trace") ? 1 : argc > 2 && !strcmp(argv[2], "--trace2") ? 2 : 0;
    static char line[4096];
    stats_t st;
    int have = 0;
    fxu_result_t cres = {0};
    int32_t sol_tow = 0;
    while (fgets(line, sizeof line, in)) {
        line[strcspn(line, "\r\n")] = 0;
        if (line[0] == '#' || !line[0]) continue;
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "scenario")) {
            if (have) report(&st);
            memset(&st, 0, sizeof st);
            nhd = 0, last_hdg = 0.0;
            have = 1;
            snprintf(st.name, sizeof st.name, "%s", field(&p));
            int stbd = atoi(field(&p));
            fxu_init(&fu, stbd, 0.0, 2.0, &prm);
        } else if (!strcmp(tag, "imu")) {
            fx_imu_t s;
            s.t_us = strtoll(field(&p), NULL, 10);
            for (int i = 0; i < 3; i++) s.gyro[i] = num(&p);
            for (int i = 0; i < 3; i++) s.acc[i] = num(&p);
            fxu_imu(&fu, &s);
        } else if (!strcmp(tag, "pred")) {
            int32_t tow = atoi(field(&p));
            int ok = atoi(field(&p));
            fx_pred_t c;
            int cok = fxu_predict(&fu, tow, &c) == 0;
            st.preds++;
            if (ok != cok) {
                if (trace) printf("  pred differs at %d: python %d C %d (C state %d, t-hist %lld ms)\n", tow % 100000, ok, cok,
                                  fu.filter.state, (long long)(fu.filter.t - fu.filter.hist_start) / 1000);
                st.pred_ok_diff++;
                if (!st.first[0]) snprintf(st.first, sizeof st.first, "pred at %d: python %d, C %d", tow, ok, cok);
                continue;
            }
            if (!ok) continue;
            double b[3], az, tl, sa, stt;
            for (int i = 0; i < 3; i++) b[i] = num(&p);
            az = num(&p), tl = num(&p), sa = num(&p), stt = num(&p);
            (void)az, (void)tl;
            int usable = atoi(field(&p));
            st.max_pred_deg = fmax(st.max_pred_deg, vangle_deg(b, c.b_enu));
            st.max_pred_sig = fmax(st.max_pred_sig, fmax(fabs(sa - c.sig_az_deg), fabs(stt - c.sig_tilt_deg)));
            if (usable != c.usable) st.usable_diff++;
        } else if (!strcmp(tag, "rot")) {
            int32_t frm = atoi(field(&p)), to = atoi(field(&p));
            int ok = atoi(field(&p));
            double M[3][3], u1[3];
            int cok = fxu_rotation(&fu, frm, to, M, u1) == 0;
            st.rots++;
            if (ok != cok) {
                if (trace) {
                    const fxf_t *f = &fu.filter;
                    double bs[3];
                    fxf_bias_sigma(&fu.filter, bs);
                    printf("  rot %d->%d differs: python %d C %d; C state %d t %lld hist %d from %lld, nseg %d "
                           "(first %lld), open %lld, ready %d (bias sigma %.4f %.4f %.4f deg/s)\n", frm, to, ok, cok,
                           f->state, (long long)f->t, f->has_hist, (long long)f->hist_start, f->nseg,
                           (long long)(f->nseg ? f->seg[0].t0 : -1), (long long)f->open.t0, fxu_ready(&fu),
                           bs[0] * 57.29578, bs[1] * 57.29578, bs[2] * 57.29578);
                }
                st.rot_ok_diff++;
                if (!st.first[0])
                    snprintf(st.first, sizeof st.first, "rot %d->%d: python %d, C %d", frm, to, ok, cok);
                continue;
            }
            if (!ok) continue;
            double pm[9], pu[3];
            for (int i = 0; i < 9; i++) pm[i] = num(&p);
            for (int i = 0; i < 3; i++) pu[i] = num(&p);
            for (int i = 0; i < 9; i++) st.max_rot = fmax(st.max_rot, fabs(pm[i] - M[i / 3][i % 3]));
            st.max_u1_deg = fmax(st.max_u1_deg, vangle_deg(pu, u1));
        } else if (!strcmp(tag, "sol")) {
            fx_solution_t s;
            memset(&s, 0, sizeof s);
            s.tow_ms = sol_tow = atoi(field(&p));
            s.state = atoi(field(&p));
            s.has_fix = atoi(field(&p));
            for (int i = 0; i < 3; i++) s.baseline[i] = num(&p);
            s.sigma_heading_deg = num(&p), s.sigma_roll_deg = num(&p), s.length_err_m = num(&p);
            snprintf(s.flags, sizeof s.flags, "%s", p ? p : "");
            cres = fxu_on_solution(&fu, &s);
            st.sols++;
            if (trace) {
                double a[3];
                fxf_attitude_deg(&fu.filter, a);
                printf("  C %s %d state %d [%.3f, %.3f, %.3f] acq", st.name, s.tow_ms % 100000, fu.filter.state,
                       a[0], a[1], a[2]);
                for (int i = 0; i < fu.filter.n_acq; i++)
                    printf(" (%.2f, %.3f)", (double)(fu.filter.acq_t[i] % 100000000) / 1e6,
                           fu.filter.acq_d[i] * 180 / M_PI);
                printf("\n");
            }
        } else if (!strcmp(tag, "py")) {
            int used = atoi(field(&p)), acc = atoi(field(&p)), reason = atoi(field(&p));
            double nis = num(&p);
            int state = atoi(field(&p));
            double rph[3], sg, bg[3], s, e, cr[3];
            for (int i = 0; i < 3; i++) rph[i] = num(&p);
            sg = num(&p);
            for (int i = 0; i < 3; i++) bg[i] = num(&p);
            s = num(&p), e = num(&p);
            (void)s;
            int has_fused = atoi(field(&p));
            double fh = num(&p), fsg = num(&p);
            (void)fsg;
            int counts[7];
            for (int i = 0; i < 7; i++) counts[i] = atoi(field(&p));
            fxf_t *f = &fu.filter;
            int cused = cres.used, cacc = cused && cres.r.accepted, creason = cused ? cres.r.reason : 0;
            if (used != cused) st.used_diff++;
            if (acc != cacc) st.acc_diff++;
            if (used && cused && !acc && !cacc && reason != creason) st.reason_diff++;
            if ((used != cused || acc != cacc || (!acc && reason != creason)) && !st.first[0])
                snprintf(st.first, sizeof st.first, "fix at %d: python used %d accepted %d %s; C %d %d %s (nis %.3g / %.3g)",
                         sol_tow, used, acc, fxf_reason[reason], cused, cacc, fxf_reason[creason], nis,
                         cres.r.nis);
            if (used && cused && !isnan(nis) && !isnan(cres.r.nis))
                st.max_nis_rel = fmax(st.max_nis_rel, fabs(nis - cres.r.nis) / fmax(1.0, nis));
            if (trace == 2) {
                double a[3], cs = fxf_sigma_heading_deg(f);
                fxf_attitude_deg(f, a);
                printf("  %s %d py %d%d%s %.3f s%.3f | C %d%d%s %.3f s%.3f  counts py %d/%d/%d/%d C %d/%d/%d/%d\n", st.name,
                       sol_tow % 100000, used, acc, fxf_reason[reason], rph[2], sg, cused, cacc, fxf_reason[creason],
                       a[2], cs, counts[1], counts[2], counts[4], counts[5], fu.counts.accepted, fu.counts.gated,
                       fu.counts.resets, fu.counts.aid_resets);
            }
            if (state != f->state) {
                st.state_diff++;
                if (!st.first[0])
                    snprintf(st.first, sizeof st.first, "state at %d: python %d, C %d", sol_tow, state, f->state);
            }
            if (state == FXF_HEADING && f->state == FXF_HEADING) {
                st.both_heading++;
                fxf_attitude_deg(f, cr);
                st.max_roll = fmax(st.max_roll, fabs(rph[0] - cr[0]));
                st.max_pitch = fmax(st.max_pitch, fabs(rph[1] - cr[1]));
                st.max_hdg = fmax(st.max_hdg, angdiff(rph[2], cr[2]));
                if (nhd < (int)(sizeof hd / sizeof hd[0])) hd[nhd++] = angdiff(rph[2], cr[2]);
                last_hdg = angdiff(rph[2], cr[2]);
                double csg = fxf_sigma_heading_deg(f);
                st.max_sig_rel = fmax(st.max_sig_rel, fabs(sg - csg) / fmax(sg, 1e-3));
            }
            if (state != FXF_OFF && f->state != FXF_OFF) {
                for (int i = 0; i < 3; i++) st.max_bias_dps = fmax(st.max_bias_dps, fabs(bg[i] - f->bg[i]) * 180 / M_PI);
                st.max_e_deg = fmax(st.max_e_deg, fabs(e - f->e) * 180 / M_PI);
                if (trace == 2)
                    printf("  bias %d: dz %.5f dps (py %.5f C %.5f), hdg diff %.4f\n", sol_tow % 100000,
                           (bg[2] - f->bg[2]) * 180 / M_PI, bg[2] * 180 / M_PI, f->bg[2] * 180 / M_PI, last_hdg);
            }
            double ch, cs;
            int cf = fxu_heading(&fu, &ch, &cs);
            if (cf != has_fused) st.fused_diff++;
            if (cf && has_fused) st.both_fused++, st.max_fused = fmax(st.max_fused, angdiff(fh, ch));
            const fxu_counts_t *c = &fu.counts;
            int cc[7] = {c->fixes, c->accepted, c->gated, c->unusable, c->resets, c->aid_resets, c->unconfirmed};
            if (memcmp(cc, counts, sizeof cc)) st.counts_diff = 1;
        }
    }
    if (have) report(&st);
    return 0;
}
