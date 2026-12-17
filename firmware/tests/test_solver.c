/* Host tests for fx_lsq, fx_track and fx_solver against the Python (tools/make_solver_vectors.py).
 * No argument: tests/vectors/lsq_cases.csv and solver_cases.csv. A path: dataset vectors under build/. Both replay
 * the Python's search ranking into the C solver, so every Solution must match: the search itself is checked by
 * test_search. --c-search PATH: the C's own search instead; near-ties may then send the two solvers different
 * ways for a while, so agreement is reported and only a floor is checked. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_lsq.h"
#include "fx_solver.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static FILE *open_or_die(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    return f;
}

static char *field(char **p) {          /* the next comma-separated field; empty fields are kept */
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

static int num(const char *s, double *v) {   /* 0 for "none" */
    if (!strcmp(s, "none")) return 0;
    *v = strtod(s, NULL);
    return 1;
}

static double rel(double a, double b) { return fabs(a - b) / fmax(1.0, fabs(b)); }

/* -- least squares ------------------------------------------------------------------------------------------ */
static void test_lsq(void) {
    FILE *f = open_or_die(VECTORS "/lsq_cases.csv");
    char line[8192];
    static double a[FXS_MAXDD][3], y[FXS_MAXDD], res[FXS_MAXDD];
    double b0[3], L = 0, sp = 0, sl = 0, eb[3], ecov[9], efree = 0;
    int n = 0, k = 0, has_b0 = 0, cases = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] == '#') continue;
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "lsq")) {
            n = atoi(field(&p));
            has_b0 = atoi(field(&p));
            for (int i = 0; i < 3; i++) b0[i] = strtod(field(&p), NULL);
            L = strtod(field(&p), NULL);
            sp = strtod(field(&p), NULL);
            sl = strtod(field(&p), NULL);
            k = 0;
        } else if (!strcmp(tag, "a")) {
            for (int i = 0; i < 3; i++) a[k][i] = strtod(field(&p), NULL);
            y[k++] = strtod(field(&p), NULL);
        } else if (!strcmp(tag, "fit")) {
            for (int i = 0; i < 3; i++) eb[i] = strtod(field(&p), NULL);
            for (int i = 0; i < 9; i++) ecov[i] = strtod(field(&p), NULL);
            efree = strtod(field(&p), NULL);
        } else if (!strcmp(tag, "res")) {
            for (int i = 0; i < n; i++) res[i] = strtod(field(&p), NULL);
            fxl_fit_t fit;
            CHECK(fxl_solve(n, (const double(*)[3])a, y, L, sp, sl, has_b0 ? b0 : NULL, &fit) == 0);
            double db = 0, dc = 0, dr = 0, scale = 0;
            for (int i = 0; i < 3; i++) db = fmax(db, fabs(fit.b[i] - eb[i]));
            for (int i = 0; i < 9; i++) scale = fmax(scale, fabs(ecov[i]));
            for (int i = 0; i < 9; i++) dc = fmax(dc, fabs(fit.cov[i / 3][i % 3] - ecov[i]) / scale);
            for (int i = 0; i < n; i++) dr = fmax(dr, fabs(fit.res[i] - res[i]));
            CHECK(db < 1e-10 && dc < 1e-7 && dr < 1e-10 && fabs(fit.free_len - efree) < 1e-10 && fit.n == n);
            if (!(db < 1e-10 && dc < 1e-7 && dr < 1e-10))
                printf("  lsq case %d: b %.3g, cov %.3g (rel), res %.3g\n", cases, db, dc, dr);
            cases++;
        }
    }
    fclose(f);
    CHECK(cases == 24);
}

/* -- solver replays ----------------------------------------------------------------------------------------- */
typedef struct {
    int n, status, ia, it;
    double ratio;
} rank_t;

static rank_t ranks[8];
static int n_ranks, used_ranks, rank_errors;

static void replay_search(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n,
                          fxs_result_t *out) {
    (void)ctx;
    (void)c;
    (void)stack;
    *out = (fxs_result_t){.status = FXS_COUNT, .best = -1, .s1 = UINT32_MAX, .s2 = UINT32_MAX};
    if (used_ranks >= n_ranks) {
        rank_errors++;
        return;
    }
    const rank_t *r = &ranks[used_ranks++];
    if (r->n != n) rank_errors++;
    out->status = (fxs_status_t)r->status;
    out->best = r->status == FXS_OK ? r->ia * FXS_NTILT + r->it : -1;
    out->ratio = r->ratio;
}

static int state_of(const char *s) { return !strcmp(s, "TRACK") ? FX_TRACK : !strcmp(s, "HOLD") ? FX_HOLD : FX_SEARCH; }
static const char *state_name(int s) { return s == FX_TRACK ? "TRACK" : s == FX_HOLD ? "HOLD" : "SEARCH"; }

static double angdiff(double a, double b) {
    double d = fmod(fabs(a - b), 360.0);
    return d > 180.0 ? 360.0 - d : d;
}

typedef struct {
    int epochs, mismatches, same_state, both_fix, c_fix, py_fix, hdg_over;
    double max_hdg;
    int n_ch, n_ph, n_truth;
    double (*ch)[2], (*ph)[2];  /* (tow ms, heading) of every fix, C and Python */
    double truth[8][4];         /* from tow, to tow, azimuth, tolerance */
} stats_t;

/* Compares one Solution; returns the reason it differs, or NULL. */
static const char *differs(const fx_solution_t *c, char *p) {
    static char why[512];
    double v[8];
    int has[8];
    int tow = atoi(field(&p));
    int state = state_of(field(&p));
    for (int i = 0; i < 8; i++) has[i] = num(field(&p), &v[i]);   /* heading .. length_err */
    int n_dd = atoi(field(&p));
    char *systems = field(&p);
    double ratio = 0;
    int has_ratio = num(field(&p), &ratio);
    char *flags = p ? p : "";
    if (tow != c->tow_ms) return "tow";
    if (state != c->state) return "state";
    if (has[0] != c->has_fix) return "has_fix";
    if (c->has_fix) {
        double cv[8] = {c->heading_deg, c->roll_deg, c->sigma_heading_deg, c->sigma_roll_deg, c->baseline[0],
                         c->baseline[1], c->baseline[2], c->length_err_m};
        if (angdiff(cv[0], v[0]) > 1e-6 || fabs(cv[1] - v[1]) > 1e-6) {
            snprintf(why, sizeof why, "heading/roll %.9f/%.9f vs %.9f/%.9f", cv[0], cv[1], v[0], v[1]);
            return why;
        }
        if (rel(cv[2], v[2]) > 1e-6 || rel(cv[3], v[3]) > 1e-6) return "sigmas";
        for (int i = 4; i < 8; i++)
            if (fabs(cv[i] - v[i]) > 1e-9) return "baseline/length";
    }
    if (n_dd != c->n_dd) return "n_dd";
    if (strcmp(systems, c->systems)) return "systems";
    if (has_ratio != c->has_ratio || (has_ratio && !(ratio == c->ratio || rel(c->ratio, ratio) < 1e-12)))
        return "ratio";
    if (strcmp(flags, c->flags)) {
        snprintf(why, sizeof why, "flags '%s' vs '%s'", c->flags, flags);
        return why;
    }
    return NULL;
}

static void run_solver_file(const char *path, int c_search, stats_t *st) {
    FILE *f = open_or_die(path);
    static char line[8192];
    static fx_solver_t s;
    static fxd_t dd;
    fx_cfg_t cfg;
    fx_solution_t sol;
    int has_dd = 0, shown = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] == '#') continue;
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "scenario")) {
            fx_cfg_default(&cfg);
            fx_solver_init(&s, &cfg);
        } else if (!strcmp(tag, "cfg")) {
            char *name = field(&p), *val = field(&p);
            if (!strcmp(name, "hold_timeout_s")) cfg.hold_timeout_s = strtod(val, NULL);
            else if (!strcmp(name, "heading_offset_deg")) cfg.heading_offset_deg = strtod(val, NULL);
            else if (!strcmp(name, "rover_side"))
                cfg.rover_side = !strcmp(val, "starboard") ? FX_MOUNT_STARBOARD : FX_MOUNT_PORT;
            else {
                printf("unknown cfg field %s\n", name);
                exit(2);
            }
            fx_solver_init(&s, &cfg);
        } else if (!strcmp(tag, "epoch")) {
            dd.tow_ms = atoi(field(&p));
            has_dd = atoi(field(&p)) >= 0;
            dd.n = 0;
            n_ranks = used_ranks = 0;
        } else if (!strcmp(tag, "row")) {
            int k = dd.n++;
            char *sat = field(&p), *ref = field(&p);
            dd.sat[k] = (fx_sat_t){sat[0], (uint8_t)atoi(sat + 1)};
            dd.ref[k] = (fx_sat_t){ref[0], (uint8_t)atoi(ref + 1)};
            dd.freq[k] = strtod(field(&p), NULL);
            dd.lam[k] = strtod(field(&p), NULL);
            for (int i = 0; i < 3; i++) dd.u[k][i] = strtod(field(&p), NULL);
            dd.phi[k] = strtod(field(&p), NULL);
            dd.el[k] = strtod(field(&p), NULL);
            dd.slip[k] = (uint8_t)atoi(field(&p));
        } else if (!strcmp(tag, "rank")) {
            rank_t *r = &ranks[n_ranks++];
            r->n = atoi(field(&p));
            r->status = atoi(field(&p));
            r->ia = atoi(field(&p));
            r->it = atoi(field(&p));
            r->ratio = strtod(field(&p), NULL);
        } else if (!strcmp(tag, "truth") && st->n_truth < 8) {
            for (int i = 0; i < 4; i++) st->truth[st->n_truth][i] = strtod(field(&p), NULL);
            st->n_truth++;
        } else if (!strcmp(tag, "sol")) {
            if (!c_search) s.search = replay_search;
            fx_solver_step(&s, dd.tow_ms, has_dd ? &dd : NULL, &sol);
            st->epochs++;
            char copy[8192];
            snprintf(copy, sizeof copy, "%s", p);
            char *q = copy;
            int py_state = (field(&q), state_of(field(&q)));
            double h = 0;
            int py_fix = num(field(&q), &h);
            st->same_state += py_state == sol.state;
            st->py_fix += py_fix;
            st->c_fix += sol.has_fix;
            if (py_fix) {
                st->ph[st->n_ph][0] = dd.tow_ms;
                st->ph[st->n_ph++][1] = h;
            }
            if (sol.has_fix) {
                st->ch[st->n_ch][0] = dd.tow_ms;
                st->ch[st->n_ch++][1] = sol.heading_deg;
            }
            if (py_fix && sol.has_fix) {
                st->both_fix++;
                double dh = angdiff(sol.heading_deg, h);
                st->max_hdg = fmax(st->max_hdg, dh);
                st->hdg_over += dh > 0.1;
                if (c_search && dh > 0.1 && st->hdg_over <= 12)
                    printf("  epoch %d: both fixed, C %.3f vs Python %.3f deg (C flags '%s')\n", dd.tow_ms,
                           sol.heading_deg, h, sol.flags);
            }
            if (c_search) {
                if (py_state != sol.state && shown++ < 12) {
                    double pr = 0;
                    char *qq = copy;
                    for (int i = 0; i < 12; i++) field(&qq);      /* to the Python ratio */
                    int has_pr = num(field(&qq), &pr);
                    printf("  epoch %d: C %s ratio %.3f flags '%s'; Python %s ratio %s%.3f flags '%s'\n", dd.tow_ms,
                           state_name(sol.state), sol.ratio, sol.flags, state_name(py_state), has_pr ? "" : "none ",
                           pr, qq ? qq : "");
                }
                continue;
            }
            if (used_ranks != n_ranks) rank_errors++;
            const char *why = differs(&sol, p);
            if (why) {
                st->mismatches++;
                if (shown++ < 10)
                    printf("  %s epoch %d: %s (C %s, flags '%s')\n", path, dd.tow_ms, why, state_name(sol.state),
                           sol.flags);
            }
        }
    }
    fclose(f);
}

/* fixes inside a truth segment: how many, and how many within its tolerance */
static void score(const stats_t *st, double (*fix)[2], int n, int *in, int *good) {
    *in = *good = 0;
    for (int i = 0; i < n; i++)
        for (int k = 0; k < st->n_truth; k++)
            if (fix[i][0] >= st->truth[k][0] && fix[i][0] < st->truth[k][1]) {
                (*in)++;
                *good += angdiff(fix[i][1], st->truth[k][2]) <= st->truth[k][3];
            }
}

int main(int argc, char **argv) {
    stats_t st = {0};
    st.ch = malloc(200000 * sizeof *st.ch);
    st.ph = malloc(200000 * sizeof *st.ph);
    if (argc > 2 && !strcmp(argv[1], "--c-search")) {
        run_solver_file(argv[2], 1, &st);
        printf("%s (C search): %d epochs, states agree %.2f%%, fixes C %d / Python %d, both %d, "
               "max heading diff %.4f deg, %d over 0.1 deg\n", argv[2], st.epochs,
               100.0 * st.same_state / (st.epochs ? st.epochs : 1), st.c_fix, st.py_fix, st.both_fix, st.max_hdg,
               st.hdg_over);
        /* The two solvers part ways at near-ties (a ratio within a fraction of a percent of ratio_min, a
         * stack-spread tie) and then track with their own integer histories, so each is scored against the
         * dataset's truth (meta.json) instead: the C must not be worse than the Python. */
        int ci, cg, pi, pg;
        score(&st, st.ch, st.n_ch, &ci, &cg);
        score(&st, st.ph, st.n_ph, &pi, &pg);
        double gc = ci ? (double)cg / ci : 1.0, gp = pi ? (double)pg / pi : 1.0;
        printf("  against the truth: C %d of %d fixes within tolerance (%.1f%%), Python %d of %d (%.1f%%)\n", cg, ci,
               100 * gc, pg, pi, 100 * gp);
        CHECK(st.n_truth > 0);
        CHECK(gc >= gp - 0.02);
    } else {
        if (argc > 1) {
            run_solver_file(argv[1], 0, &st);
        } else {
            test_lsq();
            run_solver_file(VECTORS "/solver_cases.csv", 0, &st);
        }
        printf("%s: %d epochs, %d mismatches, %d rank-replay errors; fixes %d\n", argc > 1 ? argv[1] : "solver_cases",
               st.epochs, st.mismatches, rank_errors, st.c_fix);
        CHECK(st.epochs > 0);
        CHECK(st.mismatches == 0);
        CHECK(rank_errors == 0);
    }
    printf("%d checks, %d failures\n", checks, fails);
    free(st.ch);
    free(st.ph);
    return fails ? 1 : 0;
}
