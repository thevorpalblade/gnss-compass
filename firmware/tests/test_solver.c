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
#include "solver_vec.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif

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

typedef struct {
    int epochs, mismatches, same_state, both_fix, c_fix, py_fix, hdg_over, aided_epochs;
    double max_hdg;
    int n_ch, n_ph, n_truth;
    double (*ch)[2], (*ph)[2];  /* (tow ms, heading) of every fix, C and Python */
    double truth[8][4];         /* from tow, to tow, azimuth, tolerance */
} stats_t;

static void run_solver_file(const char *path, int c_search, stats_t *st) {
    FILE *f = open_or_die(path);
    static char line[8192];
    static fx_solver_t s;
    static fxd_t dd;
    fx_cfg_t cfg;
    fx_solution_t sol;
    int has_dd = 0, shown = 0, aided = 0, epoch_unaided = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] == '#') continue;
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "scenario")) {
            fx_cfg_default(&cfg);
            fx_solver_init(&s, &cfg);
            aided = 0;
        } else if (!strcmp(tag, "aided")) {      /* the scenario's epochs get the replayed aid */
            aided = 1;
        } else if (!strcmp(tag, "cfg")) {
            char *name = field(&p), *val = field(&p);
            if (!strcmp(name, "hold_timeout_s")) cfg.hold_timeout_s = strtod(val, NULL);
            else if (!strcmp(name, "heading_offset_deg")) cfg.heading_offset_deg = strtod(val, NULL);
            else if (!strcmp(name, "aid_confirm_s")) cfg.aid_confirm_s = strtod(val, NULL);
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
            epoch_unaided = 0;
            aid_epoch_start();
        } else if (!strcmp(tag, "unaided")) {
            epoch_unaided = 1;
        } else if (!strcmp(tag, "pred")) {
            parse_pred(p);
        } else if (!strcmp(tag, "rot")) {
            parse_rot(p);
        } else if (!strcmp(tag, "row")) {
            parse_row(p, &dd, dd.n++);
        } else if (!strcmp(tag, "rank")) {
            parse_rank(p);
        } else if (!strcmp(tag, "truth") && st->n_truth < 8) {
            for (int i = 0; i < 4; i++) st->truth[st->n_truth][i] = strtod(field(&p), NULL);
            st->n_truth++;
        } else if (!strcmp(tag, "sol")) {
            if (!c_search) s.search = replay_search;
            fx_solver_step(&s, dd.tow_ms, has_dd ? &dd : NULL, aided && !epoch_unaided ? &replay_aid : NULL, &sol);
            aid_epoch_end();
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
            st->aided_epochs += aided && !epoch_unaided;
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
        printf("%s: %d epochs (%d aided), %d mismatches, %d rank-replay errors, %d aid-replay errors; fixes %d\n",
               argc > 1 ? argv[1] : "solver_cases", st.epochs, st.aided_epochs, st.mismatches, rank_errors,
               aid_errors, st.c_fix);
        CHECK(st.epochs > 0);
        CHECK(st.mismatches == 0);
        CHECK(rank_errors == 0);
        CHECK(aid_errors == 0);
    }
    printf("%d checks, %d failures\n", checks, fails);
    free(st.ch);
    free(st.ph);
    return fails ? 1 : 0;
}
