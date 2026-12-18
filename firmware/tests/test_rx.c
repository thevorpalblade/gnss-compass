/* Host test for the C pipeline from raw bytes (fx_rtcm, fx_orbit, fx_rx, fx_epoch, fx_compass) against the
 * Python's live path: tools/make_solver_vectors.py --stream writes, for a recording, the order its two byte
 * streams are fed in ("feed" lines) and what compass.solver.Solver made of every paired epoch: the double
 * differences ("row" lines), the search rankings and the Solution. This program reads the same raw files, feeds
 * them in the same order, replays the rankings into the C solver (as test_solver does: the search is checked by
 * test_search) and compares each epoch's double differences and Solution.
 *
 *   test_rx [PATH]          the Python's rankings replayed: everything must match (no PATH:
 *                           tests/vectors/stream_synth.csv, made-up streams from tools/make_rtcm_synth.py)
 *   test_rx --c-search PATH the C's own search: agreement and the share of fixes within the truth reported */
#include "fx_compass.h"
#include "solver_vec.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif

static fx_compass_t comp;
static FILE *vec;
static char line[8192];
static uint8_t *data[2];
static long size[2];
static int c_search, shown;

static struct {
    int epochs, nopos, rows, dd_bad, sol_bad, py_fix, c_fix, both_fix, same_state, extra, in_truth[2], good[2],
        n_truth;
    double max_du, max_del, max_dphi, max_dh, truth[8][4];
} st;

static uint8_t *read_file(const char *path, long *n) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    fseek(f, 0, SEEK_END);
    *n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc((size_t)*n);
    if (fread(b, 1, (size_t)*n, f) != (size_t)*n) exit(2);
    fclose(f);
    return b;
}

/* the expected epoch: its double differences and Solution line */
static fxd_t want;
static int want_n;
static char want_sol[8192];

static int next_line(void) {
    while (fgets(line, sizeof line, vec)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] != '#') return 1;
    }
    return 0;
}

/* reads epoch .. sol; 0 if the file has something else next (the Python made no epoch here) */
static int read_epoch(void) {
    long at = ftell(vec);
    if (!next_line() || strncmp(line, "epoch,", 6)) {
        fseek(vec, at, SEEK_SET);
        return 0;
    }
    char *p = line;
    field(&p);
    want.tow_ms = atoi(field(&p));
    want_n = atoi(field(&p));
    want.n = 0;
    n_ranks = used_ranks = 0;
    while (next_line()) {
        char *q = line, *tag = field(&q);
        if (!strcmp(tag, "row")) parse_row(q, &want, want.n++);
        else if (!strcmp(tag, "rank")) parse_rank(q);
        else if (!strcmp(tag, "sol")) {
            snprintf(want_sol, sizeof want_sol, "%s", q);
            return 1;
        }
    }
    return 0;
}

static int same_sat(fx_sat_t a, fx_sat_t b) { return a.sys == b.sys && a.prn == b.prn; }

static const char *dd_differs(const fxd_t *dd) {
    static char why[256];
    if (want_n < 0) return dd ? "C has a position, Python not" : NULL;
    if (!dd) return "Python has a position, C not";
    if (dd->n != want.n) {
        snprintf(why, sizeof why, "%d rows vs %d", dd->n, want.n);
        return why;
    }
    for (int k = 0; k < dd->n; k++) {
        if (!same_sat(dd->sat[k], want.sat[k]) || !same_sat(dd->ref[k], want.ref[k])) {
            snprintf(why, sizeof why, "row %d: %c%02d-%c%02d vs %c%02d-%c%02d", k, dd->sat[k].sys, dd->sat[k].prn,
                     dd->ref[k].sys, dd->ref[k].prn, want.sat[k].sys, want.sat[k].prn, want.ref[k].sys,
                     want.ref[k].prn);
            return why;
        }
        if (dd->freq[k] != want.freq[k] || dd->lam[k] != want.lam[k]) return "freq/lam";
        if (dd->slip[k] != want.slip[k]) return "slip";
        for (int i = 0; i < 3; i++) st.max_du = fmax(st.max_du, fabs(dd->u[k][i] - want.u[k][i]));
        st.max_del = fmax(st.max_del, fabs(dd->el[k] - want.el[k]));
        st.max_dphi = fmax(st.max_dphi, fabs(dd->phi[k] - want.phi[k]));
        if (st.max_du > 1e-12 || st.max_del > 1e-9 || st.max_dphi > 1e-9) {
            snprintf(why, sizeof why, "row %d: |du| %.3g, |del| %.3g, |dphi| %.3g", k, st.max_du, st.max_del,
                     st.max_dphi);
            return why;
        }
    }
    return NULL;
}

static void in_truth(int who, int32_t tow, double h) {
    for (int k = 0; k < st.n_truth; k++)
        if (tow >= st.truth[k][0] && tow < st.truth[k][1]) {
            st.in_truth[who]++;
            st.good[who] += angdiff(h, st.truth[k][2]) <= st.truth[k][3];
        }
}

static void on_solution(void *ctx, const fx_compass_t *c, const fxd_t *dd, const fx_solution_t *sol) {
    (void)ctx;
    (void)c;
    (void)dd;
    (void)sol;
}

static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    (void)ctx;
    if (!read_epoch()) {
        st.extra++;
        if (shown++ < 10) printf("  C paired epoch %d, the Python did not\n", base->tow_ms);
        return;
    }
    if (!c_search) comp.solver.search = replay_search;
    fx_compass_step(&comp, base, rover);
    const fxd_t *dd = want_n < 0 && !comp.has_llh ? NULL : comp.has_llh ? &comp.dd : NULL;
    const fx_solution_t *sol = &comp.sol;
    st.epochs++;
    st.nopos += want_n < 0;
    st.rows += want.n;
    const char *why = base->tow_ms != want.tow_ms ? "tow" : dd_differs(dd);
    if (why) {
        st.dd_bad++;
        if (shown++ < 10) {
            printf("  epoch %d: double differences: %s\n    C:     ", base->tow_ms, why);
            for (int k = 0; dd && k < dd->n; k++)
                printf(" %c%02d-%c%02d", dd->sat[k].sys, dd->sat[k].prn, dd->ref[k].sys, dd->ref[k].prn);
            printf("\n    Python:");
            for (int k = 0; k < want.n; k++)
                printf(" %c%02d-%c%02d", want.sat[k].sys, want.sat[k].prn, want.ref[k].sys, want.ref[k].prn);
            printf("\n");
        }
    }
    char copy[8192];
    snprintf(copy, sizeof copy, "%s", want_sol);
    char *q = copy;
    field(&q);
    int py_state = state_of(field(&q));
    double h = 0;
    int py_fix = num(field(&q), &h);
    st.py_fix += py_fix;
    st.c_fix += sol->has_fix;
    st.same_state += py_state == sol->state;
    if (py_fix) in_truth(1, base->tow_ms, h);
    if (sol->has_fix) in_truth(0, base->tow_ms, sol->heading_deg);
    if (py_fix && sol->has_fix) {
        st.both_fix++;
        st.max_dh = fmax(st.max_dh, angdiff(sol->heading_deg, h));
    }
    if (c_search) return;
    if (used_ranks != n_ranks) rank_errors++;
    snprintf(copy, sizeof copy, "%s", want_sol);
    why = differs(sol, copy);
    if (why) {
        st.sol_bad++;
        if (shown++ < 10)
            printf("  epoch %d: Solution: %s (C %s, flags '%s')\n", base->tow_ms, why, state_name(sol->state),
                   sol->flags);
    }
}

static void got_epoch(void *ctx, const fx_epoch_t *ep) {
    fx_pair_add(&comp.pair, (int)(intptr_t)ctx, ep, paired, NULL);
}

/* fx_parse_num against strtod (and so Python's float()), bit for bit, on NMEA-shaped numbers */
static void test_parse_num(void) {
    static const char *fixed[] = {"0", "-0", "+7", "0.0", "-0.000", "4807.038", "01131.000", "545.4", "-12.5",
                                  "123456789012.345", "0.0000000000000000000001", "99999.99999", "1.", ".5"};
    char s[40];
    int bad = 0, n = 0;
    for (unsigned i = 0; i < sizeof fixed / sizeof *fixed; i++) {
        double v;
        n++;
        if (!fx_parse_num(fixed[i], (int)strlen(fixed[i]), 1, &v) || memcmp(&v, &(double){strtod(fixed[i], NULL)}, 8))
            bad++, printf("  parse_num(%s) = %.17g, strtod %.17g\n", fixed[i], v, strtod(fixed[i], NULL));
    }
    uint64_t x = 88172645463325252ull;                      /* xorshift: digits and dot positions at random */
    for (int i = 0; i < 200000; i++) {
        x ^= x << 13, x ^= x >> 7, x ^= x << 17;
        int nd = 1 + (int)(x % 15), dot = (int)((x >> 8) % (nd + 1)), l = 0;
        if ((x >> 20) & 1) s[l++] = '-';
        uint64_t y = x >> 24;
        for (int k = 0; k < nd; k++) {
            if (k == dot && k) s[l++] = '.';
            s[l++] = (char)('0' + y % 10), y /= 10;
            if (!y) y = x * 2654435761u;
        }
        s[l] = 0;
        double v;
        n++;
        if (!fx_parse_num(s, l, 1, &v) || memcmp(&v, &(double){strtod(s, NULL)}, 8)) {
            if (bad++ < 5) printf("  parse_num(%s) = %.17g, strtod %.17g\n", s, v, strtod(s, NULL));
        }
    }
    printf("parse_num: %d numbers, %d differ from strtod\n", n, bad);
    CHECK(bad == 0);
    double v;
    CHECK(!fx_parse_num("1.2.3", 5, 1, &v) && !fx_parse_num("1.5", 3, 0, &v) && !fx_parse_num("", 0, 1, &v) &&
          !fx_parse_num("-", 1, 1, &v) && !fx_parse_num("1-2", 3, 1, &v) && !fx_parse_num("1e5", 3, 1, &v));
}

int main(int argc, char **argv) {
    test_parse_num();
    int a = 1;
    if (argc > 1 && !strcmp(argv[1], "--c-search")) c_search = 1, a++;
    const char *vpath = a < argc ? argv[a] : VECTORS "/stream_synth.csv";   /* default: the synthetic streams */
    vec = open_or_die(vpath);
    fx_cfg_t cfg;
    fx_cfg_default(&cfg);
    fx_compass_init(&comp, &cfg, on_solution, NULL);
    /* the truth lines are at the end: read them first */
    while (next_line()) {
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "truth") && st.n_truth < 8) {
            for (int i = 0; i < 4; i++) st.truth[st.n_truth][i] = strtod(field(&p), NULL);
            st.n_truth++;
        }
    }
    rewind(vec);
    while (next_line()) {
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "source")) {
            char dir[1024], path[1200];                  /* relative to the vectors file's directory */
            const char *slash = strrchr(vpath, '/');
            if (p[0] == '/' || !slash) snprintf(dir, sizeof dir, "%s", p);
            else snprintf(dir, sizeof dir, "%.*s/%s", (int)(slash - vpath), vpath, p);
            snprintf(path, sizeof path, "%s/base.rtcm3", dir);
            data[0] = read_file(path, &size[0]);
            snprintf(path, sizeof path, "%s/rover.rtcm3", dir);
            data[1] = read_file(path, &size[1]);
        } else if (!strcmp(tag, "feed")) {
            int role = atoi(field(&p));
            long s = atol(field(&p)), e = atol(field(&p));
            CHECK(data[role] && e <= size[role]);
            fx_rx_feed(&comp.rx[role], data[role] + s, (int)(e - s), got_epoch, (void *)(intptr_t)role);
        } else if (!strcmp(tag, "epoch")) {
            st.extra--;                                   /* an epoch the C did not pair */
            if (shown++ < 10) printf("  Python epoch %s, the C did not pair it\n", p);
        }
    }
    double gc = st.in_truth[0] ? (double)st.good[0] / st.in_truth[0] : 1.0;
    double gp = st.in_truth[1] ? (double)st.good[1] / st.in_truth[1] : 1.0;
    printf("%s%s: %d epochs (%d without a position), %d double differences: %d epochs differ (max |du| %.2g, "
           "|del| %.2g deg, |dphi| %.2g cyc); %d Solutions differ, %d rank-replay errors, %d unpaired\n",
           vpath, c_search ? " (C search)" : "", st.epochs, st.nopos, st.rows, st.dd_bad, st.max_du, st.max_del,
           st.max_dphi, st.sol_bad, rank_errors, st.extra);
    printf("  states agree %.2f%%; fixes C %d / Python %d (both %d, max heading diff %.4f deg); within the truth: "
           "C %d of %d (%.1f%%), Python %d of %d (%.1f%%)\n",
           st.epochs ? 100.0 * st.same_state / st.epochs : 0.0, st.c_fix, st.py_fix, st.both_fix, st.max_dh,
           st.good[0], st.in_truth[0], 100 * gc, st.good[1], st.in_truth[1], 100 * gp);
    printf("  lock monitor: %d of %d entries, %d not remembered\n", comp.locks.n, FX_LOCK_MAX, comp.locks.full);
    CHECK(comp.locks.full == 0);
    CHECK(st.epochs > 0);
    CHECK(st.extra == 0);
    CHECK(st.dd_bad == 0);
    if (c_search) {
        CHECK(gc >= gp - 0.02);
    } else {
        CHECK(st.sol_bad == 0);
        CHECK(rank_errors == 0);
    }
    printf("%d checks, %d failures\n", checks, fails);
    return fails != 0;
}
