/* Host tests for fx_search against the Python ranking (tools/make_search_vectors.py).
 * No argument: tests/vectors/search_cases.csv (synthetic), exact. With a path: dataset vectors under build/,
 * where near-ties may resolve differently: only decisions that matter are compared. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_search.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif
#define RATIO_MIN 1.5      /* Config.ratio_min */
#define BAND 0.03          /* Python ratios this close to RATIO_MIN may decide either way */

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static fxs_cfg_t cfg;
static fxs_rot_t rots[FXS_MAXSTACK];
static int has_rot[FXS_MAXSTACK];
static fxs_epoch_t *eps;
static int n_eps, cap_eps;

static int near_cells(int a, int b) {      /* within one grid step in azimuth (wrapping) and tilt */
    int da = abs(a / FXS_NTILT - b / FXS_NTILT), dt = abs(a % FXS_NTILT - b % FXS_NTILT);
    if (da > FXS_NAZ / 2) da = FXS_NAZ - da;
    return da <= 1 && dt <= 1;
}

/* Within 3%, or both far above every threshold the solver uses (ratio_min 1.5, xcheck_ratio 2): with the truth
 * on a grid cell and no noise, the Python's ratio divides by a residual near 0, the C one by its 1/256-cycle floor. */
static int same_ratio(double c, double py) {
    if (isinf(py) || isinf(c)) return isinf(py) && isinf(c);
    return fabs(c / py - 1.0) < 0.03 || (c >= 10.0 && py >= 10.0);
}

static void run_file(const char *path, int strict) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    char line[4096];
    fxs_epoch_t *e = NULL;
    int n_case = 0, st_mis = 0, far_mis = 0, near_mis = 0, dec_mis = 0, tie_mis = 0;
    while (fgets(line, sizeof line, f)) {
        if (line[0] == '#') continue;
        char *tok = strtok(line, ",\n");
        if (!tok) continue;
        if (!strcmp(tok, "epoch")) {
            int id = atoi(strtok(NULL, ",\n"));
            if (id != n_eps) {
                printf("epoch ids out of order in %s\n", path);
                exit(2);
            }
            if (n_eps == cap_eps) eps = realloc(eps, (cap_eps = cap_eps ? 2 * cap_eps : 256) * sizeof *eps);
            e = &eps[n_eps++];
            e->n = 0;
            if (atoi(strtok(NULL, ",\n")) > FXS_MAXDD) {
                printf("too many rows in %s\n", path);
                exit(2);
            }
        } else if (!strcmp(tok, "row")) {
            for (int j = 0; j < 3; j++) e->g[e->n][j] = strtof(strtok(NULL, ",\n"), NULL);
            e->phi[e->n++] = strtod(strtok(NULL, ",\n"), NULL);
        } else if (!strcmp(tok, "rot")) {         /* the next case's stacked epoch k is gyro-rotated */
            int k = atoi(strtok(NULL, ",\n"));
            double M[3][3], u1[3];
            for (int i = 0; i < 9; i++) M[i / 3][i % 3] = strtod(strtok(NULL, ",\n"), NULL);
            for (int i = 0; i < 3; i++) u1[i] = strtod(strtok(NULL, ",\n"), NULL);
            fxs_make_rot(M, u1, &rots[k]);
            has_rot[k] = 1;
        } else if (!strcmp(tok, "case")) {
            int st = atoi(strtok(NULL, ",\n")), ia = atoi(strtok(NULL, ",\n")), it = atoi(strtok(NULL, ",\n"));
            double ratio = strtod(strtok(NULL, ",\n"), NULL);
            int frag = atoi(strtok(NULL, ",\n"));
            int has_w = atoi(strtok(NULL, ",\n"));
            fxs_window_t w;
            w.az = strtod(strtok(NULL, ",\n"), NULL);
            w.tilt = strtod(strtok(NULL, ",\n"), NULL);
            w.ha = strtod(strtok(NULL, ",\n"), NULL);
            w.ht = strtod(strtok(NULL, ",\n"), NULL);
            int n = atoi(strtok(NULL, ",\n"));
            const fxs_epoch_t *stack[FXS_MAXSTACK];
            for (int k = 0; k < n; k++) stack[k] = &eps[atoi(strtok(NULL, ",\n"))];
            fxs_result_t r;
            const fxs_rot_t *rp[FXS_MAXSTACK];
            for (int k = 0; k < n; k++) rp[k] = has_rot[k] ? &rots[k] : NULL;
            fxs_search_rot(&cfg, stack, rp, n, has_w ? &w : NULL, &r);
            memset(has_rot, 0, sizeof has_rot);
            n_case++;
            int best = st == FXS_OK ? ia * FXS_NTILT + it : -1;
            if (strict) {
                CHECK((int)r.status == st);
                if (st == FXS_OK && (int)r.status == st) {
                    CHECK(r.best == best);
                    CHECK(same_ratio(r.ratio, ratio));
                    if (r.best != best || !same_ratio(r.ratio, ratio))
                        printf("  case %d: C cell %d ratio %.4f, Python cell %d ratio %.4f\n", n_case, r.best,
                               r.ratio, best, ratio);
                }
                continue;
            }
            if ((int)r.status != st) {
                st_mis++;
                continue;
            }
            if (st != FXS_OK) continue;
            int py_ok = ratio >= RATIO_MIN, c_ok = r.ratio >= RATIO_MIN;
            if (py_ok != c_ok && fabs(ratio / RATIO_MIN - 1.0) > BAND) {
                if (frag) {
                    tie_mis++;
                    continue;
                }
                dec_mis++;
                printf("  case %d (%d epochs): C cell %d ratio %.4f, Python cell %d ratio %.4f\n", n_case, n,
                       r.best, r.ratio, best, ratio);
            }
            if (r.best != best) {
                if (frag) tie_mis++;
                else if (!near_cells(r.best, best) && py_ok) far_mis++;
                else near_mis++;
            }
        }
    }
    fclose(f);
    if (!strict) {
        printf("%s: %d cases, %d status, %d decision, %d far-best mismatches (not errors: %d near-best, "
               "%d decisions on a stack-spread near-tie)\n", path, n_case, st_mis, dec_mis, far_mis, near_mis, tie_mis);
        CHECK(n_case > 0);
        CHECK(st_mis == 0);
        CHECK(dec_mis == 0);
        CHECK(far_mis == 0);
    } else {
        CHECK(n_case == 31);
    }
}

static void test_cell_unit(void) {
    double u[3];
    fxs_cell_unit(0, u);                                     /* azimuth 0, tilt -45 */
    CHECK(fabs(u[0]) < 1e-12 && fabs(u[1] - sqrt(0.5)) < 1e-12 && fabs(u[2] + sqrt(0.5)) < 1e-12);
    fxs_cell_unit(36 * FXS_NTILT + 18, u);                   /* azimuth 90, tilt 0: east */
    CHECK(fabs(u[0] - 1) < 1e-12 && fabs(u[1]) < 1e-12 && fabs(u[2]) < 1e-12);
}

int main(int argc, char **argv) {
    fxs_init(&cfg, 0.893, 6, 10.0);
    test_cell_unit();
    run_file(argc > 1 ? argv[1] : VECTORS "/search_cases.csv", argc <= 1);
    printf("%d checks, %d failures\n", checks, fails);
    free(eps);
    return fails ? 1 : 0;
}
