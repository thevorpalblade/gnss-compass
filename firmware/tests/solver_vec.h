/* Shared by the host tests that read tools/make_solver_vectors.py files: parsing, the Python's search ranking
 * replayed into the C solver, and the comparison of one Solution. Static: one test program includes it. */
#ifndef SOLVER_VEC_H
#define SOLVER_VEC_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_solver.h"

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

/* a row line's fields (after "row") into dd->...[k] */
static void parse_row(char *p, fxd_t *dd, int k) {
    char *sat = field(&p), *ref = field(&p);
    dd->sat[k] = (fx_sat_t){sat[0], (uint8_t)atoi(sat + 1)};
    dd->ref[k] = (fx_sat_t){ref[0], (uint8_t)atoi(ref + 1)};
    dd->freq[k] = strtod(field(&p), NULL);
    dd->lam[k] = strtod(field(&p), NULL);
    for (int i = 0; i < 3; i++) dd->u[k][i] = strtod(field(&p), NULL);
    dd->phi[k] = strtod(field(&p), NULL);
    dd->el[k] = strtod(field(&p), NULL);
    dd->slip[k] = (uint8_t)atoi(field(&p));
}

/* a rank line's fields (after "rank") */
static void parse_rank(char *p) {
    rank_t *r = &ranks[n_ranks++];
    r->n = atoi(field(&p));
    r->status = atoi(field(&p));
    r->ia = atoi(field(&p));
    r->it = atoi(field(&p));
    r->ratio = strtod(field(&p), NULL);
}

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

#endif
