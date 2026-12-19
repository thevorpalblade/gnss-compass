/* The whole heading chain in C, end to end (tools/make_chain_vectors.py), through fx_node as the relay runs it: the
 * receivers' raw bytes in (decoding, geometry, double differences, the C's own search and the aided solver), the
 * recorded IMU 0.3 s ahead of each epoch, the aid given to the solver once the filter runs. Nothing computed by the
 * Python is used; the fixes and the published heading are scored against the recording's truth
 * as the Python's were (its "py" line), and the C must not do worse.
 * Usage: test_chain <vectors under build/> [--dump FILE]
 *   --dump: every published heading, "fused|solver,<GPS us>,<deg>,<sigma deg>" (tools/compare_pico.py) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_node.h"

#define WEEK_US (604800LL * 1000000LL)
#define LATE_US 300000LL       /* the IMU runs this far ahead of each epoch */
#define FALSE_DEG 5.0          /* a fix this far from the truth is false */

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static fxn_t node;
static FILE *dump;
static fx_imu_t *imu;
static long n_imu, k_imu;
static int64_t week0_us;
static double truth[8][4];     /* from tow ms, to tow ms, baseline azimuth, tolerance */
static int n_truth;

static struct {
    int epochs, true_, unconfirmed, false_, false_fed, published, pub_solver, pub_fused, n_err, cap_err;
    double *err;
} sc;

static double angdiff(double a, double b) {
    double d = fmod(a - b + 540.0, 360.0);
    if (d < 0) d += 360.0;
    return fabs(d - 180.0);
}

static double azimuth_deg(const double b[3]) {
    double a = atan2(b[0], b[1]) * (180.0 / M_PI);
    return a < 0 ? a + 360.0 : a;
}

static void *read_file(const char *path, long *n) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    fseek(f, 0, SEEK_END);
    *n = ftell(f);
    fseek(f, 0, SEEK_SET);
    void *b = malloc((size_t)*n);
    if (fread(b, 1, (size_t)*n, f) != (size_t)*n) exit(2);
    fclose(f);
    return b;
}

static void load_imu(const char *path) {        /* int64 t_us, 3 double gyro, 3 double acc, little-endian */
    long n;
    unsigned char *b = read_file(path, &n);
    n_imu = n / 56;
    imu = malloc((size_t)n_imu * sizeof *imu);
    for (long i = 0; i < n_imu; i++) {
        memcpy(&imu[i].t_us, b + 56 * i, 8);
        memcpy(imu[i].gyro, b + 56 * i + 8, 24);
        memcpy(imu[i].acc, b + 56 * i + 32, 24);
    }
    free(b);
    week0_us = imu[0].t_us / WEEK_US * WEEK_US;
}

static void score(const fx_solution_t *sol, int fed, int published, double pub_az) {
    int k = 0;
    while (k < n_truth && !(sol->tow_ms >= truth[k][0] && sol->tow_ms < truth[k][1])) k++;
    if (k == n_truth) return;
    double az = truth[k][2], tol = truth[k][3];
    if (sol->state == FX_TRACK && sol->has_fix) {
        double dev = angdiff(azimuth_deg(sol->baseline), az);
        if (dev <= tol) {
            if (fx_has_flag(sol->flags, "unconfirmed"))
                sc.unconfirmed++;
            else
                sc.true_++;
        }
        if (dev > FALSE_DEG) {
            sc.false_++;
            sc.false_fed += fed;
        }
    }
    if (published) {
        sc.published++;
        if (sc.n_err == sc.cap_err) sc.err = realloc(sc.err, (size_t)(sc.cap_err = sc.cap_err ? 2 * sc.cap_err : 4096) * sizeof *sc.err);
        sc.err[sc.n_err++] = angdiff(pub_az, az);
    }
}

static void on_out(void *ctx, const fxn_out_t *o) {
    (void)ctx;
    if (o->kind == FXN_HEADING) {
        sc.pub_fused += o->fused;
        sc.pub_solver += !o->fused;
        if (dump)       /* a fused heading is published at its 10 Hz tick of IMU time, the solver's at its epoch */
            fprintf(dump, "%s,%lld,%.4f,%.4f\n", o->fused ? "fused" : "solver",
                    (long long)(o->fused ? node.last_tick * FXN_PUB_US : week0_us + (int64_t)o->tow_ms * 1000),
                    (double)o->heading_deg, (double)o->sigma_deg);
        return;
    }
    double h, sg;
    int pub = fxu_heading(&node.fu, &h, &sg);
    score(&node.comp.sol, o->accepted, pub, pub ? fxf_baseline_azimuth_deg(&node.fu.filter) : 0.0);
    sc.epochs++;
}

/* the IMU runs LATE_US ahead of each epoch: make_chain_vectors.py gives, for each piece of bytes that completes an
 * epoch, the time the Python had fed the IMU to before stepping it */
static void imu_until(int64_t t_us) {
    while (k_imu < n_imu && imu[k_imu].t_us <= t_us) fxn_imu(&node, &imu[k_imu++]);
}

static int cmp(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static double percentile(const double *s, int n, double p) {    /* numpy's default (linear) on sorted s */
    if (n == 0) return 0.0;
    double x = p / 100.0 * (n - 1);
    int i = (int)x;
    return i + 1 < n ? s[i] + (x - i) * (s[i + 1] - s[i]) : s[n - 1];
}

static double metric(const char *line, const char *name) {
    char key[64];
    snprintf(key, sizeof key, "%s=", name);
    const char *p = strstr(line, key);
    return p ? strtod(p + strlen(key), NULL) : NAN;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: test_chain <vectors from tools/make_chain_vectors.py> [--dump FILE]\n");
        return 2;
    }
    if (argc > 3 && !strcmp(argv[2], "--dump") && !(dump = fopen(argv[3], "w"))) {
        printf("cannot write %s\n", argv[3]);
        return 2;
    }
    FILE *v = fopen(argv[1], "r");
    if (!v) {
        printf("cannot open %s\n", argv[1]);
        return 2;
    }
    static char line[4096], py[4096];
    unsigned char *data[2] = {NULL, NULL};
    long size[2] = {0, 0};
    fx_cfg_t cfg;
    fx_cfg_default(&cfg);
    int starboard = 0;
    double offset = 0.0;
    /* the setup and the truth first: the feed lines need them */
    while (fgets(line, sizeof line, v)) {
        line[strcspn(line, "\n")] = 0;
        if (!strncmp(line, "mount,", 6)) {
            starboard = !strncmp(line + 6, "starboard", 9);
            offset = strtod(strchr(line + 6, ',') + 1, NULL);
            cfg.rover_side = starboard ? FX_MOUNT_STARBOARD : FX_MOUNT_PORT;
            cfg.heading_offset_deg = offset;
        } else if (!strncmp(line, "cfg,baseline_m,", 15)) {
            cfg.baseline_m = strtod(line + 15, NULL);
        } else if (!strncmp(line, "truth,", 6) && n_truth < 8) {
            char *p = line + 6;
            for (int i = 0; i < 4; i++) truth[n_truth][i] = strtod(p, &p), p += *p == ',';
            n_truth++;
        } else if (!strncmp(line, "py,", 3)) {
            snprintf(py, sizeof py, "%s", line + 3);
        } else if (!strncmp(line, "source,", 7)) {
            char path[4200];
            snprintf(path, sizeof path, "%s/base.rtcm3", line + 7);
            data[0] = read_file(path, &size[0]);
            snprintf(path, sizeof path, "%s/rover.rtcm3", line + 7);
            data[1] = read_file(path, &size[1]);
        } else if (!strncmp(line, "imu,", 4)) {
            char path[4200];
            const char *slash = strrchr(argv[1], '/');
            snprintf(path, sizeof path, "%.*s%s", slash ? (int)(slash - argv[1] + 1) : 0, argv[1], line + 4);
            load_imu(path);
        }
    }
    if (!data[0] || !imu || !py[0]) {
        printf("%s: no source, IMU or Python score\n", argv[1]);
        return 2;
    }
    fxn_mount_t m = {starboard, cfg.baseline_m, offset};
    fxn_init(&node, &m, on_out, NULL);
    rewind(v);
    int n_speed = 0;
    double max_speed = 0.0;
    while (fgets(line, sizeof line, v)) {
        if (!strncmp(line, "speed,", 6)) {      /* the base's RMC speed, where the service sets it */
            double mps = strtod(line + 6, NULL);
            fxn_speed(&node, mps);
            n_speed++;
            if (mps > max_speed) max_speed = mps;
            continue;
        }
        if (strncmp(line, "feed,", 5)) continue;
        char *q = line + 5;
        int role = (int)strtol(q, &q, 10);
        long s = strtol(q + 1, &q, 10), e = strtol(q + 1, &q, 10);
        long long to = strtoll(q + 1, &q, 10);
        CHECK(e <= size[role]);
        if (to) imu_until(to);
        fxn_bytes(&node, role, data[role] + s, (int)(e - s));
    }
    fclose(v);
    if (dump) fclose(dump);
    qsort(sc.err, (size_t)sc.n_err, sizeof *sc.err, cmp);
    double p50 = percentile(sc.err, sc.n_err, 50), p95 = percentile(sc.err, sc.n_err, 95),
           mx = sc.n_err ? sc.err[sc.n_err - 1] : 0.0;
    const fxu_counts_t *c = &node.fu.counts;
    printf("%s: %d epochs, %d speeds (max %.2f m/s)\n", argv[1], sc.epochs, n_speed, max_speed);
    printf("  C:      true=%d,unconfirmed=%d,false=%d,false_fed=%d,gated=%d,accepted=%d,resets=%d,published=%d,"
           "pub_solver=%d,pub_fused=%d,err_p50=%.4f,err_p95=%.4f,err_max=%.4f\n", sc.true_, sc.unconfirmed, sc.false_,
           sc.false_fed, c->gated, c->accepted, c->resets, sc.published, sc.pub_solver, sc.pub_fused, p50, p95, mx);
    printf("  Python: %s\n", py);
    /* not worse than the Python: no more false fixes reaching the filter, at least as many true fixes and published
     * headings (2% leeway: the two part at near-ties and then track on their own), the error no larger */
    CHECK(sc.false_fed <= metric(py, "false_fed"));
    CHECK(sc.true_ >= 0.98 * metric(py, "true"));
    CHECK(sc.published >= 0.98 * metric(py, "published"));
    CHECK(sc.pub_fused >= 0.98 * metric(py, "pub_fused"));
    CHECK(fabs(sc.pub_solver - metric(py, "pub_solver")) <= 0.05 * metric(py, "pub_solver") + 20);
    CHECK(p95 <= metric(py, "err_p95") + 0.25);
    CHECK(mx <= metric(py, "err_max") + 1.0);
    printf("%d checks, %d failures\n", checks, fails);
    free(sc.err);
    free(imu);
    free(data[0]);
    free(data[1]);
    return fails ? 1 : 0;
}
