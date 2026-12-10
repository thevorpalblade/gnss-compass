/* Host tests for the IMU modules, checked against the Python reference (tests/vectors). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ahrs.h"
#include "magcal.h"
#include "rawimu.h"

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

static FILE *vec(const char *name) {
    char p[512];
    snprintf(p, sizeof p, "%s/%s", VECTORS, name);
    FILE *f = fopen(p, "r");
    if (!f) {
        printf("cannot open %s\n", p);
        exit(2);
    }
    return f;
}

static int read_row(FILE *f, double *v, int n) {
    char line[512];
    if (!fgets(line, sizeof line, f)) return 0;
    char *p = line;
    for (int i = 0; i < n; i++) {
        v[i] = strtod(p, &p);
        if (*p == ',') p++;
    }
    return 1;
}

static double wrapd(double a) { return remainder(a, 2 * M_PI); }

static void hex(const uint8_t *d, size_t n, char *out) {
    for (size_t i = 0; i < n; i++) sprintf(out + 2 * i, "%02x", d[i]);
}

static void test_frames(void) {
    CHECK(raw_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
    FILE *f = vec("frames.txt");
    char want[4][256], got[256];
    for (int i = 0; i < 4; i++) {
        CHECK(fgets(want[i], sizeof want[i], f) != NULL);
        want[i][strcspn(want[i], "\n")] = 0;
    }
    fclose(f);
    uint8_t b[RAW_MAX_FRAME];
    int16_t g[3] = {1, -2, 3}, a[3] = {-4, 5, -6}, m[3] = {1000, -2000, 3000};
    hex(b, raw_inertial(b, 1400000000123456LL, 1, g, a), got);
    CHECK(strcmp(got, want[0]) == 0);
    hex(b, raw_magnetic(b, 7, 0, m), got);
    CHECK(strcmp(got, want[1]) == 0);
    hex(b, raw_pressure(b, -8, 1, 4150000u, -1234), got);
    CHECK(strcmp(got, want[2]) == 0);
    hex(b, raw_time(b, 9, 2, 3612u, -15, -12400, 3), got);
    CHECK(strcmp(got, want[3]) == 0);
}

static void test_ahrs_matches_python(void) {
    double c[13];
    FILE *fc = vec("ahrs_cal.csv");
    read_row(fc, c, 13);
    fclose(fc);
    mc_cal_t cal = {.kind = MC_TRUTH, .dip = c[12]};
    for (int i = 0; i < 9; i++) cal.A[i] = c[i];
    for (int i = 0; i < 3; i++) cal.b[i] = c[9 + i];

    FILE *fi = vec("ahrs_in.csv"), *fo = vec("ahrs_out.csv");
    ahrs_t s;
    ahrs_reset(&s);
    double row[9], want[5], maxe = 0, maxr = 0, mag[3];
    bool have_mag = false;
    int k = 0, compared = 0;
    while (read_row(fi, row, 9)) {
        float g[3] = {(float)row[0], (float)row[1], (float)row[2]};
        float a[3] = {(float)row[3], (float)row[4], (float)row[5]};
        if (!isnan(row[6])) {
            memcpy(mag, row + 6, sizeof mag);
            have_mag = true;
        }
        if (!s.initialised) ahrs_init(&s, a);
        float r, p, y;
        ahrs_euler(&s, &r, &p, &y);
        float psi = have_mag ? (float)mc_heading(&cal, mag, p, r) : 0.0f;
        ahrs_update(&s, g, a, 1.0f / 104.0f, have_mag, psi);
        if (k % 10 == 9) {
            CHECK(read_row(fo, want, 5));
            ahrs_euler(&s, &r, &p, &y);
            double e = fmax(fmax(fabs(wrapd(r - want[1])), fabs(wrapd(p - want[2]))), fabs(wrapd(y - want[3])));
            if (e > maxe) maxe = e;
            if (fabs(s.rot_rate - want[4]) > maxr) maxr = fabs(s.rot_rate - want[4]);
            compared++;
        }
        k++;
    }
    fclose(fi);
    fclose(fo);
    printf("ahrs: %d rows, max angle diff %.4f deg, max rate diff %.5f deg/s\n", compared, maxe * 180 / M_PI,
           maxr * 180 / M_PI);
    CHECK(compared > 200);
    CHECK(maxe * 180 / M_PI < 0.1);
    CHECK(maxr * 180 / M_PI < 0.02);
}

static void test_magcal_matches_python(void) {
    static mc_bins_t bins;
    mc_bins_reset(&bins);
    FILE *fi = vec("magcal_in.csv");
    double r[6];
    while (read_row(fi, r, 6)) {
        mc_sample_t s = {{r[0], r[1], r[2]}, r[3], r[4], r[5]};
        mc_bins_add(&bins, &s);
    }
    fclose(fi);
    double w[14];
    FILE *fo = vec("magcal_out.csv");
    read_row(fo, w, 14);
    fclose(fo);
    CHECK(mc_bins_filled(&bins) == 12);
    mc_cal_t cal;
    CHECK(mc_fit(&bins, NULL, &cal));
    double maxd = 0;
    for (int i = 0; i < 9; i++) maxd = fmax(maxd, fabs(cal.A[i] - w[i]));
    for (int i = 0; i < 3; i++) maxd = fmax(maxd, fabs(cal.b[i] - w[9 + i]));
    double rms = mc_rms_deg(&cal, &bins);
    printf("magcal: max param diff %.2e, dip %.3f vs %.3f deg, rms %.3f vs %.3f deg\n", maxd, cal.dip * 180 / M_PI,
           w[12] * 180 / M_PI, rms, w[13]);
    CHECK(maxd < 1e-3);
    CHECK(fabs(cal.dip - w[12]) < 1e-3);
    CHECK(fabs(rms - w[13]) < 0.01);
    CHECK(cal.kind == MC_TRUTH);
}

static void test_magcal_rejects_few_bins(void) {
    static mc_bins_t bins;
    mc_bins_reset(&bins);
    for (int k = 0; k < 6 * 8; k++) {
        double psi = (k % 6) * (M_PI / 6) + 0.1;
        mc_sample_t s = {{0.5 * cos(psi), -0.5 * sin(psi), 0.4}, psi, 0, 0};
        mc_bins_add(&bins, &s);
    }
    mc_cal_t cal;
    CHECK(mc_bins_filled(&bins) == 6);
    CHECK(!mc_fit(&bins, NULL, &cal));
}

static void test_swing(void) {
    mc_swing_t sw;
    mc_swing_reset(&sw);
    double bx = 0.1, by = -0.07, sx = 0.55 * cos(72 * M_PI / 180), sy = 0.45 * cos(72 * M_PI / 180);
    for (int k = 0; k < 400; k++) {
        double psi = k * (2.2 * M_PI / 400);
        double m[3] = {bx + sx * cos(psi), by - sy * sin(psi), 0.3};
        mc_swing_add(&sw, m, 2.2 * M_PI / 400);
    }
    CHECK(mc_swing_done(&sw));
    mc_cal_t cal;
    CHECK(mc_swing_fit(&sw, &cal));
    CHECK(fabs(cal.b[0] - bx) < 1e-6 && fabs(cal.b[1] - by) < 1e-6);
    CHECK(cal.kind == MC_SWING);
    double m[3] = {bx + sx * cos(1.0), by - sy * sin(1.0), 0.3};
    CHECK(fabs(wrapd(mc_heading(&cal, m, 0, 0) - 1.0)) < 1e-6);
}

static void test_monitor(void) {
    mc_monitor_t mo = {0};
    for (int i = 0; i < 700; i++) mc_monitor_add(&mo, 1.0);
    CHECK(!mc_monitor_bad(&mo));
    for (int i = 0; i < 2000; i++) mc_monitor_add(&mo, 4.0);
    CHECK(mc_monitor_bad(&mo));
}

int main(void) {
    test_frames();
    test_ahrs_matches_python();
    test_magcal_matches_python();
    test_magcal_rejects_few_bins();
    test_swing();
    test_monitor();
    printf("%d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
