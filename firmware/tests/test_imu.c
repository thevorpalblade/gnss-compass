/* Host tests for the IMU modules, checked against the Python reference (tests/vectors). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ahrs.h"
#include "magcal.h"
#include "rawimu.h"
#include "clockfit.h"
#include "commands.h"
#include "settings.h"
#include "skdelta.h"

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

static void test_clockfit(void) {
    cf_t cf;
    cf_reset(&cf, 1.0);
    /* Pico clock 20 ppm fast, offset 5 s, jitter +-3 us */
    int64_t off = 5000000;
    for (int i = 0; i < 20; i++) {
        int64_t gps = (int64_t)i * 1000000;
        int64_t pico = off + gps + gps / 50000 + ((i % 3) - 1) * 3;
        CHECK(cf_add(&cf, pico, gps, 200));
    }
    int64_t pico = off + 25000000 + 25000000 / 50000;
    CHECK(cf.valid);
    CHECK(llabs(cf_map(&cf, pico) - 25000000) < 10);
    CHECK(!cf_add(&cf, pico, 25000000 + 5000, 200));   /* outlier rejected */
}

static void test_timebase(void) {
    tb_t tb;
    tb_reset(&tb);
    uint8_t flags;
    CHECK(tb_state(&tb, 0) == TB_NONE);
    CHECK(tb_time(&tb, 1234, &flags) == 1234 && (flags & RAW_FLAG_PICO_TIME));
    for (int s = 0; s < 5; s++) {
        uint64_t edge = 1000000ull + (uint64_t)s * 1000020ull;
        tb_edge(&tb, edge);
        tb_label(&tb, 1450528537LL + s, edge + 300000);
    }
    uint64_t now = 1000000ull + 4 * 1000020ull + 500000;
    CHECK(tb_state(&tb, now) == TB_GPS);
    int64_t t = tb_time(&tb, now, &flags);
    CHECK(!(flags & RAW_FLAG_PICO_TIME));
    CHECK(llabs(t - ((1450528537LL + 4) * 1000000 + 499990)) < 20);
    /* label without a recent edge is ignored */
    tb_label(&tb, 1450528537LL + 9, now + 3000000);
    CHECK(tb.pps_count == 5);
    CHECK(tb_state(&tb, now + 3500000) == TB_PICO);
    /* truth time of week -> full GPS ms, nearest week */
    int64_t week_ms = 604800000LL;
    int64_t full = tb_full_gps_ms(&tb, now, (uint32_t)(((1450528537LL + 4) * 1000) % week_ms));
    CHECK(full == (1450528537LL + 4) * 1000);
}

static void test_commands(void) {
    cmd_t c = cmd_parse("truth 123456789 182.5 0.4 6.2");
    CHECK(c.kind == CMD_TRUTH && c.tow_ms == 123456789u);
    CHECK(fabsf(c.heading_deg - 182.5f) < 1e-4f && fabsf(c.sigma_deg - 0.4f) < 1e-4f && fabsf(c.variation_deg - 6.2f) < 1e-4f);
    CHECK(cmd_parse("truth 1 2").kind == CMD_BAD);
    c = cmd_parse("mount port 1.25 -2.5");
    CHECK(c.kind == CMD_MOUNT && c.starboard == 0 && c.baseline_m == 1.25 && c.offset_deg == -2.5);
    c = cmd_parse("mount starboard 0.893 0");
    CHECK(c.kind == CMD_MOUNT && c.starboard == 1 && c.baseline_m == 0.893);
    CHECK(cmd_parse("mount aft 0.893 0").kind == CMD_BAD);
    CHECK(cmd_parse("mount port 0.05 0").kind == CMD_BAD);        /* baseline out of range */
    CHECK(cmd_parse("mount port 0.9 200").kind == CMD_BAD);       /* offset out of range */
    CHECK(cmd_parse("mount port 0.9").kind == CMD_BAD);
    CHECK(cmd_parse("mount port 0.9 1 x").kind == CMD_BAD);
    CHECK(cmd_parse("mount").kind == CMD_BAD);
    c = cmd_parse("orient x=fwd z=up");
    CHECK(c.kind == CMD_ORIENT);
    int8_t want[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    CHECK(memcmp(c.orient, want, 9) == 0);
    c = cmd_parse("orient y=fwd z=down");   /* board y forward, z down -> board x = port */
    float in[3] = {1, 2, 3}, out[3];
    orient_apply(c.orient, in, out);
    CHECK(c.kind == CMD_ORIENT && out[0] == 2 && out[1] == -1 && out[2] == 3);
    CHECK(cmd_parse("orient x=fwd y=aft").kind == CMD_BAD);
    CHECK(cmd_parse("level").kind == CMD_LEVEL);
    CHECK(cmd_parse("magcal swing").kind == CMD_MAGCAL_SWING);
    CHECK(cmd_parse("magcal reset").kind == CMD_MAGCAL_RESET);
    CHECK(cmd_parse("imu").kind == CMD_IMU);
    CHECK(cmd_parse("status").kind == CMD_NONE);
}

static void test_skdelta(void) {
    char b[400];
    sk_attitude(b, sizeof b, 0.0123f, -0.0045f, 0.0012f);
    CHECK(strcmp(b, "{\"updates\":[{\"$source\":\"gnss-relay.imu\",\"values\":[{\"path\":\"navigation.attitude\","
                    "\"value\":{\"roll\":0.01230,\"pitch\":-0.00450,\"yaw\":null}},{\"path\":\"navigation.rateOfTurn\","
                    "\"value\":0.00120}]}]}\n") == 0);
    sk_heading(b, sizeof b, true, -0.5f);
    CHECK(strstr(b, "\"path\":\"navigation.headingMagnetic\",\"value\":5.78319") != NULL);
    sk_heading(b, sizeof b, false, 1.0f);
    CHECK(strstr(b, "\"path\":\"navigation.headingCompass\",\"value\":1.00000") != NULL);
    sk_pressure(b, sizeof b, 101325.4f);
    CHECK(strstr(b, "\"path\":\"environment.outside.pressure\",\"value\":101325.4") != NULL);
    sk_temperature(b, sizeof b, 296.15f);
    CHECK(strstr(b, "\"path\":\"environment.inside.temperature\",\"value\":296.15") != NULL);
    /* the heading computed on core 1: its own source, radians in 0..2pi with 6 decimals (as compass/service) */
    sk_heading_true(b, sizeof b, -90.0);
    CHECK(strcmp(b, "{\"updates\":[{\"$source\":\"gnss-relay.compass\",\"values\":[{\"path\":"
                    "\"navigation.headingTrue\",\"value\":4.712389}]}]}\n") == 0);
    sk_heading_true(b, sizeof b, 360.0);
    CHECK(strstr(b, "\"value\":0.000000}") != NULL);
}

static void test_settings(void) {
    settings_t s, d;
    settings_default(&s);
    CHECK(s.orient[0] == 1 && s.orient[4] == -1 && s.orient[8] == -1 && s.cal_kind == MC_NONE);
    s.level_pitch = 0.01f;
    s.A[1] = 0.25f;
    s.cal_kind = MC_TRUTH;
    uint8_t buf[256];
    size_t n = settings_encode(&s, buf);
    CHECK(n > 0 && n <= 256);
    CHECK(settings_decode(buf, n, &d) && memcmp(&s, &d, sizeof s) == 0);
    buf[20] ^= 1;
    CHECK(!settings_decode(buf, n, &d));
    memset(buf, 0xFF, sizeof buf);
    CHECK(!settings_decode(buf, sizeof buf, &d));
    /* the mount round-trips, and defaults to the boat's */
    settings_default(&s);
    CHECK(s.mount_starboard == 1 && s.mount_baseline_m == 0.893 && s.mount_offset_deg == 0.0);
    s.mount_starboard = 0, s.mount_baseline_m = 1.25, s.mount_offset_deg = -2.5;
    n = settings_encode(&s, buf);
    CHECK(settings_decode(buf, n, &d) && memcmp(&s, &d, sizeof s) == 0);
    /* a version 1 record (before the mount) still loads: its calibration kept, the mount the default */
    static const uint8_t v1[] = {
        0x47, 0x43, 0x53, 0x31, 0x01, 0x00, 0x4a, 0x00,                                  /* magic, version 1, len */
        0x01, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0xff,                            /* orient */
        0x0a, 0xd7, 0x23, 0x3c, 0x00, 0x00, 0x00, 0x00,                                  /* level pitch 0.01, roll */
        0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x80, 0x3e, 0x00, 0x00, 0x00, 0x00,          /* A: 0.5 0.25 0 */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00, 0x00,          /*    0 0.5 0 */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3f,          /*    0 0 0.5 */
        0x00, 0x00, 0x80, 0x3f, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x00,          /* b: 1 -2 0 */
        0x00, 0x00, 0x48, 0x42,                                                          /* dip 50 */
        0x02,                                                                            /* cal_kind MC_TRUTH */
        0x40, 0xe2, 0x01, 0x00,                                                          /* cal_gps_s 123456 */
        0x00, 0x00, 0x00, 0x00};                                                         /* CRC, set below */
    uint8_t rec[sizeof v1];
    memcpy(rec, v1, sizeof v1);
    uint32_t crc = settings_crc32(rec, sizeof rec - 4);
    memcpy(rec + sizeof rec - 4, &crc, 4);
    CHECK(settings_decode(rec, sizeof rec, &d));
    CHECK(d.cal_kind == MC_TRUTH && d.A[1] == 0.25f && d.b[1] == -2.0f && d.dip == 50.0f && d.cal_gps_s == 123456);
    CHECK(fabsf(d.level_pitch - 0.01f) < 1e-9f && d.orient[4] == -1);
    CHECK(d.mount_starboard == 1 && d.mount_baseline_m == 0.893 && d.mount_offset_deg == 0.0);
}

int main(void) {
    test_frames();
    test_ahrs_matches_python();
    test_magcal_matches_python();
    test_magcal_rejects_few_bins();
    test_swing();
    test_monitor();
    test_clockfit();
    test_timebase();
    test_commands();
    test_skdelta();
    test_settings();
    printf("%d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
