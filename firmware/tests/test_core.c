/* Host unit tests for the pure firmware logic. Build: scripts/test_firmware.sh */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "receiver.h"
#include "ring.h"

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static uint8_t mem[1024];

static void test_ring_basic(void) {
    ring_t r;
    ring_init(&r, mem, sizeof mem);
    uint32_t c = ring_head(&r);
    for (int i = 0; i < 100; i++) ring_put(&r, (uint8_t)i);
    CHECK(ring_avail(&r, c) == 100);
    CHECK(ring_sync(&r, &c) == 0);
    uint8_t out[200];
    CHECK(ring_peek(&r, c, out, sizeof out) == 100);
    CHECK(out[0] == 0 && out[99] == 99);
    CHECK(ring_peek(&r, c, out, 10) == 10);
    c += 60;
    CHECK(ring_peek(&r, c, out, sizeof out) == 40 && out[0] == 60);
}

static void test_ring_overrun_drops_oldest(void) {
    ring_t r;
    ring_init(&r, mem, sizeof mem);
    uint32_t c = ring_head(&r);
    uint32_t total = sizeof mem + 500;
    for (uint32_t i = 0; i < total; i++) ring_put(&r, (uint8_t)(i & 0xFF));
    uint32_t cap = sizeof mem - RING_GUARD;
    CHECK(ring_sync(&r, &c) == total - cap);
    CHECK(ring_avail(&r, c) == cap);
    uint8_t out[1024];
    CHECK(ring_peek(&r, c, out, sizeof out) == cap);
    CHECK(out[cap - 1] == (uint8_t)((total - 1) & 0xFF));
    CHECK(out[0] == (uint8_t)((total - cap) & 0xFF));
}

static void test_ring_counter_wraps(void) {
    ring_t r;
    ring_init(&r, mem, sizeof mem);
    r.head = 0xFFFFFF00u;
    uint32_t c = r.head;
    for (int i = 0; i < 512; i++) ring_put(&r, (uint8_t)i);
    CHECK(r.head == 0x100u);
    CHECK(ring_avail(&r, c) == 512);
    CHECK(ring_sync(&r, &c) == 0);
    uint8_t out[600];
    CHECK(ring_peek(&r, c, out, sizeof out) == 512 && out[300] == (uint8_t)300);
}

/* RTCM3 frame: D3, 6 zero bits + 10-bit length, payload (first 12 bits = type), 3 CRC bytes (not checked) */
static size_t frame(uint8_t *o, uint16_t type, uint16_t len) {
    o[0] = 0xD3;
    o[1] = (uint8_t)(len >> 8);
    o[2] = (uint8_t)len;
    memset(o + 3, 0x55, len);
    o[3] = (uint8_t)(type >> 4);
    o[4] = (uint8_t)(((type & 0xF) << 4) | 0x5);
    o[3 + len] = o[4 + len] = o[5 + len] = 0xAA;
    return (size_t)len + 6;
}

static void test_scan_msm(void) {
    uint8_t b[400];
    rx_t r;
    rx_init(&r);
    size_t n = frame(b, 1005, 19);
    rx_feed(&r, b, n, 100);
    CHECK(!r.any_msm && r.n_frames == 1);
    n = frame(b, 1077, 200);
    rx_feed(&r, b, n, 200);
    CHECK(r.any_msm && r.last_msm_ms == 200 && r.n_frames == 2);
    /* byte by byte, split anywhere */
    rx_init(&r);
    n = frame(b, 1127, 150);
    for (size_t i = 0; i < n; i++) rx_feed(&r, b + i, 1, 300);
    CHECK(r.any_msm && r.last_msm_ms == 300);
    /* NMEA text between frames and a false D3 (reserved bits set) before a real frame */
    rx_init(&r);
    const char *nmea = "$GNGGA,123519,4807.038,N*47\r\n";
    rx_feed(&r, (const uint8_t *)nmea, strlen(nmea), 400);
    uint8_t bad[2] = {0xD3, 0xFF};
    rx_feed(&r, bad, 2, 400);
    n = frame(b, 1097, 120);
    rx_feed(&r, b, n, 410);
    CHECK(r.any_msm && r.last_msm_ms == 410);
    CHECK(r.any_byte && r.last_byte_ms == 410);
}

static void test_enable_timing(void) {
    rx_t r;
    rx_init(&r);
    CHECK(!rx_want_enable(&r, 1000));
    CHECK(rx_want_enable(&r, RX_BOOT_DELAY_MS));
    rx_mark_enabled(&r, 2000);
    CHECK(r.n_enables == 1 && r.enabled_at_ms == 2000);
    const char *gga = "$GNGGA,1*00\r\n";
    uint8_t b[300];
    size_t n = frame(b, 1077, 100);
    /* receiver streams NMEA and MSM: never re-enable */
    for (uint32_t t = 2500; t <= 20000; t += 1000) {
        rx_feed(&r, (const uint8_t *)gga, strlen(gga), t);
        rx_feed(&r, b, n, t);
        CHECK(!rx_want_enable(&r, t));
    }
    /* receiver power-cycled: NMEA only from 21000 on */
    for (uint32_t t = 21000; t <= 24000; t += 1000) {
        rx_feed(&r, (const uint8_t *)gga, strlen(gga), t);
        CHECK(!rx_want_enable(&r, t));  /* MSM last seen at 20000: stale only from 25000 */
    }
    CHECK(rx_want_enable(&r, 25000));
    rx_mark_enabled(&r, 25000);
    rx_feed(&r, (const uint8_t *)gga, strlen(gga), 30000);
    CHECK(!rx_want_enable(&r, 30000));  /* rate limit: 10 s between enables */
    rx_feed(&r, (const uint8_t *)gga, strlen(gga), 35000);
    CHECK(rx_want_enable(&r, 35000));
}

static void test_silent(void) {
    rx_t r;
    rx_init(&r);
    CHECK(!rx_silent(&r, 4000));
    CHECK(rx_silent(&r, RX_SILENT_MS));
    uint8_t x = '$';
    rx_feed(&r, &x, 1, 5500);
    CHECK(!rx_silent(&r, 6000));
    CHECK(rx_silent(&r, 10500));
    /* silent receiver is not re-enabled after the first time */
    rx_mark_enabled(&r, 2000);
    CHECK(!rx_want_enable(&r, 30000));
}

static void test_client_gate(void) {
    rx_t r;
    rx_init(&r);
    const char *part = "$PQTMVER";
    rx_note_client(&r, (const uint8_t *)part, strlen(part), 1500);
    CHECK(!rx_want_enable(&r, 2000));  /* client mid-line */
    CHECK(rx_want_enable(&r, 2500));   /* client idle >= 1 s */
    const char *rest = "NO*58\r\n";
    rx_note_client(&r, (const uint8_t *)rest, strlen(rest), 2600);
    CHECK(rx_want_enable(&r, 2600));
}

static void test_nmea_command(void) {
    char out[64];
    size_t n = nmea_command(out, sizeof out, "PAIR432,1");
    CHECK(n == strlen("$PAIR432,1*22\r\n"));
    CHECK(strcmp(out, "$PAIR432,1*22\r\n") == 0);
}

static void test_rmc_capture(void) {
    rx_t r;
    rx_init(&r);
    const char *rmc = "$GNRMC,123519.000,A,0000.000,N,00000.000,E,0.0,0.0,231226,,,A*7B\r\n";
    uint8_t b[300];
    size_t n = frame(b, 1077, 50);
    rx_feed(&r, b, n, 100);
    rx_feed(&r, (const uint8_t *)rmc, strlen(rmc), 200);
    CHECK(r.rmc_new && r.rmc_ms == 200);
    CHECK(strncmp(r.rmc, "$GNRMC,123519.000,A", 19) == 0);
    /* 2026-12-23 12:35:19 UTC -> GPS seconds (leap 18) */
    CHECK(rmc_gps_seconds(r.rmc) == 1482064537LL);
    CHECK(rmc_gps_seconds("$GNRMC,123519.000,V,,,,,,,231226,,,N*00") == -1);
    CHECK(rmc_gps_seconds("$GNRMC,123519.000,A,0000.000,N,00000.000,E,0.0,0.0,231226,,,A*00") == -1);
}

/* compass/service/nmea.py rmc_speed_mps (tests/test_fusion_service.py::test_rmc_speed), plus the checksum */
static void test_rmc_speed(void) {
    char s[128];
    double v = -1;
    nmea_command(s, sizeof s, "GNRMC,123519,A,0000.000,N,00000.000,E,10.0,084.4,231226,,,A");
    CHECK(rmc_speed_mps(s, &v) && fabs(v - 10.0 * 1852.0 / 3600.0) < 1e-9);
    nmea_command(s, sizeof s, "GNRMC,123519,V,0000.000,N,00000.000,E,10.0,084.4,231226,,,N");
    CHECK(!rmc_speed_mps(s, &v));                         /* no fix */
    nmea_command(s, sizeof s, "GNRMC,123519,A,0000.000,N,00000.000,E,,084.4,231226,,,A");
    CHECK(!rmc_speed_mps(s, &v));                         /* no speed */
    nmea_command(s, sizeof s, "GNGGA,123519,0000.000,N");
    CHECK(!rmc_speed_mps(s, &v));                         /* not an RMC */
    nmea_command(s, sizeof s, "GNRMC,123519,A,0000.000,N,00000.000,E,10.0,084.4,231226,,,A");
    s[strlen(s) - 3] ^= 1;                                /* a checksum digit */
    CHECK(!rmc_speed_mps(s, &v));
    nmea_command(s, sizeof s, "GNRMC,123519,A,0000.000,N,00000.000,E,x,084.4,231226,,,A");
    CHECK(!rmc_speed_mps(s, &v));                         /* not a number */
}

int main(void) {
    test_rmc_speed();
    test_rmc_capture();
    test_ring_basic();
    test_ring_overrun_drops_oldest();
    test_ring_counter_wraps();
    test_scan_msm();
    test_enable_timing();
    test_silent();
    test_client_gate();
    test_nmea_command();
    printf("%d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
