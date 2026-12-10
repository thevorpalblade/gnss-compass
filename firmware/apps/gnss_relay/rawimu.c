#include "rawimu.h"

#include <string.h>

uint16_t raw_crc16(const uint8_t *d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)(d[i] << 8);
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

typedef struct {
    uint8_t *out;
    size_t n;
} wr_t;

static void put(wr_t *w, const void *p, size_t len) {  /* little-endian host and target */
    memcpy(w->out + w->n, p, len);
    w->n += len;
}
static void u8(wr_t *w, uint8_t v) { put(w, &v, 1); }

static wr_t begin(uint8_t *out, uint8_t type) {
    out[0] = 0xA5;
    out[1] = 0x5A;
    out[2] = type;
    return (wr_t){out, 4};
}

static size_t finish(wr_t *w) {
    w->out[3] = (uint8_t)(w->n - 4);
    uint16_t crc = raw_crc16(w->out + 2, w->n - 2);
    put(w, &crc, 2);
    return w->n;
}

size_t raw_inertial(uint8_t *out, int64_t t, uint8_t flags, const int16_t g[3], const int16_t a[3]) {
    wr_t w = begin(out, RAW_INERTIAL);
    put(&w, &t, 8);
    u8(&w, flags);
    put(&w, g, 6);
    put(&w, a, 6);
    return finish(&w);
}

size_t raw_magnetic(uint8_t *out, int64_t t, uint8_t flags, const int16_t m[3]) {
    wr_t w = begin(out, RAW_MAGNETIC);
    put(&w, &t, 8);
    u8(&w, flags);
    put(&w, m, 6);
    return finish(&w);
}

size_t raw_pressure(uint8_t *out, int64_t t, uint8_t flags, uint32_t p, int16_t temp) {
    wr_t w = begin(out, RAW_PRESSURE);
    put(&w, &t, 8);
    u8(&w, flags);
    put(&w, &p, 4);
    put(&w, &temp, 2);
    return finish(&w);
}

size_t raw_time(uint8_t *out, int64_t t, uint8_t state, uint32_t pps, int32_t offset_us, int32_t drift_ppb,
                uint16_t jitter_us) {
    wr_t w = begin(out, RAW_TIME);
    put(&w, &t, 8);
    u8(&w, state);
    put(&w, &pps, 4);
    put(&w, &offset_us, 4);
    put(&w, &drift_ppb, 4);
    put(&w, &jitter_us, 2);
    return finish(&w);
}

size_t raw_config(uint8_t *out, const float scales[3], const int8_t orient[9], float level_pitch, float level_roll,
                  const float A[9], const float b[3], float dip, uint8_t kind) {
    wr_t w = begin(out, RAW_CONFIG);
    put(&w, scales, 12);
    put(&w, orient, 9);
    put(&w, &level_pitch, 4);
    put(&w, &level_roll, 4);
    put(&w, A, 36);
    put(&w, b, 12);
    put(&w, &dip, 4);
    u8(&w, kind);
    return finish(&w);
}
