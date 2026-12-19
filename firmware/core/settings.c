#include "settings.h"

#include <string.h>

uint32_t settings_crc32(const uint8_t *d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

void settings_default(settings_t *s) {
    memset(s, 0, sizeof *s);
    static const int8_t xfwd_zup[9] = {1, 0, 0, 0, -1, 0, 0, 0, -1};
    memcpy(s->orient, xfwd_zup, 9);
    s->A[0] = s->A[4] = s->A[8] = 0.5f;
    s->mount_starboard = 1;
    s->mount_baseline_m = 0.893;
    s->mount_offset_deg = 0.0;
}

/* Fixed layout, little-endian (host and RP2040 both are). */
static size_t pack(const settings_t *s, uint8_t *p) {
    size_t n = 0;
#define PUT(x)                          \
    do {                                \
        memcpy(p + n, &(x), sizeof(x)); \
        n += sizeof(x);                 \
    } while (0)
    PUT(s->orient);
    PUT(s->level_pitch);
    PUT(s->level_roll);
    PUT(s->A);
    PUT(s->b);
    PUT(s->dip);
    PUT(s->cal_kind);
    PUT(s->cal_gps_s);
    PUT(s->mount_starboard);
    PUT(s->mount_baseline_m);
    PUT(s->mount_offset_deg);
#undef PUT
    return n;
}

/* version 1 lacks the mount: it keeps settings_default's */
static size_t unpack(settings_t *s, const uint8_t *p, int version) {
    size_t n = 0;
#define GET(x)                          \
    do {                                \
        memcpy(&(x), p + n, sizeof(x)); \
        n += sizeof(x);                 \
    } while (0)
    settings_default(s);
    GET(s->orient);
    GET(s->level_pitch);
    GET(s->level_roll);
    GET(s->A);
    GET(s->b);
    GET(s->dip);
    GET(s->cal_kind);
    GET(s->cal_gps_s);
    if (version >= 2) {
        GET(s->mount_starboard);
        GET(s->mount_baseline_m);
        GET(s->mount_offset_deg);
    }
#undef GET
    return n;
}

size_t settings_encode(const settings_t *s, uint8_t out[256]) {
    uint32_t magic = SETTINGS_MAGIC;
    uint16_t version = SETTINGS_VERSION, len;
    len = (uint16_t)pack(s, out + 8);
    memcpy(out, &magic, 4);
    memcpy(out + 4, &version, 2);
    memcpy(out + 6, &len, 2);
    uint32_t crc = settings_crc32(out, 8u + len);
    memcpy(out + 8 + len, &crc, 4);
    return 12u + len;
}

bool settings_decode(const uint8_t *in, size_t n, settings_t *s) {
    uint32_t magic, crc;
    uint16_t version, len;
    if (n < 12) return false;
    memcpy(&magic, in, 4);
    memcpy(&version, in + 4, 2);
    memcpy(&len, in + 6, 2);
    if (magic != SETTINGS_MAGIC || version < 1 || version > SETTINGS_VERSION || 12u + len > n) return false;
    memcpy(&crc, in + 8 + len, 4);
    if (crc != settings_crc32(in, 8u + len)) return false;
    settings_t tmp;
    if (unpack(&tmp, in + 8, version) != len) return false;
    *s = tmp;
    return true;
}
