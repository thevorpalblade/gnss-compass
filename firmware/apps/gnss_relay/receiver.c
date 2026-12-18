#include "receiver.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { S_SYNC, S_LEN1, S_LEN2, S_TYPE1, S_TYPE2, S_SKIP };

void rx_init(rx_t *r) { memset(r, 0, sizeof *r); }

static bool is_msm7(uint16_t type) { return type == 1077 || type == 1097 || type == 1127; }

void rx_feed(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now) {
    if (!n) return;
    r->any_byte = true;
    r->last_byte_ms = now;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t b = d[i];
        switch (r->st) {
        case S_SYNC:
            if (b == 0xD3) {
                r->st = S_LEN1;
                r->in_line = false;
            } else if (b == '$') {
                r->in_line = true;
                r->line_len = 0;
                r->line[r->line_len++] = '$';
            } else if (r->in_line) {
                if (b == '\n' || r->line_len >= sizeof r->line - 1) {
                    r->line[r->line_len] = 0;
                    r->in_line = false;
                    if (b == '\n' && r->line_len > 7 && memcmp(r->line + 3, "RMC,", 4) == 0) {
                        memcpy(r->rmc, r->line, (size_t)r->line_len + 1);
                        r->rmc_new = true;
                        r->rmc_ms = now;
                    }
                } else if (b != '\r') {
                    r->line[r->line_len++] = (char)b;
                }
            }
            break;
        case S_LEN1:
            if (b & 0xFC) {
                r->st = (b == 0xD3) ? S_LEN1 : S_SYNC;
            } else {
                r->len = (uint16_t)((b & 0x03) << 8);
                r->st = S_LEN2;
            }
            break;
        case S_LEN2:
            r->len |= b;
            r->n_frames++;
            if (r->len < 2) {
                r->skip = (uint16_t)(r->len + 3);
                r->st = S_SKIP;
            } else {
                r->st = S_TYPE1;
            }
            break;
        case S_TYPE1:
            r->t1 = b;
            r->st = S_TYPE2;
            break;
        case S_TYPE2: {
            uint16_t type = (uint16_t)((r->t1 << 4) | (b >> 4));
            if (is_msm7(type)) {
                r->any_msm = true;
                r->last_msm_ms = now;
            }
            r->skip = (uint16_t)(r->len - 2 + 3);
            r->st = S_SKIP;
            break;
        }
        default: /* S_SKIP */
            if (--r->skip == 0) r->st = S_SYNC;
            break;
        }
    }
}

void rx_note_client(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now) {
    if (!n) return;
    r->last_client_ms = now;
    r->client_midline = d[n - 1] != '\n';
}

static bool gate_open(const rx_t *r, uint32_t now) {
    return !r->client_midline || now - r->last_client_ms >= RX_CLIENT_IDLE_MS;
}

bool rx_want_enable(const rx_t *r, uint32_t now) {
    if (!gate_open(r, now)) return false;
    if (!r->enabled_once) return now >= RX_BOOT_DELAY_MS;
    if (now - r->last_enable_ms < RX_REENABLE_MIN_MS) return false;
    bool bytes_recent = r->any_byte && now - r->last_byte_ms < RX_SILENT_MS;
    bool msm_stale = !r->any_msm || now - r->last_msm_ms >= RX_MSM_TIMEOUT_MS;
    return bytes_recent && msm_stale;
}

void rx_mark_enabled(rx_t *r, uint32_t now) {
    if (!r->enabled_once) r->enabled_at_ms = now;
    r->enabled_once = true;
    r->last_enable_ms = now;
    r->n_enables++;
}

bool rx_silent(const rx_t *r, uint32_t now) {
    return r->any_byte ? now - r->last_byte_ms >= RX_SILENT_MS : now >= RX_SILENT_MS;
}

size_t nmea_command(char *out, size_t cap, const char *body) {
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
    int n = snprintf(out, cap, "$%s*%02X\r\n", body, cs);
    return n < 0 ? 0 : (size_t)n;
}

static int64_t days_from_civil(int y, int m, int d) {   /* days since 1970-01-01 */
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    int64_t yoe = y - era * 400;
    int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

static const char *field(const char *s, int n) {
    while (n-- > 0) {
        s = strchr(s, ',');
        if (!s) return NULL;
        s++;
    }
    return s;
}

/* "$...*CS" with a matching checksum */
static bool checksum_ok(const char *s) {
    const char *star = strchr(s, '*');
    if (s[0] != '$' || !star) return false;
    uint8_t cs = 0;
    for (const char *p = s + 1; p < star; p++) cs ^= (uint8_t)*p;
    unsigned want;
    return sscanf(star + 1, "%2x", &want) == 1 && want == cs;
}

bool rmc_speed_mps(const char *rmc, double *mps) {
    if (!checksum_ok(rmc) || strncmp(rmc + 3, "RMC,", 4) != 0) return false;
    const char *st = field(rmc, 2), *v = field(rmc, 7);
    if (!st || !v || *st != 'A' || *v == ',' || *v == '*') return false;
    char *end;
    double kn = strtod(v, &end);
    if (end == v || (*end != ',' && *end != '*')) return false;
    *mps = kn * 1852.0 / 3600.0;
    return true;
}

int64_t rmc_gps_seconds(const char *rmc) {
    if (!checksum_ok(rmc)) return -1;
    const char *t = field(rmc, 1), *st = field(rmc, 2), *dt = field(rmc, 9);
    if (!t || !st || !dt || *st != 'A') return -1;
    int hh, mm, ss, dd, mo, yy;
    if (sscanf(t, "%2d%2d%2d", &hh, &mm, &ss) != 3 || sscanf(dt, "%2d%2d%2d", &dd, &mo, &yy) != 3) return -1;
    int64_t days = days_from_civil(2000 + yy, mo, dd) - days_from_civil(1980, 1, 6);
    return days * 86400 + hh * 3600 + mm * 60 + ss + 18;
}
