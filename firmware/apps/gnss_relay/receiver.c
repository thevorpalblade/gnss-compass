#include "receiver.h"

#include <stdio.h>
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
            if (b == 0xD3) r->st = S_LEN1;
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
