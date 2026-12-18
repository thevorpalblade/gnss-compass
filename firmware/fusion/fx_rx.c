/* compass.receiver / compass.io.Pairer in C. */
#include "fx_rx.h"

#include <stdlib.h>
#include <string.h>

void fx_rx_init(fx_rx_t *r, fx_store_t *store) {
    memset(r, 0, sizeof *r);
    r->store = store;
}

/* -- NMEA: gnsslog.sentences' regex \$((G[A-Z])(GGA|RMC),([\x20-\x7e]*?))\*([0-9A-Fa-f]{2}) -------------- */
static int hexval(uint8_t c) {
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

/* A regex match at i: its end (past the checksum) and where the body ends ('*'), else 0. */
static int nmea_match(const uint8_t *b, int n, int i, int *star) {
    if (i + 7 > n || b[i] != '$' || b[i + 1] != 'G' || b[i + 2] < 'A' || b[i + 2] > 'Z') return 0;
    if (memcmp(b + i + 3, "GGA,", 4) && memcmp(b + i + 3, "RMC,", 4)) return 0;
    for (int j = i + 7; j < n; j++) {
        if (b[j] < 0x20 || b[j] > 0x7e) return 0;
        if (b[j] == '*' && j + 2 < n && hexval(b[j + 1]) >= 0 && hexval(b[j + 2]) >= 0) {
            *star = j;
            return j + 3;
        }
    }
    return 0;
}

/* fields split at ',', in place */
static int split(char *s, char **f, int cap) {
    int k = 0;
    f[k++] = s;
    for (char *p = s; *p && k < cap; p++)
        if (*p == ',') {
            *p = 0;
            f[k++] = p + 1;
        }
    return k;
}

int fx_parse_num(const char *s, int len, int allow_dot, double *v) {
    static const double P10[23] = {1e0,  1e1,  1e2,  1e3,  1e4,  1e5,  1e6,  1e7,  1e8,  1e9,  1e10, 1e11,
                                   1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18, 1e19, 1e20, 1e21, 1e22};
    if (len <= 0) return 0;
    int digits = 0, dots = 0;
    for (int i = 0; i < len; i++) {
        char c = s[i];
        if (c >= '0' && c <= '9') digits++;
        else if (c == '.' && allow_dot) dots++;
        else if (!((c == '-' || c == '+') && i == 0)) return 0;
    }
    if (!digits || dots > 1) return 0;
    /* the digits as an integer m and the count of decimals k: m / 10^k is one division of two exact doubles while
       m < 2^53 and k <= 22, which IEEE rounds correctly: what strtod gives */
    uint64_t m = 0;
    int k = 0, sig = 0, after = 0, extra = 0;
    for (int i = 0; i < len; i++) {
        char c = s[i];
        if (c == '.') {
            after = 1;
        } else if (c >= '0' && c <= '9') {
            if (sig < 19) {
                m = m * 10 + (uint64_t)(c - '0');
                sig += m != 0;
                k += after;
            } else if (!after) {
                extra++;                              /* integer digits past 19: scale up instead */
            }
        }
    }
    double x = (double)m;
    while (extra > 0) x *= 10.0, extra--;
    if (k > 22) x /= P10[k - 22], k = 22;
    x /= P10[k];
    *v = s[0] == '-' ? -x : x;
    return 1;
}

static void nmea(fx_rx_t *r, const uint8_t *b, int start, int star) {
    char s[128], *f[24];
    int len = star - (start + 7);                     /* the fields after "$GxKKK," */
    if (len < 0 || len >= (int)sizeof s) return;
    memcpy(s, b + start + 7, (size_t)len);
    s[len] = 0;
    int nf = split(s, f, 24);
    if (!memcmp(b + start + 3, "RMC", 3)) {
        double yy;
        if (nf > 8 && !strcmp(f[1], "A") && strlen(f[8]) == 6 && fx_parse_num(f[8] + 4, 2, 0, &yy) && yy < 80)
            r->time_ok = 1;
        return;
    }
    if (nf < 6 || !f[5][0] || !strcmp(f[5], "0")) return;  /* _llh_from_gga: no fix */
    double d, m, lo_d, lo_m, h, sep = 0.0;
    if (nf < 9 || strlen(f[1]) < 2 || strlen(f[3]) < 3) return;
    if (!fx_parse_num(f[1], 2, 0, &d) || !fx_parse_num(f[1] + 2, (int)strlen(f[1]) - 2, 1, &m)) return;
    if (!fx_parse_num(f[3], 3, 0, &lo_d) || !fx_parse_num(f[3] + 3, (int)strlen(f[3]) - 3, 1, &lo_m)) return;
    if (!fx_parse_num(f[8], (int)strlen(f[8]), 1, &h)) return;
    if (nf < 11) return;                               /* f[10] is read, IndexError -> None */
    if (f[10][0] && !fx_parse_num(f[10], (int)strlen(f[10]), 1, &sep)) return;
    double lat = d + m / 60.0, lon = lo_d + lo_m / 60.0;
    if (!strcmp(f[2], "S")) lat = -lat;
    if (!strcmp(f[4], "W")) lon = -lon;
    r->llh[0] = lat;
    r->llh[1] = lon;
    r->llh[2] = h + sep;
    r->has_llh = 1;
}

/* -- RTCM ------------------------------------------------------------------------------------------------ */
static int frame_at(const uint8_t *b, int n, int i) {  /* gnsslog.iter_frames at i: the frame's end, else 0 */
    if (b[i] != 0xD3 || (b[i + 1] & 0xFC)) return 0;
    int ln = ((b[i + 1] & 3) << 8) | b[i + 2];
    int end = i + 6 + ln;
    if (end > n || ln < 2) return 0;
    int mt = (b[i + 3] << 4) | (b[i + 4] >> 4);
    if (mt < 1000 || mt > 1230) return 0;
    uint32_t crc = (uint32_t)b[end - 3] << 16 | (uint32_t)b[end - 2] << 8 | b[end - 1];
    return fx_crc24q(b + i, end - i - 3) == crc ? end : 0;
}

static void deliver(fx_rx_t *r, fx_epoch_fn fn, void *ctx) {
    if (r->cur_done) {
        r->cur_done = r->has_cur = 0;
        fn(ctx, &r->cur);
    }
}

static void flush(fx_rx_t *r) { r->cur_done = r->has_cur; }

static void rtcm(fx_rx_t *r, const uint8_t *fr, int len, fx_epoch_fn fn, void *ctx) {
    int mt = (fr[3] << 4) | (fr[4] >> 4);
    if (mt == 1019 || mt == 1042 || mt == 1046) {
        fx_eph_t e;
        if (fx_decode_eph(fr, len, &e) && r->store) fx_store_add(r->store, &e);
        return;
    }
    static fx_msm_t msm;                              /* one message at a time, for every decoder */
    fx_msm_t *m = &msm;
    if (!fx_decode_msm7(fr, len, m) || !r->time_ok) return;
    if (r->has_cur && !r->cur_done && r->cur.tow_ms != m->tow_ms) flush(r);
    deliver(r, fn, ctx);
    fx_epoch_t *c = &r->cur;
    if (!r->has_cur) {
        r->has_cur = 1;
        c->tow_ms = m->tow_ms;
        c->has_llh = r->has_llh;
        memcpy(c->llh, r->llh, sizeof c->llh);
        memset(c->sats, 0, sizeof c->sats);
        c->n = 0;
    }
    /* sats.update(m.sats): a satellite in this message replaces its earlier signals */
    int k = 0;
    for (int i = 0; i < c->n; i++)
        if (!(m->present[c->obs[i].slot / 64] >> (c->obs[i].slot % 64) & 1)) c->obs[k++] = c->obs[i];
    c->n = k;
    for (int i = 0; i < m->n && c->n < FX_MAXOBS; i++) c->obs[c->n++] = m->obs[i];
    for (int w = 0; w < 3; w++) c->sats[w] |= m->present[w];
    if (!m->multi) flush(r);
}

/* one scan of the buffer, as ReceiverDecoder.feed over self.buf + data */
static void scan(fx_rx_t *r, fx_epoch_fn fn, void *ctx) {
    const uint8_t *b = r->buf;
    int n = r->n, consumed = 0, regex_from = 0;
    for (int i = 0; i < n;) {
        int end = i < n - 6 ? frame_at(b, n, i) : 0, star = 0;
        if (end) {
            rtcm(r, b + i, end - i, fn, ctx);
            consumed = i = end;
            continue;
        }
        if (i >= regex_from && b[i] == '$') {
            int mend = nmea_match(b, n, i, &star);
            if (mend) {
                regex_from = mend;                        /* finditer resumes after a match, valid or not */
                uint8_t cs = 0;
                int dollar = 0;
                for (int j = i + 1; j < star; j++) cs ^= b[j], dollar |= b[j] == '$';
                if (!dollar && cs == (hexval(b[star + 1]) << 4 | hexval(b[star + 2]))) {
                    nmea(r, b, i, star);
                    consumed = i = mend;
                    continue;
                }
            }
        }
        i++;
    }
    int keep = n - consumed;
    if (keep > FXR_KEEP) keep = FXR_KEEP;
    memmove(r->buf, r->buf + n - keep, (size_t)keep);
    r->n = keep;
}

void fx_rx_feed(fx_rx_t *r, const uint8_t *data, int n, fx_epoch_fn fn, void *ctx) {
    while (n > 0) {
        int k = n < FXR_PIECE ? n : FXR_PIECE;
        memcpy(r->buf + r->n, data, (size_t)k);
        r->n += k;
        data += k;
        n -= k;
        scan(r, fn, ctx);
    }
    deliver(r, fn, ctx);
}

/* -- pairing --------------------------------------------------------------------------------------------- */
void fx_pair_init(fx_pair_t *p) {
    memset(p, 0, sizeof *p);
    p->max_age_ms = 5000;
}

static void drop(fx_pair_t *p, int role, int i) {
    for (int j = i + 1; j < p->n[role]; j++) p->pending[role][j - 1] = p->pending[role][j];
    p->n[role]--;
}

void fx_pair_add(fx_pair_t *p, int role, const fx_epoch_t *ep, fx_pair_fn fn, void *ctx) {
    int other = !role;
    if (ep->tow_ms > p->latest) p->latest = ep->tow_ms;
    int found = -1;
    for (int i = 0; i < p->n[other]; i++)
        if (p->pending[other][i].tow_ms == ep->tow_ms) found = i;
    if (found >= 0) {
        const fx_epoch_t *o = &p->pending[other][found];
        if (role == 0) fn(ctx, ep, o);
        else fn(ctx, o, ep);
        drop(p, other, found);
    } else if (p->latest - ep->tow_ms <= p->max_age_ms) {
        int i;
        for (i = 0; i < p->n[role]; i++)                   /* a dict: the same time replaces */
            if (p->pending[role][i].tow_ms == ep->tow_ms) break;
        if (i == p->n[role]) {
            if (p->n[role] == FXP_CAP) drop(p, role, 0);   /* full: the oldest waiting goes */
            i = p->n[role]++;
        }
        p->pending[role][i] = *ep;
    }
    for (int r = 0; r < 2; r++)
        for (int i = p->n[r] - 1; i >= 0; i--)
            if (p->latest - p->pending[r][i].tow_ms > p->max_age_ms) drop(p, r, i);
}
