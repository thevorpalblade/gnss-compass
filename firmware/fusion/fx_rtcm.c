/* compass.rtcm in C. Every value is computed with the same double operations as the Python, so the decoded
 * phases and ephemerides are bit for bit the same. */
#include "fx_rtcm.h"

#include <string.h>

const char fx_code_name[FX_NCODE][3] = {"1C", "1X", "2I", "1P", "5Q", "5X", "5I", "5P", "5D"};

#define RANGE_MS (FX_C * 1e-3)
#define L1 1575.42e6
#define L5 1176.45e6
#define B1 1561.098e6

uint32_t fx_crc24q(const uint8_t *p, int n) {
    static uint32_t table[256];
    if (!table[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i << 16;
            for (int k = 0; k < 8; k++) c = (c << 1) ^ (c & 0x800000 ? 0x1864CFB : 0);
            table[i] = c & 0xFFFFFF;
        }
    uint32_t crc = 0;
    for (int i = 0; i < n; i++) crc = ((crc << 8) & 0xFFFFFF) ^ table[(crc >> 16) ^ p[i]];
    return crc;
}

/* MSB-first bit reader over the payload; a read past the end sets bad */
typedef struct {
    const uint8_t *p;
    int nbits, pos, bad;
} bits_t;

static uint32_t getu(bits_t *b, int k) {
    if (b->pos + k > b->nbits) {
        b->bad = 1;
        b->pos += k;
        return 0;
    }
    uint32_t v = 0;
    for (int i = 0; i < k; i++, b->pos++) v = v << 1 | (b->p[b->pos >> 3] >> (7 - (b->pos & 7)) & 1);
    return v;
}
static int32_t gets(bits_t *b, int k) {
    uint32_t x = getu(b, k);
    return k < 32 && x >> (k - 1) ? (int32_t)(x - (1u << k)) : (int32_t)x;
}
static uint64_t getu64(bits_t *b, int k) {
    uint64_t hi = k > 32 ? getu(b, k - 32) : 0;
    return hi << (k > 32 ? 32 : 0) | getu(b, k > 32 ? 32 : k);
}

/* MSM signal-mask index (1-based) -> PREFER index, -1 for a code form_dd never picks, -2 for no code at all
 * (compass.rtcm.SIG: the cell is dropped). Frequencies follow compass.rtcm.FREQ. */
static int sig_code(char sys, int g, double *f) {
    static const struct { char sys; uint8_t g; int8_t code; } map[] = {
        {'G', 2, 0}, {'G', 3, 3}, {'G', 4, -1}, {'G', 8, -1}, {'G', 9, -1}, {'G', 10, -1}, {'G', 15, -1},
        {'G', 16, -1}, {'G', 17, -1}, {'G', 22, 6}, {'G', 23, 4}, {'G', 24, 5}, {'G', 30, -1}, {'G', 31, -1},
        {'G', 32, 1},
        {'J', 2, -1}, {'J', 15, -1}, {'J', 16, -1}, {'J', 17, -1}, {'J', 22, -1}, {'J', 23, -1}, {'J', 24, -1},
        {'J', 30, -1}, {'J', 31, -1}, {'J', 32, -1},
        {'E', 2, 0}, {'E', 3, -1}, {'E', 4, -1}, {'E', 5, 1}, {'E', 6, -1}, {'E', 8, -1}, {'E', 9, -1},
        {'E', 10, -1}, {'E', 11, -1}, {'E', 12, -1}, {'E', 14, -1}, {'E', 15, -1}, {'E', 16, -1}, {'E', 18, -1},
        {'E', 19, -1}, {'E', 20, -1}, {'E', 22, 6}, {'E', 23, 4}, {'E', 24, 5},
        {'C', 2, 2}, {'C', 3, -1}, {'C', 4, -1}, {'C', 8, -1}, {'C', 9, -1}, {'C', 10, -1}, {'C', 14, -1},
        {'C', 15, -1}, {'C', 16, -1}, {'C', 22, 8}, {'C', 23, 7}, {'C', 24, 5}, {'C', 25, -1}, {'C', 30, -1},
        {'C', 31, 3}, {'C', 32, 1},
    };
    for (unsigned i = 0; i < sizeof map / sizeof *map; i++)
        if (map[i].sys == sys && map[i].g == g) {
            int c = map[i].code;
            if (c >= 0) {
                char band = fx_code_name[c][0];
                *f = band == '5' ? L5 : band == '2' ? B1 : L1;      /* C '2' is B1I; 'G'/'E' never pick a '2' */
            }
            return c;
        }
    return -2;
}

int fx_decode_msm7(const uint8_t *frame, int len, fx_msm_t *out) {
    bits_t b = {frame + 3, (len - 6) * 8, 0, 0};
    int mt = (int)getu(&b, 12);
    char sys = mt == 1077 ? 'G' : mt == 1097 ? 'E' : mt == 1117 ? 'J' : mt == 1127 ? 'C' : 0;
    if (!sys) return 0;
    getu(&b, 12);
    uint32_t tow = getu(&b, 30);
    out->tow_ms = (int32_t)(sys == 'C' ? (tow + 14000) % FX_WEEK_MS : tow);
    out->multi = (int)getu(&b, 1);
    getu(&b, 3 + 7 + 2 + 2 + 1 + 3);
    uint64_t satmask = getu64(&b, 64);
    uint32_t sigmask = getu(&b, 32);
    int sats[64], sigs[32], ns = 0, ng = 0;
    for (int i = 0; i < 64; i++)
        if (satmask >> (63 - i) & 1) sats[ns++] = i + 1;
    for (int i = 0; i < 32; i++)
        if (sigmask >> (31 - i) & 1) sigs[ng++] = i + 1;
    int ncell = ns * ng;
    if (ncell > 64) return 0;
    uint64_t cellmask = ncell ? getu64(&b, ncell) : 0;
    int cs[64], cg[64], nc = 0;
    for (int k = 0; k < ncell; k++)
        if (cellmask >> (ncell - 1 - k) & 1) {
            cs[nc] = k / ng;
            cg[nc++] = sigs[k % ng];
        }
    uint32_t rint[64], rmod[64];
    for (int i = 0; i < ns; i++) rint[i] = getu(&b, 8);
    getu(&b, 4 * ns);
    for (int i = 0; i < ns; i++) rmod[i] = getu(&b, 10);
    b.pos += 14 * ns;                                      /* rough phase-range rates */
    b.pos += 20 * nc;                                      /* fine pseudoranges */
    int32_t fcp[64];
    uint16_t lock[64], cnr[64];
    uint8_t half[64];
    for (int k = 0; k < nc; k++) fcp[k] = gets(&b, 24);
    for (int k = 0; k < nc; k++) lock[k] = (uint16_t)getu(&b, 10);
    for (int k = 0; k < nc; k++) half[k] = (uint8_t)getu(&b, 1);
    for (int k = 0; k < nc; k++) cnr[k] = (uint16_t)getu(&b, 10);
    getu(&b, 15 * nc);                                     /* fine phase-range rates (and the length check) */
    if (b.bad) return 0;
    out->n = 0;
    memset(out->present, 0, sizeof out->present);
    for (int k = 0; k < nc; k++) {
        int s = sats[cs[k]], i = cs[k];
        double f = 0;
        int code = sig_code(sys, cg[k], &f);
        if (code == -2 || rint[i] == 255) continue;        /* no code, or no rough range: no SigObs */
        int slot = sys == 'J' ? -1 : fx_slot(sys, s);
        if (slot < 0) continue;
        out->present[slot / 64] |= 1ull << (slot % 64);
        if (code < 0) continue;
        double rough = rint[i] + rmod[i] / 1024.0;
        fx_obs_t *o = &out->obs[out->n++];
        o->slot = (uint8_t)slot;
        o->code = (uint8_t)code;
        o->has_cp = fcp[k] != -(1 << 23);
        o->cp = o->has_cp ? (rough + fcp[k] * 0x1p-31) * RANGE_MS * f / FX_C : 0.0;
        o->lock = lock[k];
        o->half = half[k];
        o->cnr = cnr[k];
    }
    return 1;
}

/* compass.rtcm._GPS1019 / _BDS1042 / _GAL1046: (field, bits, signed) in transmission order after the message
 * number; FXE_N + k are fields the orbit does not use (prn, week, iode, health, clock, skipped bits). */
enum { X_PRN = FXE_N, X_IODE, X_HEALTH, X_SKIP };
typedef struct { int8_t field, bits, sgn; } spec_t;
static const spec_t GPS[] = {
    {X_PRN, 6, 0}, {X_SKIP, 10, 0}, {X_SKIP, 4, 0}, {X_SKIP, 2, 0}, {FXE_IDOT, 14, 1}, {X_IODE, 8, 0},
    {X_SKIP, 16, 0}, {X_SKIP, 8, 1}, {X_SKIP, 16, 1}, {X_SKIP, 22, 1}, {X_SKIP, 10, 0}, {FXE_CRS, 16, 1},
    {FXE_DN, 16, 1}, {FXE_M0, 32, 1}, {FXE_CUC, 16, 1}, {FXE_E, 32, 0}, {FXE_CUS, 16, 1}, {FXE_SQRTA, 32, 0},
    {FXE_TOE, 16, 0}, {FXE_CIC, 16, 1}, {FXE_OMEGA0, 32, 1}, {FXE_CIS, 16, 1}, {FXE_I0, 32, 1},
    {FXE_CRC, 16, 1}, {FXE_OMEGA, 32, 1}, {FXE_OMEGADOT, 24, 1}, {X_SKIP, 8, 1}, {X_HEALTH, 6, 0}, {-1, 0, 0}};
static const spec_t GAL[] = {
    {X_PRN, 6, 0}, {X_SKIP, 12, 0}, {X_IODE, 10, 0}, {X_SKIP, 8, 0}, {FXE_IDOT, 14, 1}, {X_SKIP, 14, 0},
    {X_SKIP, 6, 1}, {X_SKIP, 21, 1}, {X_SKIP, 31, 1}, {FXE_CRS, 16, 1}, {FXE_DN, 16, 1}, {FXE_M0, 32, 1},
    {FXE_CUC, 16, 1}, {FXE_E, 32, 0}, {FXE_CUS, 16, 1}, {FXE_SQRTA, 32, 0}, {FXE_TOE, 14, 0},
    {FXE_CIC, 16, 1}, {FXE_OMEGA0, 32, 1}, {FXE_CIS, 16, 1}, {FXE_I0, 32, 1}, {FXE_CRC, 16, 1},
    {FXE_OMEGA, 32, 1}, {FXE_OMEGADOT, 24, 1}, {X_SKIP, 10, 1}, {X_SKIP, 10, 1}, {X_HEALTH, 2, 0}, {-1, 0, 0}};
static const spec_t BDS[] = {
    {X_PRN, 6, 0}, {X_SKIP, 13, 0}, {X_SKIP, 4, 0}, {FXE_IDOT, 14, 1}, {X_IODE, 5, 0}, {X_SKIP, 17, 0},
    {X_SKIP, 11, 1}, {X_SKIP, 22, 1}, {X_SKIP, 24, 1}, {X_SKIP, 5, 0}, {FXE_CRS, 18, 1}, {FXE_DN, 16, 1},
    {FXE_M0, 32, 1}, {FXE_CUC, 18, 1}, {FXE_E, 32, 0}, {FXE_CUS, 18, 1}, {FXE_SQRTA, 32, 0},
    {FXE_TOE, 17, 0}, {FXE_CIC, 18, 1}, {FXE_OMEGA0, 32, 1}, {FXE_CIS, 18, 1}, {FXE_I0, 32, 1},
    {FXE_CRC, 18, 1}, {FXE_OMEGA, 32, 1}, {FXE_OMEGADOT, 24, 1}, {X_SKIP, 10, 1}, {X_SKIP, 10, 1},
    {X_HEALTH, 1, 0}, {-1, 0, 0}};

int fx_decode_eph(const uint8_t *frame, int len, fx_eph_t *out) {
    bits_t b = {frame + 3, (len - 6) * 8, 0, 0};
    int mt = (int)getu(&b, 12);
    char sys = mt == 1019 ? 'G' : mt == 1046 ? 'E' : mt == 1042 ? 'C' : 0;
    if (!sys) return 0;
    const spec_t *spec = sys == 'G' ? GPS : sys == 'E' ? GAL : BDS;
    int prn = 0;
    memset(out, 0, sizeof *out);
    for (const spec_t *s = spec; s->field >= 0; s++) {
        uint32_t x = getu(&b, s->bits);
        if (s->field < FXE_N) out->raw[s->field] = x;
        else if (s->field == X_PRN) prn = (int)x;
        else if (s->field == X_IODE) out->iode = (uint16_t)x;
        else if (s->field == X_HEALTH) out->health = (uint8_t)x;
    }
    if (b.bad || prn == 0) return 0;
    out->slot = (uint8_t)fx_slot(sys, prn);
    return 1;
}

/* the field's (bits, signed, scale) for the satellite's system, as the Python spec scales it */
#define PI_ICD 3.1415926535898
double fx_eph_field(const fx_eph_t *e, int field) {
    char sys = fx_slot_sys(e->slot);
    const spec_t *spec = sys == 'G' ? GPS : sys == 'E' ? GAL : BDS;
    const spec_t *s = spec;
    while (s->field != field) s++;
    uint32_t x = e->raw[field];
    double v = s->sgn ? (double)(s->bits < 32 && x >> (s->bits - 1) ? (int64_t)x - ((int64_t)1 << s->bits)
                                                                      : (int64_t)(int32_t)x)
                      : (double)x;
    switch (field) {
    case FXE_TOE: return v * (sys == 'G' ? 16 : sys == 'E' ? 60 : 8);
    case FXE_SQRTA: return v * 0x1p-19;
    case FXE_E: return v * 0x1p-33;
    case FXE_DN: case FXE_IDOT: case FXE_OMEGADOT: return v * (0x1p-43 * PI_ICD);
    case FXE_M0: case FXE_OMEGA: case FXE_I0: case FXE_OMEGA0: return v * (0x1p-31 * PI_ICD);
    case FXE_CRS: case FXE_CRC: return v * (sys == 'C' ? 0x1p-6 : 0x1p-5);
    default: return v * (sys == 'C' ? 0x1p-31 : 0x1p-29);     /* cuc, cus, cic, cis */
    }
}
