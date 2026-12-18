/* compass.rtcm in C. Every value is computed with the same double operations as the Python, so the decoded
 * phases and ephemerides are bit for bit the same. */
#include "fx_rtcm.h"

#include <string.h>

const char fx_code_name[FX_NCODE][3] = {"1C", "1X", "2I", "1P", "5Q", "5X", "5I", "5P", "5D"};

#define RANGE_MS (FX_C * 1e-3)
#define L1 1575.42e6
#define L5 1176.45e6
#define B1 1561.098e6

/* CRC-24Q (polynomial 0x1864CFB), one table step per byte; the table is const so it stays in flash, not RAM */
static const uint32_t crc_table[256] = {
    0x000000, 0x864CFB, 0x8AD50D, 0x0C99F6, 0x93E6E1, 0x15AA1A, 0x1933EC, 0x9F7F17,
    0xA18139, 0x27CDC2, 0x2B5434, 0xAD18CF, 0x3267D8, 0xB42B23, 0xB8B2D5, 0x3EFE2E,
    0xC54E89, 0x430272, 0x4F9B84, 0xC9D77F, 0x56A868, 0xD0E493, 0xDC7D65, 0x5A319E,
    0x64CFB0, 0xE2834B, 0xEE1ABD, 0x685646, 0xF72951, 0x7165AA, 0x7DFC5C, 0xFBB0A7,
    0x0CD1E9, 0x8A9D12, 0x8604E4, 0x00481F, 0x9F3708, 0x197BF3, 0x15E205, 0x93AEFE,
    0xAD50D0, 0x2B1C2B, 0x2785DD, 0xA1C926, 0x3EB631, 0xB8FACA, 0xB4633C, 0x322FC7,
    0xC99F60, 0x4FD39B, 0x434A6D, 0xC50696, 0x5A7981, 0xDC357A, 0xD0AC8C, 0x56E077,
    0x681E59, 0xEE52A2, 0xE2CB54, 0x6487AF, 0xFBF8B8, 0x7DB443, 0x712DB5, 0xF7614E,
    0x19A3D2, 0x9FEF29, 0x9376DF, 0x153A24, 0x8A4533, 0x0C09C8, 0x00903E, 0x86DCC5,
    0xB822EB, 0x3E6E10, 0x32F7E6, 0xB4BB1D, 0x2BC40A, 0xAD88F1, 0xA11107, 0x275DFC,
    0xDCED5B, 0x5AA1A0, 0x563856, 0xD074AD, 0x4F0BBA, 0xC94741, 0xC5DEB7, 0x43924C,
    0x7D6C62, 0xFB2099, 0xF7B96F, 0x71F594, 0xEE8A83, 0x68C678, 0x645F8E, 0xE21375,
    0x15723B, 0x933EC0, 0x9FA736, 0x19EBCD, 0x8694DA, 0x00D821, 0x0C41D7, 0x8A0D2C,
    0xB4F302, 0x32BFF9, 0x3E260F, 0xB86AF4, 0x2715E3, 0xA15918, 0xADC0EE, 0x2B8C15,
    0xD03CB2, 0x567049, 0x5AE9BF, 0xDCA544, 0x43DA53, 0xC596A8, 0xC90F5E, 0x4F43A5,
    0x71BD8B, 0xF7F170, 0xFB6886, 0x7D247D, 0xE25B6A, 0x641791, 0x688E67, 0xEEC29C,
    0x3347A4, 0xB50B5F, 0xB992A9, 0x3FDE52, 0xA0A145, 0x26EDBE, 0x2A7448, 0xAC38B3,
    0x92C69D, 0x148A66, 0x181390, 0x9E5F6B, 0x01207C, 0x876C87, 0x8BF571, 0x0DB98A,
    0xF6092D, 0x7045D6, 0x7CDC20, 0xFA90DB, 0x65EFCC, 0xE3A337, 0xEF3AC1, 0x69763A,
    0x578814, 0xD1C4EF, 0xDD5D19, 0x5B11E2, 0xC46EF5, 0x42220E, 0x4EBBF8, 0xC8F703,
    0x3F964D, 0xB9DAB6, 0xB54340, 0x330FBB, 0xAC70AC, 0x2A3C57, 0x26A5A1, 0xA0E95A,
    0x9E1774, 0x185B8F, 0x14C279, 0x928E82, 0x0DF195, 0x8BBD6E, 0x872498, 0x016863,
    0xFAD8C4, 0x7C943F, 0x700DC9, 0xF64132, 0x693E25, 0xEF72DE, 0xE3EB28, 0x65A7D3,
    0x5B59FD, 0xDD1506, 0xD18CF0, 0x57C00B, 0xC8BF1C, 0x4EF3E7, 0x426A11, 0xC426EA,
    0x2AE476, 0xACA88D, 0xA0317B, 0x267D80, 0xB90297, 0x3F4E6C, 0x33D79A, 0xB59B61,
    0x8B654F, 0x0D29B4, 0x01B042, 0x87FCB9, 0x1883AE, 0x9ECF55, 0x9256A3, 0x141A58,
    0xEFAAFF, 0x69E604, 0x657FF2, 0xE33309, 0x7C4C1E, 0xFA00E5, 0xF69913, 0x70D5E8,
    0x4E2BC6, 0xC8673D, 0xC4FECB, 0x42B230, 0xDDCD27, 0x5B81DC, 0x57182A, 0xD154D1,
    0x26359F, 0xA07964, 0xACE092, 0x2AAC69, 0xB5D37E, 0x339F85, 0x3F0673, 0xB94A88,
    0x87B4A6, 0x01F85D, 0x0D61AB, 0x8B2D50, 0x145247, 0x921EBC, 0x9E874A, 0x18CBB1,
    0xE37B16, 0x6537ED, 0x69AE1B, 0xEFE2E0, 0x709DF7, 0xF6D10C, 0xFA48FA, 0x7C0401,
    0x42FA2F, 0xC4B6D4, 0xC82F22, 0x4E63D9, 0xD11CCE, 0x575035, 0x5BC9C3, 0xDD8538
};

uint32_t fx_crc24q(const uint8_t *p, int n) {
    uint32_t crc = 0;
    for (int i = 0; i < n; i++) crc = ((crc << 8) & 0xFFFFFF) ^ crc_table[(crc >> 16) ^ p[i]];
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
