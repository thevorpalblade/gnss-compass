/* compass.rtcm in C: RTCM3 CRC-24Q, MSM7 observations and broadcast ephemerides (GPS 1019, BeiDou 1042,
 * Galileo 1046) for the LC29H(AA) streams.
 *
 * Only what compass.epochs.form_dd can use is kept: Galileo, BeiDou and GPS satellites (QZSS messages still
 * count for epoch boundaries but carry no observations) and the signal codes of its PREFER list. Satellites
 * get a slot in the order compass sorts their names ("C01" < "E01" < "G01"). */
#ifndef FX_RTCM_H
#define FX_RTCM_H

#include <stdint.h>

#define FX_C 299792458.0
#define FX_WEEK_MS 604800000
#define FX_NSLOT 192            /* 'C' prn 1..64 -> 0..63, 'E' -> 64..127, 'G' -> 128..191 */
#define FX_NCODE 9              /* compass.epochs.PREFER: 1C 1X 2I 1P 5Q 5X 5I 5P 5D */
#define FX_MAXMSM 64            /* MSM cells */

extern const char fx_code_name[FX_NCODE][3];

static inline int fx_slot(char sys, int prn) {
    int base = sys == 'C' ? 0 : sys == 'E' ? 64 : sys == 'G' ? 128 : -1;
    return base < 0 || prn < 1 || prn > 64 ? -1 : base + prn - 1;
}
static inline char fx_slot_sys(int slot) { return slot < 64 ? 'C' : slot < 128 ? 'E' : 'G'; }
static inline int fx_slot_prn(int slot) { return slot % 64 + 1; }

uint32_t fx_crc24q(const uint8_t *p, int n);

typedef struct {                /* one signal: compass.rtcm.SigObs, cut to what form_dd needs */
    uint8_t slot, code;         /* code: index in PREFER */
    uint8_t half, has_cp;
    uint16_t lock, cnr;         /* cn0 = cnr / 16.0 dB-Hz */
    double cp;                  /* carrier phase, cycles */
} fx_obs_t;

typedef struct {
    int32_t tow_ms;             /* GPS time of week (BeiDou converted) */
    int multi;                  /* more MSM messages follow for this epoch */
    int n;
    uint64_t present[3];        /* slots with any decoded signal (also codes not kept): they replace the
                                   epoch's earlier signals of that satellite, as dict.update does */
    fx_obs_t obs[FX_MAXMSM];
} fx_msm_t;

/* frame: a whole RTCM3 frame (0xD3 .. CRC), CRC already checked. Returns 1 for an MSM7 message of G/E/J/C
 * (J with no observations), 0 otherwise (as decode_msm7 returns None). */
int fx_decode_msm7(const uint8_t *frame, int len, fx_msm_t *out);

/* Broadcast ephemeris as transmitted: the orbital fields raw (the bit pattern, signed or not as the message
 * defines it), scaled when used (fx_orbit.c). */
enum { FXE_TOE, FXE_SQRTA, FXE_E, FXE_DN, FXE_M0, FXE_OMEGA, FXE_CUS, FXE_CUC, FXE_CRS, FXE_CRC, FXE_I0,
       FXE_IDOT, FXE_CIS, FXE_CIC, FXE_OMEGA0, FXE_OMEGADOT, FXE_N };
typedef struct {
    uint8_t slot, health;
    uint16_t iode;
    uint32_t raw[FXE_N];
} fx_eph_t;

/* Returns 1 for a 1019/1042/1046 ephemeris with prn != 0 (decode_eph), 0 otherwise. */
int fx_decode_eph(const uint8_t *frame, int len, fx_eph_t *out);
/* The orbital field as compass.rtcm.Eph holds it (scaled, in its units). */
double fx_eph_field(const fx_eph_t *e, int field);

#endif
