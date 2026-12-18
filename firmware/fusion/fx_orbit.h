/* compass.orbits in C: broadcast-orbit satellite positions, an ephemeris store and the receiver -> satellite
 * geometry (unit vectors in ENU and elevations).
 *
 * The store is a fixed pool. EphStore keeps every ephemeris and picks the one whose toe is nearest; the pool,
 * when full, first drops ephemerides that can never be picked again (toe passed, not their satellite's
 * nearest at the latest epoch), so it gives the same picks as long as the current and upcoming ones fit. */
#ifndef FX_ORBIT_H
#define FX_ORBIT_H

#include "fx_rtcm.h"

#ifndef FX_EPH_SLOTS
#define FX_EPH_SLOTS 96
#endif

typedef struct {
    fx_eph_t e;
    uint32_t seq;                /* first insertion of its (toe, iode): ties go to the earlier, as dict order */
} fx_eph_slot_t;

typedef struct {
    int n;
    uint32_t next_seq;
    int has_now;
    double now_s;                /* GPS seconds of week of the latest geometry */
    fx_eph_slot_t slot[FX_EPH_SLOTS];
} fx_store_t;

typedef struct {                 /* one satellite's line of sight */
    double u[3];                 /* unit vector receiver -> satellite, ENU */
    double el_deg;
} fx_los_t;

void fx_store_init(fx_store_t *s);
void fx_store_add(fx_store_t *s, const fx_eph_t *e);
/* EphStore.get: nearest toe within 4 h, or NULL */
const fx_eph_t *fx_store_get(fx_store_t *s, int slot, double tow_s);

void fx_sat_ecef(const fx_eph_t *e, double tow_s, double out[3]);
void fx_llh_to_ecef(const double llh[3], double out[3]);
void fx_enu_matrix(double lat_deg, double lon_deg, double R[3][3]);

#define FX_MAXVIS 64             /* satellites with a line of sight in one epoch */
#define FX_NOLOS 0xFF

typedef struct {                 /* compass.orbits.geometry()'s dict: idx[slot] into los, or FX_NOLOS */
    uint8_t idx[FX_NSLOT];
    int n;
    fx_los_t los[FX_MAXVIS];
} fx_geom_t;

/* geometry(): a line of sight for each slot with want[slot / 64] bit set that has a usable ephemeris (G/E/C, not a
 * BeiDou GEO, GPS healthy) */
void fx_geometry(fx_store_t *s, const uint64_t want[3], int32_t tow_ms, const double llh[3], fx_geom_t *g);

#endif
