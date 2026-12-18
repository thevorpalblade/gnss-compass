/* compass.receiver.ReceiverDecoder and compass.io.Pairer in C: one receiver's bytes -> epochs of MSM7 signals
 * with the latest NMEA position, ephemerides into a store; base and rover epochs paired by time. */
#ifndef FX_RX_H
#define FX_RX_H

#include "fx_orbit.h"

#ifndef FX_MAXOBS
#define FX_MAXOBS 96                /* signals per epoch (the recordings: at most 69) */
#endif
#define FXR_KEEP 1100               /* bytes carried between feeds. ReceiverDecoder keeps 2048, but an item not
                                       complete yet starts within the last 1029 bytes (the longest frame), so
                                       anything before cannot become one: the same items either way */
#define FXR_PIECE 512               /* a feed is scanned in pieces of at most this */
#ifndef FXP_CAP
#define FXP_CAP 2                   /* epochs waiting for their partner, per receiver */
#endif

typedef struct {                    /* compass.receiver.ReceiverEpoch */
    int32_t tow_ms;
    int has_llh;
    double llh[3];                  /* lat deg, lon deg, ellipsoidal height m */
    uint64_t sats[3];               /* slots with any signal (the keys of ReceiverEpoch.sats) */
    int n;
    fx_obs_t obs[FX_MAXOBS];
} fx_epoch_t;

typedef void (*fx_epoch_fn)(void *ctx, const fx_epoch_t *ep);

typedef struct {
    fx_store_t *store;              /* ephemerides go here (may be NULL) */
    int time_ok, has_llh, has_cur;
    int cur_done;                   /* cur is complete: passed on when the feed ends (feed() returns its epochs
                                       after the whole chunk, so an ephemeris later in it is already stored) or
                                       when the next epoch starts, whichever is first */
    double llh[3];
    int n;
    uint8_t buf[FXR_KEEP + FXR_PIECE];
    fx_epoch_t cur;
} fx_rx_t;

void fx_rx_init(fx_rx_t *r, fx_store_t *store);
/* ReceiverDecoder.feed: every epoch completed by these bytes goes to fn, in order, after the bytes are decoded
 * (if one feed completes two epochs, the first goes when the second starts) */
void fx_rx_feed(fx_rx_t *r, const uint8_t *data, int n, fx_epoch_fn fn, void *ctx);
/* Python's float() / int() on an NMEA field, strictly: an optional sign, digits, at most one '.' (allow_dot). Equal to
 * strtod bit for bit up to 15 significant digits and 22 decimals (NMEA has at most 12 digits), without it: strtod
 * allocates and keeps state, which core 1 must not. */
int fx_parse_num(const char *s, int len, int allow_dot, double *v);

typedef void (*fx_pair_fn)(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover);

typedef struct {                    /* compass.io.Pairer, with at most FXP_CAP waiting per receiver */
    int32_t max_age_ms, latest;
    int n[2];
    fx_epoch_t pending[2][FXP_CAP];
} fx_pair_t;

void fx_pair_init(fx_pair_t *p);
/* role 0 = base, 1 = rover */
void fx_pair_add(fx_pair_t *p, int role, const fx_epoch_t *ep, fx_pair_fn fn, void *ctx);

#endif
