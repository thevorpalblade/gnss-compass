/* The heading chain as the relay runs it: receiver bytes and IMU samples in, results out. Owns fx_compass (decode,
 * geometry, search, aided solver) and fx_fusion (filter), gives the solver the aid once the filter runs, and decides
 * what to publish by the Python service's rule (compass/service/app.py: on_epoch, publish_fused). Pure C: the host
 * tests (firmware/tests/test_chain.c) drive the same code core 1 runs. */
#ifndef FX_NODE_H
#define FX_NODE_H

#include <stdint.h>

#include "fx_compass.h"
#include "fx_fusion.h"

#define FXN_PUB_US 100000          /* the fused heading is published at 10 Hz of IMU time */

typedef struct {
    int starboard;                 /* the rover antenna is on the starboard side */
    double baseline_m, heading_offset_deg;
} fxn_mount_t;

enum { FXN_FIX = 1, FXN_HEADING = 2 };

typedef struct {
    uint8_t kind;                  /* FXN_FIX: once per epoch; FXN_HEADING: a heading to publish */
    uint8_t state;                 /* FIX: the solver's fx_state_t */
    uint8_t fused;                 /* HEADING: from the filter (1) or from the solver alone (0) */
    uint8_t accepted;              /* FIX: the filter took the fix */
    int32_t tow_ms;                /* FIX and solver HEADING: the epoch */
    float heading_deg, sigma_deg;  /* HEADING */
} fxn_out_t;

typedef void (*fxn_out_fn)(void *ctx, const fxn_out_t *o);

typedef struct fxn fxn_t;
typedef struct {
    fxn_t *n;
    int role;
} fxn_feed_t;                      /* the receiver callbacks' context */

struct fxn {
    fx_compass_t comp;
    fxu_t fu;
    fx_aid_t aid;
    fxn_out_fn out;
    void *ctx;
    int64_t last_tick;             /* the last 10 Hz tick of IMU time seen, or -1 */
    fxu_result_t last;             /* the filter's answer to the last epoch's fix */
    fxn_feed_t feed[2];
    uint32_t epochs, fed, published;
};

void fxn_init(fxn_t *n, const fxn_mount_t *m, fxn_out_fn out, void *ctx);
void fxn_imu(fxn_t *n, const fx_imu_t *s);                       /* GPS-timed samples only, in time order */
void fxn_speed(fxn_t *n, double mps);                            /* speed over ground, from the RMC */
void fxn_bytes(fxn_t *n, int role, const uint8_t *d, int len);   /* role 0 base, 1 rover */

#endif
