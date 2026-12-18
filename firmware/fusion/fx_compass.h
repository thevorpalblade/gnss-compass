/* The unaided heading pipeline in C, from the receivers' raw bytes: compass.io.live's loop (decoders, pairing)
 * around compass.solver.Solver.step (lock monitor, position, geometry, form_dd, the state machine). */
#ifndef FX_COMPASS_H
#define FX_COMPASS_H

#include "fx_epoch.h"
#include "fx_solver.h"

typedef struct fx_compass fx_compass_t;
/* every Solution, with the epoch's double differences (dd NULL for "no-position") */
typedef void (*fx_solution_fn)(void *ctx, const fx_compass_t *c, const fxd_t *dd, const fx_solution_t *sol);

struct fx_compass {
    fx_rx_t rx[2];                       /* base, rover */
    fx_pair_t pair;
    fx_store_t store;
    fx_locks_t locks;
    fx_dd_cfg_t dd_cfg;
    int has_llh;
    double llh[3];
    fx_geom_t geom;
    fxd_t dd;
    fx_solution_t sol;
    fx_solver_t solver;
    fx_solution_fn on_solution;
    void *ctx;
    const fx_aid_t *aid;                 /* the gyro aid (fxu_aid), or NULL: unaided */
};

void fx_compass_init(fx_compass_t *c, const fx_cfg_t *cfg, fx_solution_fn fn, void *ctx);
/* role 0 = base, 1 = rover */
void fx_compass_feed(fx_compass_t *c, int role, const uint8_t *data, int n);
/* Solver.step for one pair of epochs (fx_compass_feed calls it) */
void fx_compass_step(fx_compass_t *c, const fx_epoch_t *base, const fx_epoch_t *rover);

#endif
