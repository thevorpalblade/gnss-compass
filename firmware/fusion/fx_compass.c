/* The pipeline from raw bytes, aided when c->aid is set. */
#include "fx_compass.h"

#include <string.h>

void fx_compass_init(fx_compass_t *c, const fx_cfg_t *cfg, fx_solution_fn fn, void *ctx) {
    memset(c, 0, sizeof *c);
    fx_store_init(&c->store);
    fx_rx_init(&c->rx[0], &c->store);
    fx_rx_init(&c->rx[1], &c->store);
    fx_pair_init(&c->pair);
    fx_locks_init(&c->locks);
    c->dd_cfg = (fx_dd_cfg_t){10.0, 33.0};       /* Config.elev_mask_deg, cn0_mask */
    fx_solver_init(&c->solver, cfg);
    c->on_solution = fn;
    c->ctx = ctx;
}

void fx_compass_step(fx_compass_t *c, const fx_epoch_t *base, const fx_epoch_t *rover) {
    fx_slips_t slips;
    memset(&slips, 0, sizeof slips);
    fx_locks_update(&c->locks, 0, base, &slips);
    fx_locks_update(&c->locks, 1, rover, &slips);
    const fx_epoch_t *src = base->has_llh ? base : rover->has_llh ? rover : NULL;
    if (src) {
        memcpy(c->llh, src->llh, sizeof c->llh);
        c->has_llh = 1;
    }
    const fxd_t *dd = NULL;
    if (c->has_llh) {
        uint64_t want[3];
        for (int w = 0; w < 3; w++) want[w] = base->sats[w] & rover->sats[w];
        fx_geometry(&c->store, want, base->tow_ms, c->llh, &c->geom);
        fx_form_dd(base, rover, &c->geom, &c->dd_cfg, &slips, &c->dd);
        dd = &c->dd;
    }
    fx_solver_step(&c->solver, base->tow_ms, dd, c->aid, &c->sol);
    if (c->on_solution) c->on_solution(c->ctx, c, dd, &c->sol);
}

static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    fx_compass_step((fx_compass_t *)ctx, base, rover);
}

typedef struct {
    fx_compass_t *c;
    int role;
} feed_ctx_t;

static void got_epoch(void *ctx, const fx_epoch_t *ep) {
    feed_ctx_t *f = ctx;
    fx_pair_add(&f->c->pair, f->role, ep, paired, f->c);
}

void fx_compass_feed(fx_compass_t *c, int role, const uint8_t *data, int n) {
    feed_ctx_t f = {c, role};
    fx_rx_feed(&c->rx[role], data, n, got_epoch, &f);
}
