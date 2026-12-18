#include "fx_node.h"

#include <string.h>

static void emit(fxn_t *n, const fxn_out_t *o) {
    if (o->kind == FXN_HEADING) n->published++;
    if (n->out) n->out(n->ctx, o);
}

/* One paired epoch: the solver (aided once the filter runs, as Fusion.aid), the filter, then on_epoch's rule. */
static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    fxn_t *n = ctx;
    n->comp.aid = fxu_has_aid(&n->fu) ? &n->aid : NULL;
    fx_compass_step(&n->comp, base, rover);
    const fx_solution_t *sol = &n->comp.sol;
    n->last = fxu_on_solution(&n->fu, sol);
    n->epochs++;
    int accepted = n->last.used && n->last.r.accepted;
    n->fed += accepted;
    fxn_out_t o = {.kind = FXN_FIX, .state = (uint8_t)sol->state, .accepted = (uint8_t)accepted,
                   .tow_ms = sol->tow_ms};
    emit(n, &o);
    /* the solver's own heading while there is no fused one, unless the filter gated it or it is unconfirmed */
    int gated = n->last.used && !n->last.r.accepted && n->last.r.reason == FXF_GATE;
    int held = gated || fx_has_flag(sol->flags, "unconfirmed");
    double h, sg;
    if (sol->state == FX_TRACK && sol->has_fix && !fxu_heading(&n->fu, &h, &sg) && !held) {
        fxn_out_t p = {.kind = FXN_HEADING, .fused = 0, .tow_ms = sol->tow_ms,
                       .heading_deg = (float)sol->heading_deg, .sigma_deg = (float)sol->sigma_heading_deg};
        emit(n, &p);
    }
}

static void got_epoch(void *ctx, const fx_epoch_t *ep) {
    fxn_feed_t *f = ctx;
    fx_pair_add(&f->n->comp.pair, f->role, ep, paired, f->n);
}

void fxn_init(fxn_t *n, const fxn_mount_t *m, fxn_out_fn out, void *ctx) {
    memset(n, 0, sizeof *n);
    fx_cfg_t cfg;
    fx_cfg_default(&cfg);
    cfg.rover_side = m->starboard ? FX_MOUNT_STARBOARD : FX_MOUNT_PORT;
    cfg.heading_offset_deg = m->heading_offset_deg;
    cfg.baseline_m = m->baseline_m;
    fx_compass_init(&n->comp, &cfg, NULL, NULL);
    fxf_params_t p;
    fxf_params_default(&p);
    fxu_init(&n->fu, m->starboard, m->heading_offset_deg, 2.0, &p);
    fxu_aid(&n->fu, &n->aid);
    n->out = out;
    n->ctx = ctx;
    n->last_tick = -1;
    for (int r = 0; r < 2; r++) n->feed[r] = (fxn_feed_t){n, r};
}

void fxn_imu(fxn_t *n, const fx_imu_t *s) {
    fxu_imu(&n->fu, s);
    int64_t tick = s->t_us / FXN_PUB_US;          /* publish_fused, at 10 Hz of IMU time */
    if (tick == n->last_tick) return;
    n->last_tick = tick;
    double h, sg;
    if (fxu_heading(&n->fu, &h, &sg)) {
        fxn_out_t o = {.kind = FXN_HEADING, .fused = 1, .heading_deg = (float)h, .sigma_deg = (float)sg};
        emit(n, &o);
    }
}

void fxn_speed(fxn_t *n, double mps) { fxu_set_speed(&n->fu, mps); }

void fxn_bytes(fxn_t *n, int role, const uint8_t *d, int len) {
    fx_rx_feed(&n->comp.rx[role], d, len, got_epoch, &n->feed[role]);
}
