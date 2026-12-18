/* compass.epochs in C: the lock monitor and form_dd (within-system double differences per frequency). */
#ifndef FX_EPOCH_H
#define FX_EPOCH_H

#include "fx_dd.h"
#include "fx_rx.h"

#define FX_LOCK_NONE 0xFFFF

typedef struct {
    uint16_t last[2][FX_NSLOT][FX_NCODE];       /* role, slot, code: the previous lock-time indicator */
} fx_locks_t;

typedef struct {                                /* the slipped set: (sat, code) bits */
    uint16_t code[FX_NSLOT];
} fx_slips_t;

void fx_locks_init(fx_locks_t *l);
/* LockMonitor.update: adds to slips each (sat, code) whose lock-time indicator went down */
void fx_locks_update(fx_locks_t *l, int role, const fx_epoch_t *ep, fx_slips_t *slips);

typedef struct {
    double elev_mask_deg, cn0_mask;
} fx_dd_cfg_t;

void fx_form_dd(const fx_epoch_t *base, const fx_epoch_t *rover, const fx_geom_t *geom, const fx_dd_cfg_t *cfg,
                const fx_slips_t *slips, fxd_t *out);

#endif
