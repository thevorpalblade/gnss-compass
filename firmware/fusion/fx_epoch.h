/* compass.epochs in C: the lock monitor and form_dd (within-system double differences per frequency). */
#ifndef FX_EPOCH_H
#define FX_EPOCH_H

#include "fx_dd.h"
#include "fx_rx.h"


/* LockMonitor.last as an open-addressing hash of (role, slot, code) -> the previous lock-time indicator. Like the
 * Python's dict it never forgets. The 2 h recording filled 172 entries; a day sees every satellite in view, about
 * 100 per receiver with 2 codes each, about 400 entries, well below FX_LOCK_MAX. Past it a new key is not remembered
 * (its first drop is missed) and full counts the misses. */
#define FX_LOCK_BITS 10
#define FX_LOCK_MAX 896                         /* of 1 << FX_LOCK_BITS entries: probes stay short */

typedef struct {
    uint32_t e[1 << FX_LOCK_BITS];              /* (key + 1) << 16 | lock, 0 = empty */
    uint16_t n, full;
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
