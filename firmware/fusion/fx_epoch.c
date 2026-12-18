/* compass.epochs in C. */
#include "fx_epoch.h"

#include <string.h>

void fx_locks_init(fx_locks_t *l) { memset(l, 0, sizeof *l); }

void fx_locks_update(fx_locks_t *l, int role, const fx_epoch_t *ep, fx_slips_t *slips) {
    for (int i = 0; i < ep->n; i++) {
        const fx_obs_t *o = &ep->obs[i];
        uint32_t key = ((uint32_t)role * FX_NSLOT + o->slot) * FX_NCODE + o->code + 1;
        uint32_t h = (key * 2654435761u) >> (32 - FX_LOCK_BITS);     /* Fibonacci hashing */
        while (l->e[h] && l->e[h] >> 16 != key) h = (h + 1) & ((1u << FX_LOCK_BITS) - 1);
        if (l->e[h]) {
            if (o->lock < (uint16_t)l->e[h]) slips->code[o->slot] |= (uint16_t)(1u << o->code);
        } else if (l->n == FX_LOCK_MAX) {
            l->full++;
            continue;
        } else {
            l->n++;
        }
        l->e[h] = key << 16 | o->lock;
    }
}

static const fx_obs_t *find(const fx_epoch_t *ep, int slot, int code) {
    for (int i = 0; i < ep->n; i++)
        if (ep->obs[i].slot == slot && ep->obs[i].code == code) return &ep->obs[i];
    return NULL;
}

typedef struct {                                /* a group member: compass's (sat, code, sd, e, el) */
    uint8_t slot, code, g;                      /* g: its (system, frequency) group */
    double sd;
} member_t;

#define MAXG 8                                  /* (system, frequency) groups */

void fx_form_dd(const fx_epoch_t *base, const fx_epoch_t *rover, const fx_geom_t *geom, const fx_dd_cfg_t *cfg,
                const fx_slips_t *slips, fxd_t *out) {
#define LOS(slot) (&geom->los[geom->idx[slot]])
    static member_t mem[FX_MAXOBS];             /* every group's members, each group in insertion order */
    char gsys[MAXG];
    double gf[MAXG];
    int gn[MAXG], ng = 0, nm = 0;
    out->tow_ms = base->tow_ms;
    out->n = 0;
    /* sorted(base & rover & geom): the slot order is the name order */
    for (int slot = 0; slot < FX_NSLOT; slot++) {
        int w = slot / 64, bit = slot % 64;
        if (!(base->sats[w] >> bit & 1) || !(rover->sats[w] >> bit & 1) ||
            geom->idx[slot] == FX_NOLOS)
            continue;
        if (LOS(slot)->el_deg < cfg->elev_mask_deg) continue;
        double chosen_f[FX_NCODE];
        int nch = 0;
        for (int code = 0; code < FX_NCODE; code++) {
            const fx_obs_t *a = find(base, slot, code), *b = find(rover, slot, code);
            if (!a || !b || !a->has_cp || !b->has_cp || a->half || b->half) continue;
            if ((a->cnr < b->cnr ? a->cnr : b->cnr) / 16.0 < cfg->cn0_mask) continue;
            char band = fx_code_name[code][0];
            double f = band == '5' ? FX_L5_HZ : band == '2' ? 1561.098e6 : 1575.42e6;
            int dup = 0;
            for (int i = 0; i < nch; i++) dup |= chosen_f[i] == f;
            if (dup) continue;
            chosen_f[nch++] = f;
            char sys = fx_slot_sys(slot);
            int g;
            for (g = 0; g < ng; g++)
                if (gsys[g] == sys && gf[g] == f) break;
            if (g == ng) {
                if (ng == MAXG) continue;
                gsys[g] = sys, gf[g] = f, gn[g] = 0, ng++;
            }
            if (nm < FX_MAXOBS) {
                mem[nm++] = (member_t){(uint8_t)slot, (uint8_t)code, (uint8_t)g, b->cp - a->cp};
                gn[g]++;
            }
        }
    }
    for (int g = 0; g < ng; g++) {
        if (gn[g] < 2) continue;
        int any_clean = 0, ref = -1;
        for (int i = 0; i < nm; i++)
            if (mem[i].g == g) any_clean |= !(slips->code[mem[i].slot] >> mem[i].code & 1);
        for (int i = 0; i < nm; i++) {                    /* max elevation, the first of equals */
            const member_t *m = &mem[i];
            if (m->g != g || (any_clean && (slips->code[m->slot] >> m->code & 1))) continue;
            if (ref < 0 || LOS(m->slot)->el_deg > LOS(mem[ref].slot)->el_deg) ref = i;
        }
        const member_t *r = &mem[ref];
        int r_slip = slips->code[r->slot] >> r->code & 1;
        for (int i = 0; i < nm; i++) {
            const member_t *m = &mem[i];
            if (m->g != g || m->slot == r->slot || out->n == FXS_MAXDD) continue;
            int k = out->n++;
            out->sat[k] = (fx_sat_t){gsys[g], (uint8_t)fx_slot_prn(m->slot)};
            out->ref[k] = (fx_sat_t){gsys[g], (uint8_t)fx_slot_prn(r->slot)};
            out->freq[k] = gf[g];
            out->lam[k] = FX_C / gf[g];
            for (int j = 0; j < 3; j++) out->u[k][j] = -(LOS(m->slot)->u[j] - LOS(r->slot)->u[j]);
            out->phi[k] = m->sd - r->sd;
            out->el[k] = LOS(m->slot)->el_deg;
            out->slip[k] = (uint8_t)((slips->code[m->slot] >> m->code & 1) | r_slip);
        }
    }
}
#undef LOS
