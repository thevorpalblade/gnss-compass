/* compass.orbits in C, with the Python's operations in its order (pow where it writes **), so on the host the
 * positions are bit for bit the same up to numpy's own sums in the line of sight. */
#include "fx_orbit.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define WGS84_A 6378137.0
#define WGS84_F (1 / 298.257223563)
#define HALF_WEEK 302400.0
#define MAX_AGE_S (4 * 3600)
#define DEG2RAD (3.141592653589793 / 180.0)
#define RAD2DEG (180.0 / 3.141592653589793)

static double pymod(double x, double w) {            /* Python's float %: the sign of w */
    double m = fmod(x, w);
    if (m != 0.0) {
        if ((w < 0) != (m < 0)) m += w;
    } else {
        m = copysign(0.0, w);
    }
    return m;
}
static double wrap(double dt) { return pymod(dt + HALF_WEEK, 2 * HALF_WEEK) - HALF_WEEK; }
static double sys_time(int slot, double tow_s) { return fx_slot_sys(slot) == 'C' ? tow_s - 14.0 : tow_s; }

void fx_store_init(fx_store_t *s) { memset(s, 0, sizeof *s); }

void fx_store_add(fx_store_t *s, const fx_eph_t *e) {
    int toe = (int)fx_eph_field(e, FXE_TOE);
    for (int i = 0; i < s->n; i++) {
        fx_eph_t *o = &s->slot[i].e;
        if (o->slot == e->slot && o->iode == e->iode && (int)fx_eph_field(o, FXE_TOE) == toe) {
            *o = *e;                                   /* same key: replaced in place, keeps its order */
            return;
        }
    }
    int k = s->n;
    if (k == FX_EPH_SLOTS) {
        /* Full. An ephemeris whose toe has passed and that is not its satellite's nearest can never be the
         * nearest again (time only moves on), so the oldest of those goes; if there is none, the furthest in
         * time. */
        double now = s->has_now ? s->now_s : fx_eph_field(e, FXE_TOE), oldest = 0, worst = -1;
        int obsolete = -1, furthest = 0;
        for (int i = 0; i < s->n; i++) {
            const fx_eph_t *o = &s->slot[i].e;
            double age = wrap((s->has_now ? sys_time(o->slot, now) : now) - fx_eph_field(o, FXE_TOE));
            if (fabs(age) > worst) worst = fabs(age), furthest = i;
            if (age > 0 && age > oldest && fx_store_get(s, o->slot, now) != o) oldest = age, obsolete = i;
        }
        k = obsolete >= 0 ? obsolete : furthest;
    } else {
        s->n++;
    }
    s->slot[k].e = *e;
    s->slot[k].seq = s->next_seq++;
}

const fx_eph_t *fx_store_get(fx_store_t *s, int slot, double tow_s) {
    const fx_eph_slot_t *best = NULL;
    double bd = 0;
    for (int i = 0; i < s->n; i++) {
        const fx_eph_slot_t *c = &s->slot[i];
        if (c->e.slot != slot) continue;
        double d = fabs(wrap(sys_time(slot, tow_s) - fx_eph_field(&c->e, FXE_TOE)));
        if (d <= MAX_AGE_S && (!best || d < bd || (d == bd && c->seq < best->seq))) best = c, bd = d;
    }
    return best ? &best->e : NULL;
}

void fx_sat_ecef(const fx_eph_t *e, double tow_s, double out[3]) {
    char sys = fx_slot_sys(e->slot);
    double mu = sys == 'G' ? 3.986005e14 : 3.986004418e14;
    double omge = sys == 'C' ? 7.292115e-5 : 7.2921151467e-5;
    double toe = fx_eph_field(e, FXE_TOE), ecc = fx_eph_field(e, FXE_E), sqrta = fx_eph_field(e, FXE_SQRTA);
    double A = pow(sqrta, 2);
    double tk = wrap(sys_time(e->slot, tow_s) - toe);
    double n = sqrt(mu / pow(A, 3)) + fx_eph_field(e, FXE_DN);
    double M = fx_eph_field(e, FXE_M0) + n * tk;
    double E = M;
    for (int i = 0; i < 30; i++) {
        double dE = (M - E + ecc * sin(E)) / (1 - ecc * cos(E));
        E += dE;
        if (fabs(dE) < 1e-13) break;
    }
    double v = atan2(sqrt(1 - pow(ecc, 2)) * sin(E), cos(E) - ecc);
    double phi = v + fx_eph_field(e, FXE_OMEGA);
    double s2 = sin(2 * phi), c2 = cos(2 * phi);
    double u = phi + fx_eph_field(e, FXE_CUS) * s2 + fx_eph_field(e, FXE_CUC) * c2;
    double r = A * (1 - ecc * cos(E)) + fx_eph_field(e, FXE_CRS) * s2 + fx_eph_field(e, FXE_CRC) * c2;
    double i = fx_eph_field(e, FXE_I0) + fx_eph_field(e, FXE_IDOT) * tk + fx_eph_field(e, FXE_CIS) * s2 +
               fx_eph_field(e, FXE_CIC) * c2;
    double x = r * cos(u), y = r * sin(u);
    double W = fx_eph_field(e, FXE_OMEGA0) + (fx_eph_field(e, FXE_OMEGADOT) - omge) * tk - omge * toe;
    out[0] = x * cos(W) - y * cos(i) * sin(W);
    out[1] = x * sin(W) + y * cos(i) * cos(W);
    out[2] = y * sin(i);
}

void fx_llh_to_ecef(const double llh[3], double out[3]) {
    double la = llh[0] * DEG2RAD, lo = llh[1] * DEG2RAD;
    double e2 = WGS84_F * (2 - WGS84_F);
    double N = WGS84_A / sqrt(1 - e2 * pow(sin(la), 2));
    out[0] = (N + llh[2]) * cos(la) * cos(lo);
    out[1] = (N + llh[2]) * cos(la) * sin(lo);
    out[2] = (N * (1 - e2) + llh[2]) * sin(la);
}

void fx_enu_matrix(double lat_deg, double lon_deg, double R[3][3]) {
    double la = lat_deg * DEG2RAD, lo = lon_deg * DEG2RAD;
    double r[3][3] = {{-sin(lo), cos(lo), 0.0},
                      {-sin(la) * cos(lo), -sin(la) * sin(lo), cos(la)},
                      {cos(la) * cos(lo), cos(la) * sin(lo), sin(la)}};
    memcpy(R, r, sizeof r);
}

void fx_geometry(fx_store_t *s, const uint64_t want[3], int32_t tow_ms, const double llh[3], fx_geom_t *g) {
    double rx[3], R[3][3], t = tow_ms / 1000.0;
    fx_llh_to_ecef(llh, rx);
    fx_enu_matrix(llh[0], llh[1], R);
    s->has_now = 1;
    s->now_s = t;
    g->n = 0;
    for (int slot = 0; slot < FX_NSLOT; slot++) {
        g->idx[slot] = FX_NOLOS;
        if (!(want[slot / 64] >> (slot % 64) & 1) || g->n == FX_MAXVIS) continue;
        int prn = fx_slot_prn(slot);
        if (fx_slot_sys(slot) == 'C' && (prn <= 5 || prn >= 59)) continue;     /* BeiDou GEO */
        const fx_eph_t *e = fx_store_get(s, slot, t);
        if (!e || (fx_slot_sys(slot) == 'G' && e->health)) continue;
        double p[3], d[3];
        fx_sat_ecef(e, t, p);
        for (int k = 0; k < 3; k++) d[k] = p[k] - rx[k];
        double norm = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        for (int k = 0; k < 3; k++) d[k] /= norm;
        fx_los_t *l = &g->los[g->n];
        for (int k = 0; k < 3; k++) l->u[k] = R[k][0] * d[0] + R[k][1] * d[1] + R[k][2] * d[2];
        l->el_deg = asin(fmax(-1.0, fmin(1.0, l->u[2]))) * RAD2DEG;
        g->idx[slot] = (uint8_t)g->n++;
    }
}
