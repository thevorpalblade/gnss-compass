#include "clockfit.h"

#include <math.h>
#include <string.h>

#include "rawimu.h"

void cf_reset(cf_t *cf, double nominal_slope) {
    memset(cf, 0, sizeof *cf);
    cf->nominal = cf->slope = nominal_slope;
}

static void refit(cf_t *cf) {
    int oldest = (cf->head - cf->n + CF_N) % CF_N;
    cf->x_ref = cf->x[oldest];
    cf->y_ref = cf->y[oldest];
    double mx = 0, my = 0;
    for (int i = 0; i < cf->n; i++) {
        int k = (oldest + i) % CF_N;
        mx += (double)(cf->x[k] - cf->x_ref);
        my += (double)(cf->y[k] - cf->y_ref);
    }
    mx /= cf->n;
    my /= cf->n;
    double sxx = 0, sxy = 0;
    for (int i = 0; i < cf->n; i++) {
        int k = (oldest + i) % CF_N;
        double dx = (double)(cf->x[k] - cf->x_ref) - mx, dy = (double)(cf->y[k] - cf->y_ref) - my;
        sxx += dx * dx;
        sxy += dx * dy;
    }
    cf->slope = (cf->n >= 2 && sxx > 0) ? sxy / sxx : cf->nominal;
    cf->icpt = my - cf->slope * mx;
    cf->valid = true;
}

int64_t cf_map(const cf_t *cf, int64_t x) {
    return cf->y_ref + (int64_t)llround(cf->icpt + cf->slope * (double)(x - cf->x_ref));
}

double cf_residual(const cf_t *cf, int64_t x, int64_t y) { return (double)(y - cf_map(cf, x)); }

bool cf_add(cf_t *cf, int64_t x, int64_t y, int64_t max_resid) {
    if (cf->n >= 4 && fabs(cf_residual(cf, x, y)) > (double)max_resid) {
        if (++cf->rejects < 3) return false;
        double nominal = cf->nominal;   /* three in a row: the clock jumped, start over */
        cf_reset(cf, nominal);
    }
    cf->rejects = 0;
    cf->x[cf->head] = x;
    cf->y[cf->head] = y;
    cf->head = (cf->head + 1) % CF_N;
    if (cf->n < CF_N) cf->n++;
    refit(cf);
    return true;
}

void tb_reset(tb_t *tb) {
    memset(tb, 0, sizeof *tb);
    cf_reset(&tb->fit, 1.0);
}

void tb_edge(tb_t *tb, uint64_t pico_us) {
    tb->edge_us = pico_us;
    tb->have_edge = true;
}

void tb_label(tb_t *tb, int64_t gps_s, uint64_t now_us) {
    if (!tb->have_edge || now_us - tb->edge_us > 1000000ull) return;
    int64_t y = gps_s * 1000000LL;
    if (tb->fit.valid) {
        double r = fabs(cf_residual(&tb->fit, (int64_t)tb->edge_us, y));
        tb->jitter_us = r > 65535 ? 65535 : (uint16_t)r;
    }
    if (cf_add(&tb->fit, (int64_t)tb->edge_us, y, 200)) {
        tb->last_label_us = tb->edge_us;
        tb->pps_count++;
    }
    tb->have_edge = false;
}

int tb_state(const tb_t *tb, uint64_t now_us) {
    if (!tb->fit.valid) return TB_NONE;
    return now_us - tb->last_label_us < 3000000ull ? TB_GPS : TB_PICO;
}

int64_t tb_time(const tb_t *tb, uint64_t pico_us, uint8_t *flags) {
    if (!tb->fit.valid) {
        *flags = RAW_FLAG_PICO_TIME;
        return (int64_t)pico_us;
    }
    *flags = tb_state(tb, pico_us) == TB_GPS ? 0 : RAW_FLAG_PICO_TIME;
    return cf_map(&tb->fit, (int64_t)pico_us);
}

int64_t tb_full_gps_ms(const tb_t *tb, uint64_t now_us, uint32_t tow_ms) {
    if (!tb->fit.valid) return -1;
    const int64_t week = 604800000LL;
    int64_t now_ms = cf_map(&tb->fit, (int64_t)now_us) / 1000;
    int64_t t = (now_ms / week) * week + tow_ms;
    if (t - now_ms > week / 2) t -= week;
    if (now_ms - t > week / 2) t += week;
    return t;
}
