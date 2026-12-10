/* Linear clock mapping y = f(x) from recent pairs, and the PPS time base built on it. Pure logic. */
#ifndef FW_CLOCKFIT_H
#define FW_CLOCKFIT_H
#include <stdbool.h>
#include <stdint.h>

#define CF_N 16

typedef struct {
    int64_t x[CF_N], y[CF_N];
    int n, head, rejects;
    double nominal, slope, icpt;    /* y = y_ref + icpt + slope * (x - x_ref) */
    int64_t x_ref, y_ref;
    bool valid;
} cf_t;

void cf_reset(cf_t *cf, double nominal_slope);
bool cf_add(cf_t *cf, int64_t x, int64_t y, int64_t max_resid);   /* false: rejected as an outlier */
int64_t cf_map(const cf_t *cf, int64_t x);
double cf_residual(const cf_t *cf, int64_t x, int64_t y);

enum { TB_NONE = 0, TB_PICO = 1, TB_GPS = 2 };

typedef struct {
    cf_t fit;                   /* Pico us -> GPS us */
    uint64_t edge_us, last_label_us;
    bool have_edge;
    uint32_t pps_count;
    uint16_t jitter_us;
} tb_t;

void tb_reset(tb_t *tb);
void tb_edge(tb_t *tb, uint64_t pico_us);                          /* PPS rising edge */
void tb_label(tb_t *tb, int64_t gps_s, uint64_t now_us);           /* RMC for that second arrived */
int tb_state(const tb_t *tb, uint64_t now_us);
int64_t tb_time(const tb_t *tb, uint64_t pico_us, uint8_t *flags); /* GPS us, or Pico us + flag */
int64_t tb_full_gps_ms(const tb_t *tb, uint64_t now_us, uint32_t tow_ms);  /* -1 if no GPS time */

#endif
