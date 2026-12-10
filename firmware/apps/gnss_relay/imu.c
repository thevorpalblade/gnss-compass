#include "imu.h"

#include <string.h>

#include "i2c_bus.h"
#include "pico/stdlib.h"

/* LSM6DSO */
#define XG_WHO 0x0F
#define XG_ID 0x6C
#define FIFO_CTRL3 0x09
#define FIFO_CTRL4 0x0A
#define CTRL1_XL 0x10
#define CTRL2_G 0x11
#define CTRL3_C 0x12
#define CTRL10_C 0x19
#define FIFO_STATUS1 0x3A
#define TIMESTAMP0 0x40
#define FIFO_TAG 0x78
/* LIS3MDL */
#define M_ID 0x3D
#define M_CTRL1 0x20
#define M_CTRL2 0x21
#define M_CTRL3 0x22
#define M_CTRL4 0x23
#define M_CTRL5 0x24
#define M_STATUS 0x27
#define M_OUT 0x28
/* LPS22DF */
#define P_ID 0xB4
#define P_CTRL1 0x10
#define P_CTRL2 0x11
#define P_CTRL3 0x12
#define P_STATUS 0x27
#define P_OUT 0x28

static uint8_t find(uint8_t a1, uint8_t a2, uint8_t id) {
    uint8_t v;
    if (i2cb_read(a1, 0x0F, &v, 1) && v == id) return a1;
    if (i2cb_read(a2, 0x0F, &v, 1) && v == id) return a2;
    return 0;
}

static bool w(uint8_t a, uint8_t r, uint8_t v) { return i2cb_write(a, r, v); }

static void unwrap(imu_t *s, uint32_t raw) {
    s->ts_ticks += (int64_t)(uint32_t)(raw - s->ts_last);
    s->ts_last = raw;
}

bool imu_start(imu_t *s) {
    memset(s, 0, sizeof *s);
    s->xg = find(0x6B, 0x6A, XG_ID);
    s->mag = find(0x1E, 0x1C, M_ID);
    s->baro = find(0x5D, 0x5C, P_ID);
    if (!s->xg || !s->mag || !s->baro) return false;
    bool ok = w(s->xg, CTRL3_C, 0x01);                 /* software reset */
    sleep_ms(2);
    ok = ok && w(s->xg, CTRL3_C, 0x44)                 /* BDU, auto-increment */
         && w(s->xg, CTRL1_XL, 0x48)                   /* 104 Hz, +-4 g */
         && w(s->xg, CTRL2_G, 0x44)                    /* 104 Hz, 500 dps */
         && w(s->xg, CTRL10_C, 0x20)                   /* timestamp counter on */
         && w(s->xg, FIFO_CTRL3, 0x44)                 /* batch gyro and accel at 104 Hz */
         && w(s->xg, FIFO_CTRL4, 0x46);                /* timestamp every batch, continuous mode */
    ok = ok && w(s->mag, M_CTRL2, 0x04);               /* soft reset */
    sleep_ms(2);
    ok = ok && w(s->mag, M_CTRL1, 0x78)                /* ultra-high-performance XY, 40 Hz */
         && w(s->mag, M_CTRL2, 0x00)                   /* +-4 gauss */
         && w(s->mag, M_CTRL4, 0x0C)                   /* ultra-high-performance Z */
         && w(s->mag, M_CTRL5, 0x40)                   /* BDU */
         && w(s->mag, M_CTRL3, 0x00);                  /* continuous */
    ok = ok && w(s->baro, P_CTRL2, 0x04);              /* software reset */
    sleep_ms(2);
    ok = ok && w(s->baro, P_CTRL2, 0x08)               /* BDU */
         && w(s->baro, P_CTRL3, 0x01)                  /* IF_ADD_INC: multi-byte reads auto-increment */
         && w(s->baro, P_CTRL1, 0x18);                 /* 10 Hz */
    uint8_t t[4];
    if (ok && i2cb_read(s->xg, TIMESTAMP0, t, 4)) s->ts_last = (uint32_t)t[0] | t[1] << 8 | t[2] << 16 | (uint32_t)t[3] << 24;
    return ok;
}

int imu_read_fifo(imu_t *s, imu_sample_t *out, int max) {
    uint8_t st[2];
    if (!i2cb_read(s->xg, FIFO_STATUS1, st, 2)) return -1;
    int words = st[0] | (st[1] & 0x03) << 8, n = 0;
    while (words-- > 0 && n < max) {
        uint8_t wd[7];
        if (!i2cb_read(s->xg, FIFO_TAG, wd, 7)) return -1;
        int tag = wd[0] >> 3;
        if (tag == 0x04) {
            unwrap(s, (uint32_t)wd[1] | wd[2] << 8 | wd[3] << 16 | (uint32_t)wd[4] << 24);
        } else if (tag == 0x01 || tag == 0x02) {
            int16_t *v = tag == 0x01 ? s->g : s->a;
            for (int i = 0; i < 3; i++) v[i] = (int16_t)(wd[1 + 2 * i] | wd[2 + 2 * i] << 8);
            if (tag == 0x01) s->have_g = true; else s->have_a = true;
            if (s->have_g && s->have_a) {
                out[n].ticks = s->ts_ticks;
                memcpy(out[n].g, s->g, sizeof s->g);
                memcpy(out[n].a, s->a, sizeof s->a);
                n++;
                s->have_g = s->have_a = false;
            }
        }
    }
    return n;
}

bool imu_read_chip_time(imu_t *s, int64_t *ticks) {
    uint8_t t[4];
    if (!i2cb_read(s->xg, TIMESTAMP0, t, 4)) return false;
    uint32_t raw = (uint32_t)t[0] | t[1] << 8 | t[2] << 16 | (uint32_t)t[3] << 24;
    *ticks = s->ts_ticks + (int64_t)(uint32_t)(raw - s->ts_last);
    return true;
}

int imu_read_mag(imu_t *s, int16_t m[3]) {
    uint8_t st, d[6];
    if (!i2cb_read(s->mag, M_STATUS, &st, 1)) return -1;
    if (!(st & 0x08)) return 0;
    if (!i2cb_read(s->mag, M_OUT | 0x80, d, 6)) return -1;   /* MSB of sub-address: auto-increment */
    for (int i = 0; i < 3; i++) m[i] = (int16_t)(d[2 * i] | d[2 * i + 1] << 8);
    return 1;
}

int imu_read_baro(imu_t *s, uint32_t *p, int16_t *t) {
    uint8_t st, d[5];
    if (!i2cb_read(s->baro, P_STATUS, &st, 1)) return -1;
    if (!(st & 0x01)) return 0;
    if (!i2cb_read(s->baro, P_OUT, d, 5)) return -1;
    *p = (uint32_t)d[0] | d[1] << 8 | (uint32_t)d[2] << 16;
    *t = (int16_t)(d[3] | d[4] << 8);
    return 1;
}
