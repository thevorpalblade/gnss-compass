/* LSM6DSO (FIFO + timestamps), LIS3MDL, LPS22DF over I2C1. */
#ifndef FW_IMU_H
#define FW_IMU_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t xg, mag, baro;   /* addresses in use, 0 = not found */
    int64_t ts_ticks;        /* unwrapped LSM6DSO timestamp of the current FIFO batch */
    uint32_t ts_last;
    bool have_g, have_a;
    int16_t g[3], a[3];
} imu_t;

typedef struct {
    int64_t ticks;           /* LSM6DSO timestamp, 25 us nominal */
    int16_t g[3], a[3];
} imu_sample_t;

bool imu_start(imu_t *s);                                   /* all three found and configured */
int imu_read_fifo(imu_t *s, imu_sample_t *out, int max);     /* -1 on bus error */
bool imu_read_chip_time(imu_t *s, int64_t *ticks);           /* current timestamp counter, unwrapped */
int imu_read_mag(imu_t *s, int16_t m[3]);                    /* 1 new, 0 none, -1 error */
int imu_read_baro(imu_t *s, uint32_t *p, int16_t *t);        /* 1 new, 0 none, -1 error */

#endif
