#ifndef FW_IMU_APP_H
#define FW_IMU_APP_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ring.h"

void imu_app_init(void);
void imu_app_poll(uint64_t now_us);
void imu_app_on_rmc(const char *rmc, uint64_t now_us);
bool imu_app_command(const char *line, char *out, size_t cap);   /* true if handled */
void imu_app_mount(bool *starboard, double *baseline_m, double *offset_deg);   /* the saved antenna mount */
ring_t *imu_app_ring_raw(void);
ring_t *imu_app_ring_sk(void);

#endif
