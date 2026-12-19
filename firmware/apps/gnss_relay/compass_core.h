/* The heading chain (firmware/fusion/fx_node) on core 1. Core 1 reads the two receiver rings with its own cursors and
 * takes IMU samples and speed from core 0 through a queue; its results come back through a second queue, and core 0
 * turns them into SignalK lines. Core 1 formats nothing and calls no libc that keeps global state. */
#ifndef FW_COMPASS_CORE_H
#define FW_COMPASS_CORE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fx_node.h"
#include "ring.h"

void cc_start(ring_t *base, ring_t *rover, const fxn_mount_t *m);  /* core 0, once */
void cc_mount(const fxn_mount_t *m);           /* core 0: a new antenna mount; core 1 restarts its chain with it */
void cc_watch(uint32_t now_ms);                /* core 0, every loop: restarts core 1 if it stopped looping */
void cc_imu(int64_t t_us, const float g[3], const float a[3]);     /* core 0: a GPS-timed sample; never blocks */
void cc_speed(double mps);                                         /* core 0: speed over ground */
bool cc_pop(fxn_out_t *o);                                         /* core 0: the next result, if any */
void cc_status(char *out, size_t cap);                             /* core 0: the "compass" command */

#endif
