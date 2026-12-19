#ifndef FW_CONFIG_H
#define FW_CONFIG_H

#define RECEIVER_BAUD 115200
#define BASE_TX_PIN 16      /* UART0 */
#define BASE_RX_PIN 17
#define ROVER_TX_PIN 4      /* UART1 */
#define ROVER_RX_PIN 5

#define STATUS_TCP_PORT 2100
#define BASE_TCP_PORT 2101
#define ROVER_TCP_PORT 2102

#define RING_SIZE 16384u              /* per receiver, power of two: ~6 s at 2.7 KB/s */
#define WATCHDOG_MS 8000u
#define WIFI_REBOOT_MS (10u * 60u * 1000u)

#define IMU_SDA_PIN 14       /* I2C1 */
#define IMU_SCL_PIN 15
#define IMU_I2C_HZ 400000
#define PPS_PIN 18
#define IMU_TCP_PORT 2103
#define SK_TCP_PORT 2104
#define IMU_RING_SIZE 16384u
#define SK_RING_SIZE 8192u

/* The heading chain on core 1 (apps/gnss_relay/compass_core.c). The mount: rover antenna side, antenna separation,
   and the bow's offset from the baseline's perpendicular (Config.rover_side, baseline_m, heading_offset_deg). */
#define COMPASS_STALL_MS 5000u       /* core 1 not looping this long is restarted (worst step ~0.2 s) */
#define COMPASS_IN_QUEUE 64           /* IMU samples and speed to core 1: 0.6 s at 104 Hz */
#define COMPASS_OUT_QUEUE 32          /* results back to core 0 */
/* core 1's stack: all 4 kB of scratch X (PICO_CORE1_STACK_SIZE in CMakeLists.txt). The deepest path, from GCC's
   call graph with the indirect calls resolved, is about 3.3 kB; the "compass" command shows the measured use. */

#endif
