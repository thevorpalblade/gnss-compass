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

#endif
