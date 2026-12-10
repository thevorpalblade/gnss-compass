#ifndef FW_SYS_H
#define FW_SYS_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { LED_NO_WIFI, LED_WIFI_IDLE, LED_STREAMING } led_mode_t;

void sys_init(uint32_t watchdog_ms);  /* records reset reason, starts the watchdog */
void sys_feed(void);
uint32_t sys_now_ms(void);
bool sys_watchdog_reset(void);         /* last reset was a watchdog timeout */
void sys_bootsel(void);                /* reboot into the USB bootloader */
void sys_reboot(void);
void sys_led(led_mode_t mode, uint32_t now_ms, uint32_t last_data_ms);  /* needs cyw43 */

#endif
