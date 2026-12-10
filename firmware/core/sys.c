#include "sys.h"

#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

static bool was_watchdog;
static int led_state = -1;

void sys_init(uint32_t watchdog_ms) {
    was_watchdog = watchdog_enable_caused_reboot();
    watchdog_enable(watchdog_ms, true);
}

void sys_feed(void) { watchdog_update(); }
uint32_t sys_now_ms(void) { return to_ms_since_boot(get_absolute_time()); }
bool sys_watchdog_reset(void) { return was_watchdog; }
void sys_bootsel(void) { reset_usb_boot(0, 0); }

void sys_reboot(void) {
    watchdog_reboot(0, 0, 0);
    for (;;) tight_loop_contents();
}

void sys_led(led_mode_t mode, uint32_t now, uint32_t last_data_ms) {
    int on;
    uint32_t t = now % 1000;
    switch (mode) {
    case LED_NO_WIFI: on = (now % 2000) < 1000; break;
    case LED_WIFI_IDLE: on = t < 100 || (t >= 200 && t < 300); break;
    default: on = (now - last_data_ms) >= 60; break;
    }
    if (on != led_state) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on);
        led_state = on;
    }
}
