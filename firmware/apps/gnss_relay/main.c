#include "config.h"
#include "pico/cyw43_arch.h"
#include "sys.h"
#include "usb_cdc.h"

int main(void) {
    sys_init(WATCHDOG_MS);
    usb_init();
    bool wifi_chip = cyw43_arch_init() == 0;
    uint32_t last_log = 0;
    for (;;) {
        uint32_t now = sys_now_ms();
        sys_feed();
        usb_task();
        if (wifi_chip) {
            cyw43_arch_poll();
            sys_led(LED_NO_WIFI, now, 0);
        }
        if (now - last_log >= 2000) {
            last_log = now;
            usb_log("gnss_relay skeleton up %lu ms, watchdog reset %d\n", (unsigned long)now,
                    sys_watchdog_reset());
        }
    }
}
