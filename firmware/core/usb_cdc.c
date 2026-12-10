#include "usb_cdc.h"

#include <stdarg.h>
#include <stdio.h>

#include "tusb.h"

void usb_init(void) { tud_init(0); }
void usb_task(void) { tud_task(); }
bool usb_connected(uint8_t itf) { return tud_cdc_n_connected(itf); }
uint32_t usb_write_avail(uint8_t itf) { return tud_cdc_n_write_available(itf); }
uint32_t usb_write(uint8_t itf, const uint8_t *d, uint32_t n) { return tud_cdc_n_write(itf, d, n); }
void usb_flush(uint8_t itf) { tud_cdc_n_write_flush(itf); }

uint32_t usb_read(uint8_t itf, uint8_t *d, uint32_t max) {
    if (!tud_cdc_n_available(itf)) return 0;
    return tud_cdc_n_read(itf, d, max);
}

void usb_log(const char *fmt, ...) {
    if (!tud_cdc_n_connected(0)) return;
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if ((uint32_t)n > sizeof buf - 1) n = sizeof buf - 1;
    if (tud_cdc_n_write_available(0) >= (uint32_t)n) {
        tud_cdc_n_write(0, buf, (uint32_t)n);
        tud_cdc_n_write_flush(0);
    }
}
