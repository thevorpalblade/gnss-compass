#ifndef FW_USB_CDC_H
#define FW_USB_CDC_H
#include <stdbool.h>
#include <stdint.h>

void usb_init(void);
void usb_task(void);
bool usb_connected(uint8_t itf);                 /* host has the port open (DTR) */
uint32_t usb_write_avail(uint8_t itf);
uint32_t usb_write(uint8_t itf, const uint8_t *d, uint32_t n);   /* non-blocking */
void usb_flush(uint8_t itf);
uint32_t usb_read(uint8_t itf, uint8_t *d, uint32_t max);
void usb_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));  /* CDC 0, dropped if closed */

#endif
