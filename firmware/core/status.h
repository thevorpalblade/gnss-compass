/* Line-based status port. Built in: "bootsel", "reboot". Everything else goes to the app's fn. */
#ifndef FW_STATUS_H
#define FW_STATUS_H
#include <stddef.h>
#include <stdint.h>

typedef void (*status_fn)(const char *line, char *out, size_t cap);

void status_start(uint16_t port, status_fn fn);
void status_poll(uint32_t now_ms);  /* performs a requested reboot shortly after replying */

#endif
