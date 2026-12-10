#ifndef FW_SETTINGS_FLASH_H
#define FW_SETTINGS_FLASH_H
#include <stdbool.h>

#include "settings.h"

bool settings_load(settings_t *s);        /* false: defaults used */
bool settings_save(const settings_t *s);  /* stalls the CPU ~50-400 ms; UART bytes may be lost meanwhile */

#endif
