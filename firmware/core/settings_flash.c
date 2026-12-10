#include "settings_flash.h"

#include <string.h>

#include "hardware/flash.h"
#include "pico/flash.h"

#define OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

bool settings_load(settings_t *s) {
    const uint8_t *p = (const uint8_t *)(XIP_BASE + OFFSET);
    if (settings_decode(p, FLASH_PAGE_SIZE, s)) return true;
    settings_default(s);
    return false;
}

static void write_page(void *arg) {
    flash_range_erase(OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(OFFSET, (const uint8_t *)arg, FLASH_PAGE_SIZE);
}

bool settings_save(const settings_t *s) {
    static uint8_t page[FLASH_PAGE_SIZE];
    memset(page, 0xFF, sizeof page);
    settings_encode(s, page);
    return flash_safe_execute(write_page, page, 500) == PICO_OK;
}
