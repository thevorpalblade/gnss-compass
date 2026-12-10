# Pico WiFi Relay Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Pico W firmware (`gnss_relay`) that serves both LC29H(AA) receivers' raw byte streams over WiFi (TCP 2101/2102) and USB (CDC 1/2), two-way, with a status port (2100), self-healing receiver configuration, WiFi reconnect and a watchdog.

**Architecture:** One C codebase under `firmware/`: a shared `core/` library (ring buffer, WiFi/mDNS, TCP stream server, USB CDC, status port, watchdog/LED) and an `apps/gnss_relay/` program. One main loop; lwIP raw API in polling mode; UART RX by interrupt into per-receiver ring buffers; each consumer (TCP client or USB port) keeps its own read position. Pure logic (ring, MSM7 scan, receiver timing, command gate) has no SDK dependency and is unit-tested on the host.

**Tech Stack:** C11, Pico SDK 2.3.1 (`pico_cyw43_arch_lwip_poll`, `pico_lwip_mdns`, `tinyusb_device`), CMake + Ninja, arm-none-eabi-gcc; host tests with the system `cc` (ASan/UBSan); Python/pytest for the hardware tests.

**Spec:** `docs/superpowers/specs/2026-12-10-pico-relay-design.md` (read it first). Wiring: `docs/hardware.md`.

## Global Constraints

- Pico SDK **2.3.1**, pinned in `third_party/pico-sdk` (gitignored) by `scripts/fetch_pico_sdk.sh`. Do not touch `~/pico`.
- Board `pico_w`. Base receiver: UART0, TX GP16, RX GP17. Rover: UART1, TX GP4, RX GP5. 115200 8N1.
- Ports: TCP 2100 status, 2101 base, 2102 rover. Up to 3 TCP clients per receiver port. USB CDC 0 log, 1 base, 2 rover.
- Hostname `gnss-compass` (DHCP and mDNS).
- WiFi networks (up to 4: home for development, the boat) only in `firmware/secrets.h` (gitignored). Never commit them, never print them, never put them in docs or memory.
- Bytes pass through unchanged; the relay only reads them to detect MSM7 frames.
- Firmware image must stay under 1 MB (half the flash) for a later A/B update layout.
- `stdio` UART and USB are disabled (`pico_enable_stdio_uart/usb 0`): UART0 is a receiver port, and USB is our own 3-CDC device.
- Run Python tests with `python3 -m pytest -q -p no:asyncio`.
- Commit after each task. Every commit message ends with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo
  ```
- No `rm` on globs built from variables.

## File structure

| File | Responsibility |
|---|---|
| `scripts/fetch_pico_sdk.sh` | clone SDK 2.3.1 + submodules into `third_party/pico-sdk` |
| `scripts/build_firmware.sh` | configure + build into `build/firmware/`, print image sizes |
| `scripts/test_firmware.sh` | compile and run host unit tests into `build/firmware-tests/` |
| `firmware/CMakeLists.txt` | SDK init, `fw_core` interface library, `gnss_relay` executable |
| `firmware/config.h` | pins, ports, sizes, timeouts |
| `firmware/secrets.example.h` | placeholder credentials (committed) |
| `firmware/core/lwipopts.h` | lwIP configuration (poll mode, mDNS, IGMP, keepalive) |
| `firmware/core/tusb_config.h` | TinyUSB device, 3 CDC |
| `firmware/core/usb_descriptors.c` | device/config/string descriptors for 3 CDC |
| `firmware/core/usb_cdc.c/h` | init/task, non-blocking read/write, `usb_log` on CDC 0 |
| `firmware/core/sys.c/h` | watchdog, reset reason, bootsel/reboot, time, LED patterns |
| `firmware/core/ring.c/h` | single-producer ring with per-consumer cursors (pure) |
| `firmware/core/net.c/h` | WiFi join/reconnect with backoff, mDNS, RSSI, IP |
| `firmware/core/stream_server.c/h` | one TCP listen port, up to 3 clients, ring fan-out, client RX callback |
| `firmware/core/status.c/h` | status port: line commands, `bootsel`, `reboot`, app-provided `status` |
| `firmware/apps/gnss_relay/receiver.c/h` | MSM7 scan, enable/silent timing, command gate, NMEA checksum (pure) |
| `firmware/apps/gnss_relay/main.c` | UART setup + IRQs, main loop, status text |
| `firmware/tests/test_core.c` | host unit tests for ring + receiver |
| `tests/test_firmware_host.py` | runs `scripts/test_firmware.sh` from pytest |
| `tests/test_relay_hw.py` | hardware tests (need `GNSS_RELAY_HOST`) |
| `tests/test_capture_tcp.py` | `capture.py` from `tcp://` against a local fake server |
| `tools/capture.py` | accepts `tcp://`/`serial://` URLs as well as device paths |

---

### Task 1: SDK, build scripts and a booting skeleton

**Files:**
- Create: `scripts/fetch_pico_sdk.sh`, `scripts/build_firmware.sh`, `firmware/CMakeLists.txt`, `firmware/config.h`, `firmware/secrets.example.h`, `firmware/core/lwipopts.h`, `firmware/core/tusb_config.h`, `firmware/core/usb_descriptors.c`, `firmware/core/usb_cdc.h`, `firmware/core/usb_cdc.c`, `firmware/core/sys.h`, `firmware/core/sys.c`, `firmware/apps/gnss_relay/main.c` (skeleton, replaced in Task 3)
- Modify: `.gitignore`

**Interfaces:**
- Produces (C):
  - `usb_init()`, `usb_task()`, `usb_connected(itf)`, `usb_write(itf, d, n)`, `usb_write_avail(itf)`, `usb_read(itf, d, max)`, `usb_flush(itf)`, `usb_log(fmt, ...)`.
  - `sys_init()`, `sys_feed()`, `sys_now_ms()`, `sys_watchdog_reset()`, `sys_bootsel()`, `sys_reboot()`.
  - `sys_led(mode, now, last_data_ms)` with `LED_NO_WIFI`, `LED_WIFI_IDLE`, `LED_STREAMING`.
- CMake target `fw_core` (INTERFACE) and executable `gnss_relay`.

- [ ] **Step 1: Scripts and gitignore**

`scripts/fetch_pico_sdk.sh`:
```bash
#!/usr/bin/env bash
# Fetch Pico SDK 2.3.1 and its submodules into third_party/pico-sdk. Safe to re-run.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
DEST="$ROOT/third_party/pico-sdk"
TAG=2.3.1
if [ ! -d "$DEST/.git" ]; then
  git clone --depth 1 --branch "$TAG" https://github.com/raspberrypi/pico-sdk "$DEST"
fi
have=$(git -C "$DEST" describe --tags 2>/dev/null || echo none)
if [ "$have" != "$TAG" ]; then
  echo "third_party/pico-sdk is at '$have', expected $TAG; move it aside and re-run" >&2
  exit 1
fi
git -C "$DEST" submodule update --init --depth 1
echo "pico-sdk $TAG ready in $DEST"
```

`scripts/build_firmware.sh`:
```bash
#!/usr/bin/env bash
# Build the Pico W firmware into build/firmware/ (fetches the SDK on first use).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
[ -d "$ROOT/third_party/pico-sdk/.git" ] || "$ROOT/scripts/fetch_pico_sdk.sh"
cmake -S "$ROOT/firmware" -B "$ROOT/build/firmware" -G Ninja \
      -DPICO_SDK_PATH="$ROOT/third_party/pico-sdk" -DCMAKE_BUILD_TYPE=Release
cmake --build "$ROOT/build/firmware"
for f in "$ROOT"/build/firmware/*.uf2; do
  elf="${f%.uf2}.elf"
  echo "$(basename "$f"): $(arm-none-eabi-size -B "$elf" | awk 'NR==2 {printf "flash %d bytes, ram %d bytes", $1+$2, $2+$3}')"
done
```

Append to `.gitignore`:
```
/firmware/secrets.h
```

Run: `chmod +x scripts/fetch_pico_sdk.sh scripts/build_firmware.sh && scripts/fetch_pico_sdk.sh`
Expected: ends with `pico-sdk 2.3.1 ready in .../third_party/pico-sdk`

- [ ] **Step 2: Configuration headers**

`firmware/config.h`:
```c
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

#endif
```

`firmware/secrets.example.h`:
```c
/* Copy to firmware/secrets.h (gitignored) and fill in. Never commit secrets.h. */
#ifndef FW_SECRETS_H
#define FW_SECRETS_H

/* Up to 4 networks, tried in this order (the last one that worked is tried first after a dropout). */
#define WIFI_NETWORKS {                                   \
    {"first-network-name", "first-network-password"},     \
    {"second-network-name", "second-network-password"},   \
}
/* CYW43_COUNTRY_xxx from cyw43_country.h. WORLDWIDE works everywhere but may not use channels 12-13. */
#define WIFI_COUNTRY CYW43_COUNTRY_WORLDWIDE

#endif
```

`firmware/core/lwipopts.h`:
```c
#ifndef LWIPOPTS_H
#define LWIPOPTS_H

#define NO_SYS 1
#define LWIP_SOCKET 0
#define LWIP_NETCONN 0
#define MEM_LIBC_MALLOC 1
#define MEM_ALIGNMENT 4
#define MEM_SIZE 8000
#define MEMP_NUM_TCP_SEG 32
#define MEMP_NUM_ARP_QUEUE 10
#define MEMP_NUM_TCP_PCB 16
#define MEMP_NUM_TCP_PCB_LISTEN 4
#define MEMP_NUM_UDP_PCB 6
#define MEMP_NUM_SYS_TIMEOUT (LWIP_NUM_SYS_TIMEOUT_INTERNAL + 4)
#define PBUF_POOL_SIZE 24
#define LWIP_ARP 1
#define LWIP_ETHERNET 1
#define LWIP_ICMP 1
#define LWIP_RAW 1
#define TCP_MSS 1460
#define TCP_WND (8 * TCP_MSS)
#define TCP_SND_BUF (4 * TCP_MSS)
#define TCP_SND_QUEUELEN ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define LWIP_NETIF_STATUS_CALLBACK 1
#define LWIP_NETIF_LINK_CALLBACK 1
#define LWIP_NETIF_HOSTNAME 1
#define LWIP_CHKSUM_ALGORITHM 3
#define LWIP_DHCP 1
#define LWIP_IPV4 1
#define LWIP_TCP 1
#define LWIP_UDP 1
#define LWIP_DNS 1
#define LWIP_TCP_KEEPALIVE 1
#define LWIP_NETIF_TX_SINGLE_PBUF 1
#define DHCP_DOES_ARP_CHECK 0
#define LWIP_DHCP_DOES_ACD_CHECK 0
/* mDNS responder */
#define LWIP_IGMP 1
#define LWIP_MDNS_RESPONDER 1
#define LWIP_NUM_NETIF_CLIENT_DATA 1
#define MDNS_MAX_SERVICES 1
/* no stats */
#define LWIP_STATS 0
#define MEM_STATS 0
#define SYS_STATS 0
#define MEMP_STATS 0
#define LINK_STATS 0

#endif
```

`firmware/core/tusb_config.h`:
```c
#ifndef TUSB_CONFIG_H
#define TUSB_CONFIG_H

#define CFG_TUSB_RHPORT0_MODE OPT_MODE_DEVICE
#define CFG_TUD_ENABLED 1
#define CFG_TUD_ENDPOINT0_SIZE 64
#define CFG_TUD_CDC 3
#define CFG_TUD_MSC 0
#define CFG_TUD_HID 0
#define CFG_TUD_MIDI 0
#define CFG_TUD_VENDOR 0
#define CFG_TUD_CDC_RX_BUFSIZE 256
#define CFG_TUD_CDC_TX_BUFSIZE 1024
#define CFG_TUD_CDC_EP_BUFSIZE 64

#endif
```

- [ ] **Step 3: USB**

`firmware/core/usb_descriptors.c`:
```c
/* Three CDC serial ports: 0 log, 1 base, 2 rover. VID 0xCafe is TinyUSB's test VID (hobby use). */
#include <string.h>
#include "pico/unique_id.h"
#include "tusb.h"

#ifndef FW_USB_PRODUCT
#define FW_USB_PRODUCT "gps_compass node"
#endif

static const tusb_desc_device_t desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0xCafe,
    .idProduct = 0x4C29,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

uint8_t const *tud_descriptor_device_cb(void) { return (uint8_t const *)&desc_device; }

enum { ITF_CDC0 = 0, ITF_CDC0_DATA, ITF_CDC1, ITF_CDC1_DATA, ITF_CDC2, ITF_CDC2_DATA, ITF_TOTAL };
#define CONFIG_LEN (TUD_CONFIG_DESC_LEN + CFG_TUD_CDC * TUD_CDC_DESC_LEN)

static const uint8_t desc_config[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_TOTAL, 0, CONFIG_LEN, 0x00, 100),
    TUD_CDC_DESCRIPTOR(ITF_CDC0, 4, 0x81, 8, 0x02, 0x82, 64),
    TUD_CDC_DESCRIPTOR(ITF_CDC1, 5, 0x83, 8, 0x04, 0x84, 64),
    TUD_CDC_DESCRIPTOR(ITF_CDC2, 6, 0x85, 8, 0x06, 0x86, 64),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_config;
}

static const char *const strings[] = {NULL, "gps_compass", FW_USB_PRODUCT, NULL, "log", "base", "rover"};
static uint16_t desc_str[33];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;
    char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    const char *s;
    size_t n;
    if (index == 0) {
        desc_str[1] = 0x0409;
        n = 1;
    } else {
        if (index == 3) {
            pico_get_unique_board_id_string(serial, sizeof serial);
            s = serial;
        } else if (index < sizeof strings / sizeof strings[0]) {
            s = strings[index];
        } else {
            return NULL;
        }
        n = strlen(s);
        if (n > 32) n = 32;
        for (size_t i = 0; i < n; i++) desc_str[1 + i] = (uint8_t)s[i];
    }
    desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return desc_str;
}
```

`firmware/core/usb_cdc.h`:
```c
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
```

`firmware/core/usb_cdc.c`:
```c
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
```

- [ ] **Step 4: System helpers**

`firmware/core/sys.h`:
```c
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
```

`firmware/core/sys.c`:
```c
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
```

- [ ] **Step 5: CMake and skeleton main**

`firmware/CMakeLists.txt`:
```cmake
cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico_w CACHE STRING "Board")
if(NOT PICO_SDK_PATH)
  set(PICO_SDK_PATH ${CMAKE_CURRENT_LIST_DIR}/../third_party/pico-sdk)
endif()
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)
project(gps_compass_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/secrets.h)
  message(FATAL_ERROR "firmware/secrets.h is missing: copy firmware/secrets.example.h "
                      "to firmware/secrets.h and fill in the WiFi network name and password")
endif()

# Shared core; sources are compiled into each app (INTERFACE library).
add_library(fw_core INTERFACE)
target_sources(fw_core INTERFACE
  ${CMAKE_CURRENT_LIST_DIR}/core/usb_cdc.c
  ${CMAKE_CURRENT_LIST_DIR}/core/usb_descriptors.c
  ${CMAKE_CURRENT_LIST_DIR}/core/sys.c)
target_include_directories(fw_core INTERFACE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/core)
target_link_libraries(fw_core INTERFACE
  pico_stdlib pico_cyw43_arch_lwip_poll pico_lwip_mdns tinyusb_device hardware_watchdog pico_unique_id)

set(RELAY_HOSTNAME gnss-compass)
add_executable(gnss_relay apps/gnss_relay/main.c)
target_include_directories(gnss_relay PRIVATE ${CMAKE_CURRENT_LIST_DIR}/apps/gnss_relay)
target_link_libraries(gnss_relay fw_core)
target_compile_definitions(gnss_relay PRIVATE
  CYW43_HOST_NAME=\"${RELAY_HOSTNAME}\" FW_HOSTNAME=\"${RELAY_HOSTNAME}\" "FW_USB_PRODUCT=\"GNSS relay\"")
pico_enable_stdio_usb(gnss_relay 0)
pico_enable_stdio_uart(gnss_relay 0)
pico_add_extra_outputs(gnss_relay)
```

`firmware/apps/gnss_relay/main.c` (skeleton; replaced in Task 3):
```c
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
```

- [ ] **Step 6: Build**

Run: `test -f firmware/secrets.h || cp firmware/secrets.example.h firmware/secrets.h; scripts/build_firmware.sh`
Expected: build succeeds and prints `gnss_relay.uf2: flash N bytes, ...` with N < 1048576.
`git check-ignore firmware/secrets.h` must print the path (it is ignored).

If the build fails on picotool: SDK 2.x builds picotool from source when it is not installed; it needs network access and a C++ compiler. Install `picotool` from the distro instead if that fails, and re-run.

- [ ] **Step 7: Commit**

```bash
git add .gitignore scripts/fetch_pico_sdk.sh scripts/build_firmware.sh firmware/CMakeLists.txt firmware/config.h \
        firmware/secrets.example.h firmware/core/ firmware/apps/
git status --short firmware/secrets.h   # must print nothing
git commit -m "firmware: SDK 2.3.1 pinning, build scripts, 3-CDC USB and system skeleton

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 2: Ring buffer and receiver logic (host-tested)

**Files:**
- Create: `firmware/core/ring.h`, `firmware/core/ring.c`, `firmware/apps/gnss_relay/receiver.h`, `firmware/apps/gnss_relay/receiver.c`, `firmware/tests/test_core.c`, `scripts/test_firmware.sh`, `tests/test_firmware_host.py`

**Interfaces:**
- Produces:
  - `ring_t`, `ring_init(r, mem, size_pow2)`, `ring_put(r, b)` (inline; producer/IRQ only), `ring_head(r)`.
  - `ring_avail(r, cursor)`, `ring_sync(r, &cursor) -> lost`, `ring_peek(r, cursor, out, max)`.
  - Usable capacity is `size - RING_GUARD`.
  - `rx_t`, `rx_init`, `rx_feed(r, d, n, now)`, `rx_note_client(r, d, n, now)`, `rx_want_enable(r, now)`, `rx_mark_enabled(r, now)`, `rx_silent(r, now)`.
  - `nmea_command(out, cap, body) -> length`.
  - Timing constants `RX_BOOT_DELAY_MS` (2000), `RX_MSM_TIMEOUT_MS` (5000), `RX_SILENT_MS` (5000), `RX_REENABLE_MIN_MS` (10000), `RX_CLIENT_IDLE_MS` (1000).

- [ ] **Step 1: Write the failing tests**

`firmware/tests/test_core.c`:
```c
/* Host unit tests for the pure firmware logic. Build: scripts/test_firmware.sh */
#include <stdio.h>
#include <string.h>

#include "receiver.h"
#include "ring.h"

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static uint8_t mem[1024];

static void test_ring_basic(void) {
    ring_t r;
    ring_init(&r, mem, sizeof mem);
    uint32_t c = ring_head(&r);
    for (int i = 0; i < 100; i++) ring_put(&r, (uint8_t)i);
    CHECK(ring_avail(&r, c) == 100);
    CHECK(ring_sync(&r, &c) == 0);
    uint8_t out[200];
    CHECK(ring_peek(&r, c, out, sizeof out) == 100);
    CHECK(out[0] == 0 && out[99] == 99);
    CHECK(ring_peek(&r, c, out, 10) == 10);
    c += 60;
    CHECK(ring_peek(&r, c, out, sizeof out) == 40 && out[0] == 60);
}

static void test_ring_overrun_drops_oldest(void) {
    ring_t r;
    ring_init(&r, mem, sizeof mem);
    uint32_t c = ring_head(&r);
    uint32_t total = sizeof mem + 500;
    for (uint32_t i = 0; i < total; i++) ring_put(&r, (uint8_t)(i & 0xFF));
    uint32_t cap = sizeof mem - RING_GUARD;
    CHECK(ring_sync(&r, &c) == total - cap);
    CHECK(ring_avail(&r, c) == cap);
    uint8_t out[1024];
    CHECK(ring_peek(&r, c, out, sizeof out) == cap);
    CHECK(out[cap - 1] == (uint8_t)((total - 1) & 0xFF));
    CHECK(out[0] == (uint8_t)((total - cap) & 0xFF));
}

static void test_ring_counter_wraps(void) {
    ring_t r;
    ring_init(&r, mem, sizeof mem);
    r.head = 0xFFFFFF00u;
    uint32_t c = r.head;
    for (int i = 0; i < 512; i++) ring_put(&r, (uint8_t)i);
    CHECK(r.head == 0x100u);
    CHECK(ring_avail(&r, c) == 512);
    CHECK(ring_sync(&r, &c) == 0);
    uint8_t out[600];
    CHECK(ring_peek(&r, c, out, sizeof out) == 512 && out[300] == (uint8_t)300);
}

/* RTCM3 frame: D3, 6 zero bits + 10-bit length, payload (first 12 bits = type), 3 CRC bytes (not checked) */
static size_t frame(uint8_t *o, uint16_t type, uint16_t len) {
    o[0] = 0xD3;
    o[1] = (uint8_t)(len >> 8);
    o[2] = (uint8_t)len;
    memset(o + 3, 0x55, len);
    o[3] = (uint8_t)(type >> 4);
    o[4] = (uint8_t)(((type & 0xF) << 4) | 0x5);
    o[3 + len] = o[4 + len] = o[5 + len] = 0xAA;
    return (size_t)len + 6;
}

static void test_scan_msm(void) {
    uint8_t b[400];
    rx_t r;
    rx_init(&r);
    size_t n = frame(b, 1005, 19);
    rx_feed(&r, b, n, 100);
    CHECK(!r.any_msm && r.n_frames == 1);
    n = frame(b, 1077, 200);
    rx_feed(&r, b, n, 200);
    CHECK(r.any_msm && r.last_msm_ms == 200 && r.n_frames == 2);
    /* byte by byte, split anywhere */
    rx_init(&r);
    n = frame(b, 1127, 150);
    for (size_t i = 0; i < n; i++) rx_feed(&r, b + i, 1, 300);
    CHECK(r.any_msm && r.last_msm_ms == 300);
    /* NMEA text between frames and a false D3 (reserved bits set) before a real frame */
    rx_init(&r);
    const char *nmea = "$GNGGA,123519,4807.038,N*47\r\n";
    rx_feed(&r, (const uint8_t *)nmea, strlen(nmea), 400);
    uint8_t bad[2] = {0xD3, 0xFF};
    rx_feed(&r, bad, 2, 400);
    n = frame(b, 1097, 120);
    rx_feed(&r, b, n, 410);
    CHECK(r.any_msm && r.last_msm_ms == 410);
    CHECK(r.any_byte && r.last_byte_ms == 410);
}

static void test_enable_timing(void) {
    rx_t r;
    rx_init(&r);
    CHECK(!rx_want_enable(&r, 1000));
    CHECK(rx_want_enable(&r, RX_BOOT_DELAY_MS));
    rx_mark_enabled(&r, 2000);
    CHECK(r.n_enables == 1 && r.enabled_at_ms == 2000);
    const char *gga = "$GNGGA,1*00\r\n";
    uint8_t b[300];
    size_t n = frame(b, 1077, 100);
    /* receiver streams NMEA and MSM: never re-enable */
    for (uint32_t t = 2500; t <= 20000; t += 1000) {
        rx_feed(&r, (const uint8_t *)gga, strlen(gga), t);
        rx_feed(&r, b, n, t);
        CHECK(!rx_want_enable(&r, t));
    }
    /* receiver power-cycled: NMEA only from 21000 on */
    for (uint32_t t = 21000; t <= 24000; t += 1000) {
        rx_feed(&r, (const uint8_t *)gga, strlen(gga), t);
        CHECK(!rx_want_enable(&r, t));  /* MSM last seen at 20000: stale only from 25000 */
    }
    CHECK(rx_want_enable(&r, 25000));
    rx_mark_enabled(&r, 25000);
    rx_feed(&r, (const uint8_t *)gga, strlen(gga), 30000);
    CHECK(!rx_want_enable(&r, 30000));  /* rate limit: 10 s between enables */
    rx_feed(&r, (const uint8_t *)gga, strlen(gga), 35000);
    CHECK(rx_want_enable(&r, 35000));
}

static void test_silent(void) {
    rx_t r;
    rx_init(&r);
    CHECK(!rx_silent(&r, 4000));
    CHECK(rx_silent(&r, RX_SILENT_MS));
    uint8_t x = '$';
    rx_feed(&r, &x, 1, 5500);
    CHECK(!rx_silent(&r, 6000));
    CHECK(rx_silent(&r, 10500));
    /* silent receiver is not re-enabled after the first time */
    rx_mark_enabled(&r, 2000);
    CHECK(!rx_want_enable(&r, 30000));
}

static void test_client_gate(void) {
    rx_t r;
    rx_init(&r);
    const char *part = "$PQTMVER";
    rx_note_client(&r, (const uint8_t *)part, strlen(part), 1500);
    CHECK(!rx_want_enable(&r, 2000));  /* client mid-line */
    CHECK(rx_want_enable(&r, 2500));   /* client idle >= 1 s */
    const char *rest = "NO*58\r\n";
    rx_note_client(&r, (const uint8_t *)rest, strlen(rest), 2600);
    CHECK(rx_want_enable(&r, 2600));
}

static void test_nmea_command(void) {
    char out[64];
    size_t n = nmea_command(out, sizeof out, "PAIR432,1");
    CHECK(n == strlen("$PAIR432,1*22\r\n"));
    CHECK(strcmp(out, "$PAIR432,1*22\r\n") == 0);
}

int main(void) {
    test_ring_basic();
    test_ring_overrun_drops_oldest();
    test_ring_counter_wraps();
    test_scan_msm();
    test_enable_timing();
    test_silent();
    test_client_gate();
    test_nmea_command();
    printf("%d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
```

`scripts/test_firmware.sh`:
```bash
#!/usr/bin/env bash
# Compile and run the firmware's host unit tests (pure logic; no Pico SDK needed).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT="$ROOT/build/firmware-tests"
mkdir -p "$OUT"
cc -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer \
   -I"$ROOT/firmware/core" -I"$ROOT/firmware/apps/gnss_relay" \
   "$ROOT/firmware/core/ring.c" "$ROOT/firmware/apps/gnss_relay/receiver.c" \
   "$ROOT/firmware/tests/test_core.c" -o "$OUT/test_core"
"$OUT/test_core"
```

`tests/test_firmware_host.py`:
```python
import pathlib, shutil, subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent


@pytest.mark.skipif(shutil.which("cc") is None, reason="no host C compiler")
def test_firmware_core_logic():
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "0 failures" in r.stdout
```

- [ ] **Step 2: Run and see it fail**

Run: `chmod +x scripts/test_firmware.sh && scripts/test_firmware.sh`
Expected: compile error, `receiver.h: No such file or directory` (or `ring.h`).

- [ ] **Step 3: Implement**

`firmware/core/ring.h`:
```c
/* Single-producer byte ring with any number of consumers, each holding its own cursor.
 * head and cursors are free-running 32-bit byte counts; differences are taken modulo 2^32. */
#ifndef FW_RING_H
#define FW_RING_H
#include <stdint.h>

#define RING_GUARD 256u  /* bytes kept back from the producer while a consumer copies */

typedef struct {
    uint8_t *buf;
    uint32_t mask;
    volatile uint32_t head;  /* total bytes ever written */
} ring_t;

void ring_init(ring_t *r, uint8_t *mem, uint32_t size_pow2);

static inline void ring_put(ring_t *r, uint8_t b) {
    r->buf[r->head & r->mask] = b;
    __sync_synchronize();
    r->head = r->head + 1;
}

uint32_t ring_head(const ring_t *r);
uint32_t ring_avail(const ring_t *r, uint32_t cursor);
uint32_t ring_sync(const ring_t *r, uint32_t *cursor);  /* moves a lagging cursor; returns bytes lost */
uint32_t ring_peek(const ring_t *r, uint32_t cursor, uint8_t *out, uint32_t max);

#endif
```

`firmware/core/ring.c`:
```c
#include "ring.h"

void ring_init(ring_t *r, uint8_t *mem, uint32_t size_pow2) {
    r->buf = mem;
    r->mask = size_pow2 - 1;
    r->head = 0;
}

uint32_t ring_head(const ring_t *r) { return r->head; }

uint32_t ring_avail(const ring_t *r, uint32_t cursor) { return r->head - cursor; }

uint32_t ring_sync(const ring_t *r, uint32_t *cursor) {
    uint32_t cap = r->mask + 1 - RING_GUARD;
    uint32_t avail = r->head - *cursor;
    if (avail <= cap) return 0;
    uint32_t lost = avail - cap;
    *cursor += lost;
    return lost;
}

uint32_t ring_peek(const ring_t *r, uint32_t cursor, uint8_t *out, uint32_t max) {
    uint32_t n = r->head - cursor;
    if (n > max) n = max;
    for (uint32_t i = 0; i < n; i++) out[i] = r->buf[(cursor + i) & r->mask];
    return n;
}
```

`firmware/apps/gnss_relay/receiver.h`:
```c
/* Receiver health from the passing byte stream, and when to (re)enable raw output. Pure logic. */
#ifndef FW_RECEIVER_H
#define FW_RECEIVER_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RX_BOOT_DELAY_MS 2000u
#define RX_MSM_TIMEOUT_MS 5000u
#define RX_SILENT_MS 5000u
#define RX_REENABLE_MIN_MS 10000u
#define RX_CLIENT_IDLE_MS 1000u

typedef struct {
    uint8_t st;            /* frame scanner state */
    uint16_t len;          /* RTCM3 payload length */
    uint16_t skip;         /* bytes left to skip in the current frame */
    uint8_t t1;            /* first payload byte */
    bool any_byte, any_msm, enabled_once, client_midline;
    uint32_t last_byte_ms, last_msm_ms, last_enable_ms, enabled_at_ms, last_client_ms;
    uint32_t n_frames, n_enables;
} rx_t;

void rx_init(rx_t *r);
void rx_feed(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now_ms);          /* receiver -> clients */
void rx_note_client(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now_ms);   /* clients -> receiver */
bool rx_want_enable(const rx_t *r, uint32_t now_ms);
void rx_mark_enabled(rx_t *r, uint32_t now_ms);
bool rx_silent(const rx_t *r, uint32_t now_ms);
size_t nmea_command(char *out, size_t cap, const char *body);                  /* "$body*CS\r\n" */

#endif
```

`firmware/apps/gnss_relay/receiver.c`:
```c
#include "receiver.h"

#include <stdio.h>
#include <string.h>

enum { S_SYNC, S_LEN1, S_LEN2, S_TYPE1, S_TYPE2, S_SKIP };

void rx_init(rx_t *r) { memset(r, 0, sizeof *r); }

static bool is_msm7(uint16_t type) { return type == 1077 || type == 1097 || type == 1127; }

void rx_feed(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now) {
    if (!n) return;
    r->any_byte = true;
    r->last_byte_ms = now;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t b = d[i];
        switch (r->st) {
        case S_SYNC:
            if (b == 0xD3) r->st = S_LEN1;
            break;
        case S_LEN1:
            if (b & 0xFC) {
                r->st = (b == 0xD3) ? S_LEN1 : S_SYNC;
            } else {
                r->len = (uint16_t)((b & 0x03) << 8);
                r->st = S_LEN2;
            }
            break;
        case S_LEN2:
            r->len |= b;
            r->n_frames++;
            if (r->len < 2) {
                r->skip = (uint16_t)(r->len + 3);
                r->st = S_SKIP;
            } else {
                r->st = S_TYPE1;
            }
            break;
        case S_TYPE1:
            r->t1 = b;
            r->st = S_TYPE2;
            break;
        case S_TYPE2: {
            uint16_t type = (uint16_t)((r->t1 << 4) | (b >> 4));
            if (is_msm7(type)) {
                r->any_msm = true;
                r->last_msm_ms = now;
            }
            r->skip = (uint16_t)(r->len - 2 + 3);
            r->st = S_SKIP;
            break;
        }
        default: /* S_SKIP */
            if (--r->skip == 0) r->st = S_SYNC;
            break;
        }
    }
}

void rx_note_client(rx_t *r, const uint8_t *d, uint32_t n, uint32_t now) {
    if (!n) return;
    r->last_client_ms = now;
    r->client_midline = d[n - 1] != '\n';
}

static bool gate_open(const rx_t *r, uint32_t now) {
    return !r->client_midline || now - r->last_client_ms >= RX_CLIENT_IDLE_MS;
}

bool rx_want_enable(const rx_t *r, uint32_t now) {
    if (!gate_open(r, now)) return false;
    if (!r->enabled_once) return now >= RX_BOOT_DELAY_MS;
    if (now - r->last_enable_ms < RX_REENABLE_MIN_MS) return false;
    bool bytes_recent = r->any_byte && now - r->last_byte_ms < RX_SILENT_MS;
    bool msm_stale = !r->any_msm || now - r->last_msm_ms >= RX_MSM_TIMEOUT_MS;
    return bytes_recent && msm_stale;
}

void rx_mark_enabled(rx_t *r, uint32_t now) {
    if (!r->enabled_once) r->enabled_at_ms = now;
    r->enabled_once = true;
    r->last_enable_ms = now;
    r->n_enables++;
}

bool rx_silent(const rx_t *r, uint32_t now) {
    return r->any_byte ? now - r->last_byte_ms >= RX_SILENT_MS : now >= RX_SILENT_MS;
}

size_t nmea_command(char *out, size_t cap, const char *body) {
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) cs ^= (uint8_t)*p;
    int n = snprintf(out, cap, "$%s*%02X\r\n", body, cs);
    return n < 0 ? 0 : (size_t)n;
}
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `scripts/test_firmware.sh && python3 -m pytest tests/test_firmware_host.py -q -p no:asyncio`
Expected: `N checks, 0 failures`, then `1 passed`.

- [ ] **Step 5: Commit**

```bash
git add firmware/core/ring.h firmware/core/ring.c firmware/apps/gnss_relay/receiver.h \
        firmware/apps/gnss_relay/receiver.c firmware/tests/test_core.c scripts/test_firmware.sh \
        tests/test_firmware_host.py
git commit -m "firmware: ring buffer with per-consumer cursors and receiver health logic (host-tested)

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 3: Networking, stream servers, status port and the relay main loop

**Files:**
- Create: `firmware/core/net.h`, `firmware/core/net.c`, `firmware/core/stream_server.h`, `firmware/core/stream_server.c`, `firmware/core/status.h`, `firmware/core/status.c`
- Modify: `firmware/CMakeLists.txt` (core sources, relay sources), `firmware/apps/gnss_relay/main.c` (replace)

**Interfaces:**
- Consumes:
  - Task 1: `usb_*`, `sys_*`, `config.h`.
  - Task 2: `ring_*`, `rx_*`, `nmea_command`.
- Produces:
  - `net_init() -> bool`, `net_poll(now)`, `net_up()`, `net_rssi()`, `net_ip(out, cap)`, `net_down_ms(now)`.
  - `stream_server_t`, `ss_start(s, port, ring, on_rx, arg) -> bool`, `ss_pump(s)`, `ss_send(s, client, text)`, `ss_count(s)`. Each server has `dropped_clients` and `lost_bytes` counters.
  - `status_start(port, fn)`, `status_poll(now)`.

- [ ] **Step 1: net**

`firmware/core/net.h`:
```c
#ifndef FW_NET_H
#define FW_NET_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool net_init(void);               /* WiFi chip + lwIP; false if the chip failed */
void net_poll(uint32_t now_ms);    /* join/rejoin with backoff, mDNS on link up */
bool net_up(void);
const char *net_ssid(void);        /* network in use (or being tried); never the password */
int net_rssi(void);                /* dBm, 0 if unknown */
void net_ip(char *out, size_t cap);
uint32_t net_down_ms(uint32_t now_ms);

#endif
```

`firmware/core/net.c`:
```c
#include "net.h"

#include <stdio.h>

#include "lwip/apps/mdns.h"
#include "lwip/ip4_addr.h"
#include "pico/cyw43_arch.h"
#include "secrets.h"
#include "usb_cdc.h"

#ifndef FW_HOSTNAME
#define FW_HOSTNAME "gps-compass-node"
#endif
#define JOIN_TIMEOUT_MS 30000u
#define BACKOFF_MIN_MS 1000u
#define BACKOFF_MAX_MS 30000u

typedef struct {
    const char *ssid, *pass;
} wifi_net_t;
static const wifi_net_t NETS[] = WIFI_NETWORKS;
#define N_NETS ((int)(sizeof NETS / sizeof NETS[0]))
_Static_assert(N_NETS >= 1 && N_NETS <= 4, "WIFI_NETWORKS needs 1 to 4 entries");

static bool up, tried, mdns_added;
static int cur, last_good = -1, tried_in_pass;
static uint32_t attempt_ms, backoff_ms = BACKOFF_MIN_MS, down_since_ms;

static struct netif *sta(void) { return &cyw43_state.netif[CYW43_ITF_STA]; }

bool net_init(void) {
    if (cyw43_arch_init_with_country(WIFI_COUNTRY) != 0) return false;
    cyw43_arch_enable_sta_mode();
    return true;
}

void net_poll(uint32_t now) {
    int ls = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    if (ls == CYW43_LINK_UP) {
        if (!up) {
            up = true;
            last_good = cur;
            backoff_ms = BACKOFF_MIN_MS;
            if (!mdns_added) {
                mdns_resp_init();
                mdns_resp_add_netif(sta(), FW_HOSTNAME);
                mdns_added = true;
            } else {
                mdns_resp_announce(sta());
            }
            char ip[20];
            net_ip(ip, sizeof ip);
            usb_log("wifi up on %s, ip %s, %s.local\n", NETS[cur].ssid, ip, FW_HOSTNAME);
        }
        return;
    }
    if (up) {
        up = false;
        down_since_ms = now;
        tried_in_pass = 0;
        usb_log("wifi down (status %d)\n", ls);
    }
    bool joining = tried && (ls == CYW43_LINK_JOIN || ls == CYW43_LINK_NOIP) && now - attempt_ms < JOIN_TIMEOUT_MS;
    if (joining) return;
    /* Move through the list without waiting; back off only after a full pass. */
    bool pass_done = tried_in_pass >= N_NETS;
    if (tried && pass_done && now - attempt_ms < backoff_ms) return;
    if (pass_done) {
        backoff_ms = backoff_ms * 2 > BACKOFF_MAX_MS ? BACKOFF_MAX_MS : backoff_ms * 2;
        tried_in_pass = 0;
    }
    if (tried_in_pass == 0) {
        cur = last_good >= 0 ? last_good : 0;
    } else {
        cur = (cur + 1) % N_NETS;
    }
    if (tried) {  /* abandon the previous join before starting the next one */
        cyw43_arch_disable_sta_mode();
        cyw43_arch_enable_sta_mode();
    }
    tried = true;
    tried_in_pass++;
    attempt_ms = now;
    usb_log("wifi joining %s (last status %d)\n", NETS[cur].ssid, ls);
    cyw43_arch_wifi_connect_async(NETS[cur].ssid, NETS[cur].pass, CYW43_AUTH_WPA2_MIXED_PSK);
}

const char *net_ssid(void) { return NETS[cur].ssid; }

bool net_up(void) { return up; }

int net_rssi(void) {
    int32_t rssi = 0;
    if (!up || cyw43_wifi_get_rssi(&cyw43_state, &rssi) != 0) return 0;
    return (int)rssi;
}

void net_ip(char *out, size_t cap) { snprintf(out, cap, "%s", ip4addr_ntoa(netif_ip4_addr(sta()))); }

uint32_t net_down_ms(uint32_t now) { return up ? 0 : now - down_since_ms; }
```

- [ ] **Step 2: stream server**

`firmware/core/stream_server.h`:
```c
/* One TCP listen port. Up to SS_MAX_CLIENTS clients; with a ring, every client gets every byte from
 * its own cursor (starting live). Bytes received from any client go to on_rx. */
#ifndef FW_STREAM_SERVER_H
#define FW_STREAM_SERVER_H
#include <stdbool.h>
#include <stdint.h>

#include "ring.h"

#define SS_MAX_CLIENTS 3

typedef struct stream_server stream_server_t;
typedef void (*ss_rx_fn)(stream_server_t *s, int client, const uint8_t *d, uint16_t n, void *arg);

typedef struct {
    struct tcp_pcb *pcb;
    stream_server_t *srv;
    uint32_t cursor;
    int idx;
    bool used;
} ss_client_t;

struct stream_server {
    struct tcp_pcb *listen;
    ring_t *ring;      /* NULL: no fan-out (e.g. status port) */
    ss_rx_fn on_rx;
    void *arg;
    ss_client_t c[SS_MAX_CLIENTS];
    uint32_t dropped_clients, lost_bytes;
};

bool ss_start(stream_server_t *s, uint16_t port, ring_t *ring, ss_rx_fn on_rx, void *arg);
void ss_pump(stream_server_t *s);
bool ss_send(stream_server_t *s, int client, const char *text);
int ss_count(const stream_server_t *s);

#endif
```

`firmware/core/stream_server.c`:
```c
#include "stream_server.h"

#include <string.h>

#include "lwip/tcp.h"

static err_t close_client(ss_client_t *c) {
    err_t e = ERR_OK;
    if (c->pcb) {
        tcp_arg(c->pcb, NULL);
        tcp_recv(c->pcb, NULL);
        tcp_err(c->pcb, NULL);
        if (tcp_close(c->pcb) != ERR_OK) {
            tcp_abort(c->pcb);
            e = ERR_ABRT;
        }
    }
    c->pcb = NULL;
    c->used = false;
    return e;
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    ss_client_t *c = arg;
    (void)err;
    if (!c) {
        if (p) pbuf_free(p);
        return ERR_OK;
    }
    if (!p) return close_client(c);
    for (struct pbuf *q = p; q; q = q->next)
        if (c->srv->on_rx) c->srv->on_rx(c->srv, c->idx, q->payload, q->len, c->srv->arg);
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void on_err(void *arg, err_t err) {
    ss_client_t *c = arg;
    (void)err;
    if (c) {  /* lwIP has already freed the pcb */
        c->pcb = NULL;
        c->used = false;
    }
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    stream_server_t *s = arg;
    if (err != ERR_OK || !pcb) return ERR_VAL;
    int i = 0;
    while (i < SS_MAX_CLIENTS && s->c[i].used) i++;
    if (i == SS_MAX_CLIENTS) {
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    ss_client_t *c = &s->c[i];
    c->pcb = pcb;
    c->srv = s;
    c->idx = i;
    c->used = true;
    c->cursor = s->ring ? ring_head(s->ring) : 0;
    tcp_arg(pcb, c);
    tcp_recv(pcb, on_recv);
    tcp_err(pcb, on_err);
    tcp_nagle_disable(pcb);
    ip_set_option(pcb, SOF_KEEPALIVE);
    pcb->keep_idle = 10000;
    pcb->keep_intvl = 5000;
    pcb->keep_cnt = 3;
    return ERR_OK;
}

bool ss_start(stream_server_t *s, uint16_t port, ring_t *ring, ss_rx_fn on_rx, void *arg) {
    memset(s, 0, sizeof *s);
    s->ring = ring;
    s->on_rx = on_rx;
    s->arg = arg;
    struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
    if (!pcb) return false;
    if (tcp_bind(pcb, IP_ANY_TYPE, port) != ERR_OK) {
        tcp_abort(pcb);
        return false;
    }
    s->listen = tcp_listen_with_backlog(pcb, SS_MAX_CLIENTS);
    if (!s->listen) return false;
    tcp_arg(s->listen, s);
    tcp_accept(s->listen, on_accept);
    return true;
}

void ss_pump(stream_server_t *s) {
    if (!s->ring) return;
    static uint8_t tmp[1024];
    for (int i = 0; i < SS_MAX_CLIENTS; i++) {
        ss_client_t *c = &s->c[i];
        if (!c->used || !c->pcb) continue;
        uint32_t lost = ring_sync(s->ring, &c->cursor);
        if (lost) {  /* more than a ring behind: this client is stuck */
            s->lost_bytes += lost;
            s->dropped_clients++;
            close_client(c);
            continue;
        }
        uint32_t room = tcp_sndbuf(c->pcb);
        if (room > sizeof tmp) room = sizeof tmp;
        uint32_t n = ring_peek(s->ring, c->cursor, tmp, room);
        if (!n) continue;
        if (tcp_write(c->pcb, tmp, (u16_t)n, TCP_WRITE_FLAG_COPY) == ERR_OK) {
            c->cursor += n;
            tcp_output(c->pcb);
        }
    }
}

bool ss_send(stream_server_t *s, int client, const char *text) {
    ss_client_t *c = &s->c[client];
    if (!c->used || !c->pcb) return false;
    size_t n = strlen(text);
    if (n > tcp_sndbuf(c->pcb)) n = tcp_sndbuf(c->pcb);
    if (tcp_write(c->pcb, text, (u16_t)n, TCP_WRITE_FLAG_COPY) != ERR_OK) return false;
    tcp_output(c->pcb);
    return true;
}

int ss_count(const stream_server_t *s) {
    int n = 0;
    for (int i = 0; i < SS_MAX_CLIENTS; i++) n += s->c[i].used;
    return n;
}
```

- [ ] **Step 3: status port**

`firmware/core/status.h`:
```c
/* Line-based status port. Built in: "bootsel", "reboot". Everything else goes to the app's fn. */
#ifndef FW_STATUS_H
#define FW_STATUS_H
#include <stddef.h>
#include <stdint.h>

typedef void (*status_fn)(const char *line, char *out, size_t cap);

void status_start(uint16_t port, status_fn fn);
void status_poll(uint32_t now_ms);  /* performs a requested reboot shortly after replying */

#endif
```

`firmware/core/status.c`:
```c
#include "status.h"

#include <string.h>

#include "stream_server.h"
#include "sys.h"

static stream_server_t srv;
static status_fn app_fn;
static char line[SS_MAX_CLIENTS][80];
static uint8_t len[SS_MAX_CLIENTS];
static int pending;           /* 0 none, 1 bootsel, 2 reboot */
static uint32_t pending_at;
static bool pending_armed;

static void handle(int client, const char *cmd) {
    static char out[768];
    if (!strcmp(cmd, "bootsel")) {
        ss_send(&srv, client, "rebooting to USB bootloader\n");
        pending = 1;
    } else if (!strcmp(cmd, "reboot")) {
        ss_send(&srv, client, "rebooting\n");
        pending = 2;
    } else {
        out[0] = 0;
        app_fn(cmd, out, sizeof out);
        ss_send(&srv, client, out);
    }
}

static void on_rx(stream_server_t *s, int client, const uint8_t *d, uint16_t n, void *arg) {
    (void)s;
    (void)arg;
    for (uint16_t i = 0; i < n; i++) {
        char ch = (char)d[i];
        if (ch == '\r') continue;
        if (ch == '\n') {
            line[client][len[client]] = 0;
            if (len[client]) handle(client, line[client]);
            len[client] = 0;
        } else if (len[client] < sizeof line[0] - 1) {
            line[client][len[client]++] = ch;
        }
    }
}

void status_start(uint16_t port, status_fn fn) {
    app_fn = fn;
    ss_start(&srv, port, NULL, on_rx, NULL);
}

void status_poll(uint32_t now) {
    if (!pending) return;
    if (!pending_armed) {
        pending_armed = true;
        pending_at = now;
        return;
    }
    if (now - pending_at < 300) return;  /* let the reply go out */
    if (pending == 1) sys_bootsel();
    sys_reboot();
}
```

- [ ] **Step 4: Relay main loop**

Replace `firmware/apps/gnss_relay/main.c`:
```c
/* gnss_relay: two LC29H receivers <-> TCP 2101/2102 (3 clients each) + USB CDC 1/2; status on 2100. */
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "net.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"
#include "receiver.h"
#include "ring.h"
#include "status.h"
#include "stream_server.h"
#include "sys.h"
#include "usb_cdc.h"

#define N_RX 2
static const char *const NAME[N_RX] = {"base", "rover"};
static uart_inst_t *const UART[N_RX] = {uart0, uart1};
static const uint TX_PIN[N_RX] = {BASE_TX_PIN, ROVER_TX_PIN};
static const uint RX_PIN[N_RX] = {BASE_RX_PIN, ROVER_RX_PIN};
static const uint16_t TCP_PORT[N_RX] = {BASE_TCP_PORT, ROVER_TCP_PORT};

static uint8_t mem[N_RX][RING_SIZE];
static ring_t ring[N_RX];
static rx_t rx[N_RX];
static stream_server_t srv[N_RX];
static uint32_t scan_cur[N_RX], usb_cur[N_RX], usb_lost[N_RX];
static bool wifi_chip;

static void uart0_irq(void) {
    while (uart_is_readable(uart0)) ring_put(&ring[0], (uint8_t)uart_getc(uart0));
}
static void uart1_irq(void) {
    while (uart_is_readable(uart1)) ring_put(&ring[1], (uint8_t)uart_getc(uart1));
}

static void uart_setup(int i, irq_handler_t handler, uint irq) {
    uart_init(UART[i], RECEIVER_BAUD);
    gpio_set_function(TX_PIN[i], UART_FUNCSEL_NUM(UART[i], TX_PIN[i]));
    gpio_set_function(RX_PIN[i], UART_FUNCSEL_NUM(UART[i], RX_PIN[i]));
    uart_set_fifo_enabled(UART[i], true);
    irq_set_exclusive_handler(irq, handler);
    irq_set_enabled(irq, true);
    uart_set_irq_enables(UART[i], true, false);
}

static void to_receiver(int i, const uint8_t *d, uint32_t n) {
    uart_write_blocking(UART[i], d, n);
    rx_note_client(&rx[i], d, n, sys_now_ms());
}

static void on_client_rx(stream_server_t *s, int client, const uint8_t *d, uint16_t n, void *arg) {
    (void)s;
    (void)client;
    to_receiver((int)(intptr_t)arg, d, n);
}

static void enable_raw(int i, uint32_t now) {
    char cmd[32];
    size_t n = nmea_command(cmd, sizeof cmd, "PAIR432,1");
    uart_write_blocking(UART[i], (const uint8_t *)cmd, n);
    n = nmea_command(cmd, sizeof cmd, "PAIR436,1");
    uart_write_blocking(UART[i], (const uint8_t *)cmd, n);
    rx_mark_enabled(&rx[i], now);
    usb_log("%s: raw output enabled (%lu)\n", NAME[i], (unsigned long)rx[i].n_enables);
}

static void tenths(char *out, size_t cap, uint32_t ms) {
    snprintf(out, cap, "%lu.%lu", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000 / 100));
}

static void status_cmd(const char *line, char *out, size_t cap) {
    if (strcmp(line, "status") != 0) {
        snprintf(out, cap, "commands: status bootsel reboot\n");
        return;
    }
    uint32_t now = sys_now_ms();
    char ip[20] = "-";
    if (wifi_chip) net_ip(ip, sizeof ip);
    size_t n = (size_t)snprintf(out, cap, "uptime %lu s  reset watchdog=%s  wifi %s ssid %s rssi %d dBm  ip %s\n",
                                (unsigned long)(now / 1000), sys_watchdog_reset() ? "yes" : "no",
                                net_up() ? "up" : "down", wifi_chip ? net_ssid() : "-", net_rssi(), ip);
    for (int i = 0; i < N_RX && n < cap; i++) {
        char msm[16] = "never", en[16] = "never";
        if (rx[i].any_msm) tenths(msm, sizeof msm, now - rx[i].last_msm_ms);
        if (rx[i].enabled_once) tenths(en, sizeof en, rx[i].enabled_at_ms);
        n += (size_t)snprintf(out + n, cap - n,
                              "%-5s bytes_in %lu  last_msm %s s  clients %d  usb %s  dropped %lu  "
                              "enables %lu  enabled_at %s s%s\n",
                              NAME[i], (unsigned long)ring_head(&ring[i]), msm, ss_count(&srv[i]),
                              usb_connected((uint8_t)(i + 1)) ? "yes" : "no",
                              (unsigned long)(srv[i].dropped_clients + usb_lost[i]),
                              (unsigned long)rx[i].n_enables, en, rx_silent(&rx[i], now) ? "  SILENT" : "");
    }
}

int main(void) {
    sys_init(WATCHDOG_MS);
    usb_init();
    ring_init(&ring[0], mem[0], RING_SIZE);
    ring_init(&ring[1], mem[1], RING_SIZE);
    rx_init(&rx[0]);
    rx_init(&rx[1]);
    uart_setup(0, uart0_irq, UART0_IRQ);
    uart_setup(1, uart1_irq, UART1_IRQ);

    wifi_chip = net_init();
    if (wifi_chip) {
        for (int i = 0; i < N_RX; i++) ss_start(&srv[i], TCP_PORT[i], &ring[i], on_client_rx, (void *)(intptr_t)i);
        status_start(STATUS_TCP_PORT, status_cmd);
    }

    static uint8_t tmp[512];
    uint32_t last_data_ms = 0;
    for (;;) {
        uint32_t now = sys_now_ms();
        sys_feed();
        usb_task();
        if (wifi_chip) {
            cyw43_arch_poll();
            net_poll(now);
        }
        for (int i = 0; i < N_RX; i++) {
            /* health scan over the new bytes */
            ring_sync(&ring[i], &scan_cur[i]);
            uint32_t n;
            while ((n = ring_peek(&ring[i], scan_cur[i], tmp, sizeof tmp)) > 0) {
                uint32_t before = rx[i].last_msm_ms;
                rx_feed(&rx[i], tmp, n, now);
                if (rx[i].last_msm_ms != before) last_data_ms = now;
                scan_cur[i] += n;
            }
            if (rx_want_enable(&rx[i], now)) enable_raw(i, now);
            if (wifi_chip) ss_pump(&srv[i]);

            /* USB CDC i+1: one more consumer, never blocks */
            uint8_t itf = (uint8_t)(i + 1);
            if (usb_connected(itf)) {
                usb_lost[i] += ring_sync(&ring[i], &usb_cur[i]);
                uint32_t room = usb_write_avail(itf);
                if (room > sizeof tmp) room = sizeof tmp;
                n = ring_peek(&ring[i], usb_cur[i], tmp, room);
                if (n) {
                    usb_cur[i] += usb_write(itf, tmp, n);
                    usb_flush(itf);
                }
                n = usb_read(itf, tmp, sizeof tmp);
                if (n) to_receiver(i, tmp, n);
            } else {
                usb_cur[i] = ring_head(&ring[i]);
            }
        }
        if (wifi_chip) {
            status_poll(now);
            if (!net_up() && net_down_ms(now) > WIFI_REBOOT_MS) {
                usb_log("wifi down > %lu ms: rebooting\n", (unsigned long)WIFI_REBOOT_MS);
                sys_reboot();
            }
            int clients = ss_count(&srv[0]) + ss_count(&srv[1]);
            sys_led(!net_up() ? LED_NO_WIFI : clients ? LED_STREAMING : LED_WIFI_IDLE, now, last_data_ms);
        }
    }
}
```

**Note on `net_down_ms` at boot:** `down_since_ms` starts at 0, so a Pico that never joins WiFi reboots after 10 minutes of uptime, which is intended.

In `firmware/CMakeLists.txt`, replace the `target_sources(fw_core ...)` block and the `add_executable` line:
```cmake
target_sources(fw_core INTERFACE
  ${CMAKE_CURRENT_LIST_DIR}/core/usb_cdc.c
  ${CMAKE_CURRENT_LIST_DIR}/core/usb_descriptors.c
  ${CMAKE_CURRENT_LIST_DIR}/core/sys.c
  ${CMAKE_CURRENT_LIST_DIR}/core/ring.c
  ${CMAKE_CURRENT_LIST_DIR}/core/net.c
  ${CMAKE_CURRENT_LIST_DIR}/core/stream_server.c
  ${CMAKE_CURRENT_LIST_DIR}/core/status.c)
```
```cmake
add_executable(gnss_relay apps/gnss_relay/main.c apps/gnss_relay/receiver.c)
```
and append strict warnings for our own sources only:
```cmake

# Strict warnings for our own sources only (SDK sources are compiled into the same target).
file(GLOB FW_OWN_SOURCES ${CMAKE_CURRENT_LIST_DIR}/core/*.c ${CMAKE_CURRENT_LIST_DIR}/apps/*/*.c)
set_source_files_properties(${FW_OWN_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wno-unused-parameter")
```

- [ ] **Step 5: Build and re-run the host tests**

Run: `scripts/build_firmware.sh && scripts/test_firmware.sh`
Expected: build succeeds with no warnings from `firmware/` sources; image size printed, under 1 MB; host tests `0 failures`.

- [ ] **Step 6: Commit**

```bash
git add firmware/
git status --short firmware/secrets.h   # must print nothing
git commit -m "firmware: WiFi/mDNS, TCP stream servers, status port and the gnss_relay main loop

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 4: capture.py from TCP, and the hardware tests

**Files:**
- Modify: `tools/capture.py` (`worker`, `enable_msm`, usage text)
- Create: `tests/test_capture_tcp.py`, `tests/test_relay_hw.py`

**Interfaces:**
- Consumes: `compass.io.open_stream(url)` (`.fileno()`, `.read_some()`, `.write()`), `gnsslog.iter_frames`, `gnsslog.nmea`.
- Produces: `capture.py` accepting `tcp://host:port`, `serial:///dev/...`, or a bare device path for `--base` and `--rover`.

- [ ] **Step 1: Write the failing capture test**

`tests/test_capture_tcp.py`:
```python
"""capture.py must record from tcp:// sources (the WiFi relay) exactly what the server sends."""
import pathlib, socket, subprocess, sys, threading

ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-09_static-north_30s"


def serve(data: bytes):
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    got = []

    def run():
        conn, _ = srv.accept()
        conn.settimeout(0.5)
        conn.sendall(data)
        try:
            got.append(conn.recv(1024))   # the enable commands capture.py sends
        except OSError:
            pass
        conn.close()
        srv.close()

    threading.Thread(target=run, daemon=True).start()
    return srv.getsockname()[1], got


def test_capture_records_tcp_streams(tmp_path):
    base, rover = (DS / "base.rtcm3").read_bytes(), (DS / "rover.rtcm3").read_bytes()
    pb, got_b = serve(base)
    pr, _ = serve(rover)
    out = tmp_path / "run"
    r = subprocess.run([sys.executable, str(ROOT / "tools/capture.py"), str(out), "4",
                        "--base", f"tcp://127.0.0.1:{pb}", "--rover", f"tcp://127.0.0.1:{pr}"],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    assert (out / "base.rtcm3").read_bytes() == base
    assert (out / "rover.rtcm3").read_bytes() == rover
    assert got_b and b"$PAIR432,1*22" in got_b[0]
```

Run: `python3 -m pytest tests/test_capture_tcp.py -q -p no:asyncio`
Expected: FAIL. `serial` can't open a `tcp://` URL, so the output files are empty or the run errors.

- [ ] **Step 2: Make capture.py use compass.io streams**

In `tools/capture.py`, replace the import block, `enable_msm` and `worker` with:
```python
import argparse, datetime, json, pathlib, re, select, sys, threading, time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT))
import gnsslog  # noqa: E402
from compass import io as cio  # noqa: E402

GGA = re.compile(rb"\$GNGGA,[^,]*,[^,]*,[^,]*,[^,]*,[^,]*,(\d),(\d+)")
ACK = re.compile(rb"\$PAIR001,(43[26]),(\d)")


def open_port(port):
    return cio.open_stream(port if "://" in port else f"serial://{port}")


def enable_msm(s):
    for body in ("PAIR432,1", "PAIR436,1"):
        s.write(gnsslog.nmea(body))
        time.sleep(0.3)


def worker(port, path, secs, st):
    s = open_port(port)
    with open(path, "wb", buffering=0) as f:
        enable_msm(s)
        end, tail = time.time() + secs, b""
        while time.time() < end:
            select.select([s.fileno()], [], [], 0.2)
            try:
                chunk = s.read_some()
            except ConnectionError:
                break
            if not chunk:
                continue
            f.write(chunk)
            tail = (tail + chunk)[-8192:]
            for m in ACK.finditer(tail):
                st["acks"][m.group(1).decode()] = m.group(2).decode()
            g = GGA.findall(tail)
            if g:
                st["fix"], st["sats"] = g[-1][0].decode(), int(g[-1][1])
            st["bytes"] += len(chunk)
```
and change the usage line in the docstring to:
```
Usage: capture.py OUT SECONDS --base PORT --rover PORT [--baseline 0.893]
       PORT is a device (/dev/ttyACM1), serial:///dev/ttyACM1, or tcp://gnss-compass.local:2101
```

Run: `python3 -m pytest tests/test_capture_tcp.py -q -p no:asyncio`
Expected: PASS

- [ ] **Step 3: Hardware tests**

`tests/test_relay_hw.py`:
```python
"""Relay hardware tests. Run with the relay flashed, both receivers powered and outdoors or at a window:
    GNSS_RELAY_HOST=gnss-compass.local python3 -m pytest tests/test_relay_hw.py -v -p no:asyncio
USB test additionally needs GNSS_RELAY_USB_BASE (e.g. /dev/serial/by-id/usb-gps_compass_GNSS_relay_...-if02).
"""
import os, select, socket, time

import pytest

import gnsslog
from compass import io as cio
from compass.orbits import EphStore

HOST = os.environ.get("GNSS_RELAY_HOST")
pytestmark = pytest.mark.skipif(not HOST, reason="set GNSS_RELAY_HOST to run relay hardware tests")
MSM = (1077, 1097, 1127)


def read_for(socks, secs):
    bufs = {s: b"" for s in socks}
    end = time.time() + secs
    while time.time() < end:
        r, _, _ = select.select(list(socks), [], [], 0.2)
        for s in r:
            bufs[s] += s.recv(65536)
    return [bufs[s] for s in socks]


def frames(buf, types=MSM):
    return [fr for _, mt, fr in gnsslog.iter_frames(buf) if mt in types]


def test_both_ports_stream_msm7():
    for port in (2101, 2102):
        with socket.create_connection((HOST, port), timeout=10) as s:
            buf, = read_for([s], 5)
        gps = frames(buf, (1077,))
        assert len(gps) >= 4, (port, len(buf))


def test_three_clients_get_identical_bytes():
    socks = [socket.create_connection((HOST, 2101), timeout=10) for _ in range(3)]
    try:
        bufs = read_for(socks, 6)
    finally:
        for s in socks:
            s.close()
    sets = [set(frames(b, (1077,))[1:-1]) for b in bufs]
    common = sets[0] & sets[1] & sets[2]
    assert len(common) >= 3
    assert sets[0] == sets[1] == sets[2]


def test_command_round_trip():
    with socket.create_connection((HOST, 2101), timeout=10) as s:
        s.sendall(gnsslog.nmea("PQTMVERNO"))
        buf, = read_for([s], 3)
    assert b"$PQTMVERNO," in buf


def test_status_port():
    with socket.create_connection((HOST, 2100), timeout=10) as s:
        s.sendall(b"status\n")
        buf, = read_for([s], 1.5)
    text = buf.decode(errors="replace")
    assert "wifi up" in text and text.count("bytes_in") == 2 and "SILENT" not in text


def test_relay_reenables_raw_output():
    with socket.create_connection((HOST, 2101), timeout=10) as s:
        s.sendall(gnsslog.nmea("PAIR432,0"))
        buf, = read_for([s], 4)
        assert not frames(buf[len(buf) // 2:], (1077,)), "receiver did not stop MSM output"
        t0, resumed = time.time(), None
        while time.time() - t0 < 25:
            b, = read_for([s], 1)
            if frames(b, (1077,)):
                resumed = time.time() - t0
                break
    assert resumed is not None and resumed < 20, resumed


def test_solver_pairs_every_epoch_over_wifi():
    store = EphStore()
    pairs, t0 = [], time.time()
    for b, r in cio.live(f"tcp://{HOST}:2101", f"tcp://{HOST}:2102", store):
        pairs.append(b.tow_ms)
        if time.time() - t0 > 120:
            break
    steps = [y - x for x, y in zip(pairs, pairs[1:])]
    assert len(pairs) >= 110 and all(st == 1000 for st in steps), (len(pairs), set(steps))


@pytest.mark.skipif(not os.environ.get("GNSS_RELAY_USB_BASE"), reason="set GNSS_RELAY_USB_BASE")
def test_usb_matches_tcp_and_takes_commands():
    usb = cio.open_stream(f"serial://{os.environ['GNSS_RELAY_USB_BASE']}")
    with socket.create_connection((HOST, 2101), timeout=10) as s:
        ub, tb, end = b"", b"", time.time() + 6
        while time.time() < end:
            r, _, _ = select.select([s, usb.fileno()], [], [], 0.2)
            if s in r:
                tb += s.recv(65536)
            if usb.fileno() in r:
                ub += usb.read_some()
    common = set(frames(ub, (1077,))) & set(frames(tb, (1077,)))
    assert len(common) >= 3
    usb.write(gnsslog.nmea("PQTMVERNO"))
    reply, end = b"", time.time() + 3
    while time.time() < end:
        select.select([usb.fileno()], [], [], 0.2)
        reply += usb.read_some()
    assert b"$PQTMVERNO," in reply
```

Run (no relay yet): `python3 -m pytest tests/test_relay_hw.py tests/test_capture_tcp.py -q -p no:asyncio`
Expected: hardware tests skipped, capture test passes.

- [ ] **Step 4: Commit**

```bash
git add tools/capture.py tests/test_capture_tcp.py tests/test_relay_hw.py
git commit -m "capture.py records from tcp:// sources; relay hardware tests

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 5: Flash, run the hardware tests, document

**Files:**
- Create (local only, gitignored): `firmware/secrets.h` with the real credentials
- Modify: `docs/hardware.md`, `README.md`, `docs/decisions.md` (sub-project 3 status)

- [ ] **Step 1: Real secrets and build**

Write `firmware/secrets.h` from `secrets.example.h` with two entries: a placeholder for the user's home network first
(`"HOME-SSID", "HOME-PASSWORD"`), then the boat network the user gave in chat. Do not echo the file. Ask the user to
edit the home entry themselves; do not ask for that password in chat. Only build once they say it's done. Then check that git ignores it, and build:
```bash
git check-ignore -q firmware/secrets.h && echo ignored
scripts/build_firmware.sh
```
Expected: `ignored`, and the build succeeds.

- [ ] **Step 2: Flash (needs the user)**

The user holds BOOTSEL while plugging in the Pico. Then:
```bash
dev=$(lsblk -rno NAME,LABEL | awk '$2=="RPI-RP2"{print "/dev/"$1}')
m=$(lsblk -no MOUNTPOINT "$dev"); [ -n "$m" ] || { udisksctl mount -b "$dev" >/dev/null; m=$(lsblk -no MOUNTPOINT "$dev"); }
cp build/firmware/gnss_relay.uf2 "$m/" && sync
```
Expected: within about 10 s, `ls /dev/serial/by-id/ | grep -i relay` lists three interfaces (`if00`, `if02`, `if04`), and the log port (`if00`) prints `wifi up on <home network>, ip ..., gnss-compass.local`.

- [ ] **Step 3: Hardware tests**

```bash
getent hosts gnss-compass.local || avahi-resolve -n gnss-compass.local
GNSS_RELAY_HOST=gnss-compass.local GNSS_RELAY_USB_BASE=$(ls /dev/serial/by-id/*GNSS_relay*-if02) \
  python3 -m pytest tests/test_relay_hw.py -v -p no:asyncio
```
Expected: 7 passed. If mDNS doesn't resolve on this laptop (nss-mdns not installed), use the IP from the log port as `GNSS_RELAY_HOST` and note it in hardware.md.

Then run the manual checklist and record the results in `docs/findings.md`:
1. Turn the WiFi access point off for 30 s and back on. Clients reconnect, `status` shows wifi up, and `reset watchdog=no`.
   With a second network in the list, turn the first one off for longer: the relay should join the second within about a minute, and `status` shows its name.
2. Pull the rover's V wire for 10 s and restore it. `status` shows the rover `SILENT` while it's off, then `enables` goes up by one and MSM resumes.
3. Overnight: `tools/capture.py build/relay-soak 28800 --base tcp://gnss-compass.local:2101 --rover tcp://gnss-compass.local:2102 --note "relay soak"`. Then `tools/solve.py build/relay-soak` should show no missing epochs beyond WiFi outages.

- [ ] **Step 4: Documentation**

In `docs/hardware.md`, after the "Pico W as a dual USB-serial bridge" section, add:
```markdown
## Pico W relay firmware (replaces the USB bridge)

Source in `firmware/` (spec: `docs/superpowers/specs/2026-12-10-pico-relay-design.md`). Wiring is unchanged.

- Build: `scripts/build_firmware.sh` (fetches Pico SDK 2.3.1 into `third_party/` on first use). Needs
  `firmware/secrets.h` (copy `secrets.example.h`; gitignored).
- Flash: hold BOOTSEL while plugging in, or `printf 'bootsel\n' | nc gnss-compass.local 2100`, then copy
  `build/firmware/gnss_relay.uf2` onto `RPI-RP2`.
- Network: TCP 2101 base, 2102 rover (up to 3 clients each, two-way), 2100 status (`status`, `bootsel`,
  `reboot`). Hostname `gnss-compass.local`.
- USB: three serial ports. Stable names are `/dev/serial/by-id/*GNSS_relay*-if00` (log), `-if02` (base) and
  `-if04` (rover).
- LED: slow blink = no WiFi; double blink = WiFi up, no clients; mostly on = streaming.
- Back to the plain USB bridge: flash `uart-bridge-pico_w.uf2` (above).
```

In `README.md` "Common tasks", add:
```sh
# Relay firmware (Pico W): build, then flash build/firmware/gnss_relay.uf2 (see docs/hardware.md)
scripts/build_firmware.sh
tools/solve.py --base tcp://gnss-compass.local:2101 --rover tcp://gnss-compass.local:2102
```

In `docs/decisions.md`, change the sub-project 3 status cell to `**Done**: firmware/ (spec linked)`.

- [ ] **Step 5: Full test run and commit**

Run: `python3 -m pytest -q -p no:asyncio`
Expected: all pass. The hardware tests are skipped unless the environment variables are set.

```bash
git add docs/hardware.md README.md docs/decisions.md docs/findings.md
git status --short firmware/secrets.h   # must print nothing
git commit -m "Relay firmware: hardware test results and documentation

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```
