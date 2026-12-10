# Hardware and wiring

## Receivers

Two LC29H(AA) breakout boards. Header pins: `P T2 R2 R1 T1 G V`.

- `T1`/`R1`: UART1 at 115200, the NMEA, command and RTCM port. This is the one to use.
- `V`: powering it from the Pico's 3V3(OUT) (pin 36) works. The red LED lights solid when powered, and the green LED blinks once there's a fix.
- `P`: PPS, not used yet.

## Pico W as a dual USB-serial bridge

Firmware: [Noltari/pico-uart-bridge](https://github.com/Noltari/pico-uart-bridge) v5.0,
`uart-bridge-pico_w.uf2` (stock). Flash it by holding BOOTSEL while plugging in, then copying the `.uf2` file onto the
`RPI-RP2` drive.

| Pico W pin | Receiver #1 (base) | Pico W pin | Receiver #2 (rover) |
|---|---|---|---|
| 21 GP16 (UART0 TX) | R1 | 6 GP4 (UART1 TX) | R1 |
| 22 GP17 (UART0 RX) | T1 | 7 GP5 (UART1 RX) | T1 |
| GND | G | GND | G |
| 36 3V3(OUT) | V | 36 3V3(OUT) | V |

UART0 shows up as the first `ttyACM` device and UART1 as the second. The numbers change if a stale process holds the
old ports (for example `ttyACM2`/`ttyACM3`).

Notes:

- On the RP2040, GP0 can only be UART TX and GP1 only RX, so swapped wires can't be fixed in firmware.
- In v5.0 the CMake pin-override option is broken: it sets `BRIDGE_*`, but the code reads `BOARD_*`. To move
  pins, build with `CFLAGS="-DBOARD_UART0_TX_PIN=0 -DBOARD_UART0_RX_PIN=1"`. Don't use `CMAKE_C_FLAGS`,
  which drops `-mcpu=cortex-m0plus`.
- The Pico W's LED is driven by the wireless chip, so a flashing LED means user firmware is running. In BOOTSEL mode it stays off.

## Pico W relay firmware (replaces the USB bridge)

Source in `firmware/` (spec: `docs/superpowers/specs/2026-12-10-pico-relay-design.md`). Wiring is unchanged.

- Build: `scripts/build_firmware.sh` (fetches Pico SDK 2.3.1 into `third_party/` on first use, and builds its own
  picotool if none is installed). Needs `firmware/secrets.h`: copy `secrets.example.h` and fill in up to 4 WiFi
  networks and the country (`CYW43_COUNTRY_SWEDEN` here). It's gitignored.
- Flash: hold BOOTSEL while plugging in, or send `bootsel` to port 2100, then copy
  `build/firmware/gnss_relay.uf2` onto `RPI-RP2`.
- Network: TCP 2101 base, 2102 rover (up to 3 clients each, two-way), 2100 status (`status`, `bootsel`,
  `reboot`). Hostname `gnss-compass.local` via mDNS.
- This laptop has no `.local` resolver (no avahi/nss-mdns), so use the relay's IP; the `status` line shows it,
  and so does a direct mDNS query. On the Pi, install `avahi-daemon` + `libnss-mdns`, or give the relay a DHCP
  reservation.
- USB: three serial ports. Stable names are `/dev/serial/by-id/usb-gps_compass_GNSS_relay_<serial>-if00` (log),
  `-if02` (base) and `-if04` (rover). The log port only shows events (WiFi up/down, raw-output enables).
- LED: slow blink = no WiFi; double blink = WiFi up, no clients; mostly on = streaming.
- Back to the plain USB bridge: flash `uart-bridge-pico_w.uf2` (above).

## Host

- Arch Linux: install `kernel-modules-hook`. Otherwise a kernel upgrade without a reboot leaves `cdc_acm`
  unloadable and the bridge won't enumerate.
- The serial devices are group `uucp`.
