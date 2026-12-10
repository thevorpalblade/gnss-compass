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

## Host

- Arch Linux: install `kernel-modules-hook`. Otherwise a kernel upgrade without a reboot leaves `cdc_acm`
  unloadable and the bridge won't enumerate.
- The serial devices are group `uucp`.
