# Pico WiFi relay: design (sub-project 3)

Status: approved in conversation 2026-12-10, pending review of this document.
Background: [decisions.md](../../decisions.md) (deployment, why a relay), [hardware.md](../../hardware.md)
(wiring), [heading solver spec](2026-12-10-heading-solver-design.md) (the consumer).

## Goal

Firmware for the Pico W on the antenna rod that serves both LC29H(AA) receivers' raw byte streams over WiFi
(TCP) and USB, two-way, unattended for months. **Done when** this laptop runs

```sh
tools/solve.py --base tcp://gnss-compass.local:2101 --rover tcp://gnss-compass.local:2102
```

with no USB cable, and the hardware test suite below passes.

## Scope

- **In:** a shared firmware core and the `gnss_relay` program.
- **Next, separate design:** `sensor_node`, a second Pico W in a magnetically quiet spot reading the
  Pololu AltIMU-10 v6 (LSM6DSO gyro/accelerometer, LIS3MDL magnetometer, LPS22DF barometer) over I²C. It reuses
  the core unchanged. Its open questions (where fusion runs, data format and rate, timestamping against GPS time,
  compass calibration, whether pressure goes straight to SignalK) are deliberately not decided here.
- **Out:** WiFi firmware updates (USB only for now; see "Later"), SignalK (the Pi service, sub-project 4,
  publishes finished values; raw receiver data has no meaning in SignalK).

## Decisions

| Topic | Decision |
|---|---|
| Language / SDK | C, Pico SDK **2.3.1**, pinned into `third_party/pico-sdk` by a script (the laptop's `~/pico` 1.5.1 is left alone) |
| Structure | One main loop, lwIP raw API in polling mode, no RTOS |
| Network | Joins the first reachable network from a list in `secrets.h` (up to 4, e.g. home for development and the boat); hostname `gnss-compass` via mDNS; DHCP (a router reservation is the fallback) |
| Ports | TCP 2101 base, 2102 rover, 2100 status |
| Clients | Up to 3 TCP clients per receiver port, plus USB; all get every byte; anything any client sends goes to the receiver |
| USB | Three CDC serial ports: log, base, rover |
| Updates | USB (BOOTSEL, or the `bootsel` command on port 2100). Keep WiFi updates possible later |
| Secrets | `firmware/secrets.h`, gitignored: the network list (names and passwords); `secrets.example.h` committed with placeholders |

## Structure

```
firmware/
  CMakeLists.txt            one build; produces gnss_relay.uf2 (sensor_node.uf2 later)
  config.h                  pins, ports, buffer sizes, timeouts
  core/                     shared library
    net.c/h                 WiFi join + reconnect with backoff, mDNS, RSSI
    stream_server.c/h       one TCP port: up to 3 clients, per-client read position, data from clients to app
    ring.c/h                byte ring buffer, single producer / single consumer
    usb_cdc.c/h             3 CDC interfaces (TinyUSB descriptors), log on CDC 0
    status.c/h              status port: line commands
    sys.c/h                 watchdog, LED patterns, reset reason
  apps/gnss_relay/
    main.c                  main loop: 2 UARTs <-> 2 stream servers + USB CDC 1/2
    receiver.c/h            raw-output enable at boot, MSM7 presence scan, re-enable / silent detection
  tests/                    host-compiled unit tests of the pure logic (no SDK)
  secrets.example.h / secrets.h
scripts/fetch_pico_sdk.sh   SDK 2.3.1 + submodules into third_party/pico-sdk
scripts/build_firmware.sh   cmake + ninja for PICO_BOARD=pico_w -> build/firmware/gnss_relay.uf2
scripts/test_firmware.sh    builds and runs firmware/tests with the host compiler
```

Pure logic (ring buffer, per-client positions, MSM7 frame scanner, receiver-check timing, command interleave
rule) lives in files with no SDK or lwIP dependency, so it compiles and is tested on the host.

## Data flow

```
UART0 (GP16/17, base)  --IRQ--> ring 16 KB --> stream_server :2101 --> up to 3 TCP clients
                                          \--> USB CDC 1
UART1 (GP4/5,  rover)  --IRQ--> ring 16 KB --> stream_server :2102 --> up to 3 TCP clients
                                          \--> USB CDC 2
TCP clients / USB CDC --------------------------> UART TX (receiver commands)
status :2100 (TCP, text)                           USB CDC 0: log
```

- UART RX is interrupt-driven into a 16 KB ring per receiver (about 6 s at 2.7 KB/s).
- Each consumer (TCP client or USB port) has its own read position. A slow consumer drops only its own oldest
  data; a TCP client more than one ring behind is disconnected. New clients start at live data.
- USB is non-blocking: if no host reads a CDC port, its data is dropped and nothing else is slowed.
- Bytes are passed unchanged. The relay never parses or alters the stream except for the read-only scan below.

## Behaviour over time

**Boot:** start the 8 s hardware watchdog, USB, both UARTs at 115200 (buffering from the first moment); start
the WiFi join in the background; after about 2 s send `$PAIR432,1` and `$PAIR436,1` to both receivers.

**Receiver checks (per port):**
- A read-only scan of the passing bytes for RTCM3 frames (0xD3) records when the last MSM7 frame (1077, 1097,
  1127) arrived. No decoding.
- Bytes arriving but no MSM7 for 5 s: re-send both enable commands, at most every 10 s (the receiver was
  power-cycled; it does not save the setting).
- No bytes at all for 5 s: report the receiver as `silent` on the status port; keep trying.
- The relay injects its own commands only when no client is part-way through a line to that receiver
  (last byte forwarded from any client was `\n`, or none for 1 s).

**WiFi:**
- Short stalls: TCP connections survive; the rings cover the gap.
- Link lost: clients are dropped; rings keep filling (oldest overwritten); rejoin with backoff 1 s to 30 s.
- Several networks: try the last one that worked first, then the others in list order; a join that fails or takes
  more than 30 s moves to the next. The backoff applies after a full pass through the list.
- Not connected to any network for 10 minutes: reboot (clears stuck WiFi-chip state).
- Consumers reconnect themselves. The Pi service (sub-project 4) needs a reconnect loop; `compass.io.live`
  currently raises on a closed stream.

**Watchdog:** fed once per main-loop pass; 8 s timeout. The status port reports whether the last reset was a
watchdog reset.

**LED:** slow blink = no WiFi; double blink = WiFi up, no TCP clients; mostly on with a short blip per second of
received data = streaming.

**Status port 2100** (one line in, one or more lines out):

```
> status
uptime 12345 s  reset watchdog=no  wifi up ssid boat-net rssi -61 dBm  ip 192.168.1.47
base  bytes_in 3.1M  last_msm 0.4 s  clients 2  usb yes  dropped 0  enabled_at 2.1 s
rover bytes_in 3.0M  last_msm 0.4 s  clients 1  usb no   dropped 0  enabled_at 2.1 s
> bootsel
rebooting to USB bootloader
> reboot
```

## USB

Three CDC interfaces: 0 log, 1 base, 2 rover. On Linux they enumerate as consecutive `ttyACM` devices;
stable names are under `/dev/serial/by-id/` (they include the interface number, e.g. `...-if02`), documented
for the Pi. USB data ports behave like one more client of each receiver port (same bytes, same two-way rule).
Existing tools work unchanged with `serial://` URLs.

## Testing

**Host unit tests** (`scripts/test_firmware.sh`, also run from pytest and skipped if no host C compiler):
ring wrap and overflow; per-client positions and slow-client disconnect; MSM7 scan with frames split across
reads and false 0xD3 bytes; receiver-check timing (re-enable, silent, rate limit); the command interleave rule.

**Hardware tests** (pytest, run only when `GNSS_RELAY_HOST` is set, e.g. `gnss-compass.local`):
1. Both TCP ports deliver CRC-valid RTCM3 with MSM7 at 1 Hz.
2. Three clients on one port receive identical bytes.
3. `$PQTMVERNO` sent over TCP returns the firmware version.
4. Recovery: a client sends `$PAIR432,0`; the relay re-enables raw output within 15 s.
5. `tools/solve.py` over WiFi for 2 minutes: every epoch paired, no gaps.
6. USB CDC 1/2 carry the same bytes as TCP 2101/2102, and a command sent over USB gets its reply.
7. Manual checklist: WiFi off 30 s and back; pull a receiver's power wire and restore it.
8. Soak: `tools/capture.py` extended to record from `tcp://` URLs; one overnight recording over WiFi.

## Build and flash

- `scripts/fetch_pico_sdk.sh` then `scripts/build_firmware.sh`. The build stops with a clear message if
  `firmware/secrets.h` is missing.
- Flash: hold BOOTSEL while plugging in (or send `bootsel` to port 2100), then copy
  `build/firmware/gnss_relay.uf2` onto the `RPI-RP2` drive.
- Wired fallback without this firmware: the stock `pico-uart-bridge` (see hardware.md).

## Later

- **WiFi firmware updates:** keep the image well under half of the 2 MB flash so an A/B layout with rollback
  can be added without reworking the build.
- **Sensor node:** its own design, on this core.
- **PPS:** the receivers' PPS pins are not used by the relay; the sensor node design may want GPS-time
  timestamps and can revisit this.
