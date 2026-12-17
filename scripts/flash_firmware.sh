#!/usr/bin/env bash
# Flash a firmware image onto the Pico over USB, without the BOOTSEL button: a 1200-baud touch on the running
# firmware's first serial port reboots it into the bootloader (gnss_relay: its log port; apps on the SDK's USB stdio,
# such as search_bench: their only port), then picotool loads the image and starts it.
#   scripts/flash_firmware.sh [build/firmware/gnss_relay.uf2] [serial port]
# A Pico already in BOOTSEL is flashed directly.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
UF2=${1:-$ROOT/build/firmware/gnss_relay.uf2}
PORT=${2:-}
PICOTOOL=$(command -v picotool || echo "$ROOT/build/firmware/_deps/picotool/picotool")
[ -x "$PICOTOOL" ] || { echo "no picotool: run scripts/build_firmware.sh first" >&2; exit 1; }
[ -f "$UF2" ] || { echo "no $UF2" >&2; exit 1; }

in_bootsel() { "$PICOTOOL" info >/dev/null 2>&1; }

if ! in_bootsel; then
  if [ -z "$PORT" ]; then
    PORT=$(ls /dev/serial/by-id/usb-gps_compass_GNSS_relay_*-if00 /dev/serial/by-id/usb-Raspberry_Pi_Pico*-if00 \
           2>/dev/null | head -n 1 || true)
  fi
  [ -n "$PORT" ] || { echo "no Pico serial port found; hold BOOTSEL while plugging in, then re-run" >&2; exit 1; }
  echo "1200-baud touch on $PORT"
  stty -F "$PORT" 1200 || true
  for _ in $(seq 50); do in_bootsel && break; sleep 0.2; done
  in_bootsel || { echo "the Pico did not enter BOOTSEL (old firmware without the 1200-baud touch?)" >&2; exit 1; }
fi
"$PICOTOOL" load -x "$UF2"
