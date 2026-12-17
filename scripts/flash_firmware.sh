#!/usr/bin/env bash
# Flash a firmware image onto the Pico over USB, without the BOOTSEL button: a 1200-baud touch on the running
# firmware's first serial port reboots it into the bootloader (gnss_relay: its log port; apps on the SDK's USB stdio,
# such as search_bench: their only port), then the image is copied onto the bootloader's RPI-RP2 drive, which
# starts it. A Pico already in BOOTSEL is flashed directly.
#   scripts/flash_firmware.sh [build/firmware/gnss_relay.uf2] [serial port]
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
UF2=${1:-$ROOT/build/firmware/gnss_relay.uf2}
PORT=${2:-}
DISK=/dev/disk/by-label/RPI-RP2
[ -f "$UF2" ] || { echo "no $UF2" >&2; exit 1; }

if [ ! -e "$DISK" ]; then
  if [ -z "$PORT" ]; then
    PORT=$(ls /dev/serial/by-id/usb-gps_compass_GNSS_relay_*-if00 /dev/serial/by-id/usb-Raspberry_Pi_Pico*-if00 \
           2>/dev/null | head -n 1 || true)
  fi
  [ -n "$PORT" ] || { echo "no Pico serial port found; hold BOOTSEL while plugging in, then re-run" >&2; exit 1; }
  echo "1200-baud touch on $PORT"
  stty -F "$PORT" 1200 || true
  for _ in $(seq 50); do [ -e "$DISK" ] && break; sleep 0.2; done
  [ -e "$DISK" ] || { echo "the Pico did not enter BOOTSEL (old firmware without the 1200-baud touch?)" >&2; exit 1; }
fi

DEV=$(readlink -f "$DISK")
MNT=$(findmnt -n -o TARGET "$DEV" || true)
if [ -z "$MNT" ]; then
  udisksctl mount -b "$DEV" >/dev/null
  MNT=$(findmnt -n -o TARGET "$DEV")
fi
echo "copying $(basename "$UF2") to $MNT"
cp "$UF2" "$MNT/"
sync
echo "done: the Pico restarts into the new image"
