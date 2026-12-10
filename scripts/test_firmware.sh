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
