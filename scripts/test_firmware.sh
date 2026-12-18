#!/usr/bin/env bash
# Compile and run the firmware's host unit tests (pure logic; no Pico SDK needed).
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT="$ROOT/build/firmware-tests"
mkdir -p "$OUT"
CFLAGS=(-std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer
        -I"$ROOT/firmware/core" -I"$ROOT/firmware/apps/gnss_relay")
A="$ROOT/firmware/apps/gnss_relay"
cc "${CFLAGS[@]}" "$ROOT/firmware/core/ring.c" "$A/receiver.c" "$ROOT/firmware/tests/test_core.c" -o "$OUT/test_core"
cc "${CFLAGS[@]}" -DVECTORS="\"$ROOT/tests/vectors\"" "$A/rawimu.c" "$A/ahrs.c" "$A/magcal.c" "$A/clockfit.c" \
   "$A/commands.c" "$A/skdelta.c" "$ROOT/firmware/core/settings.c" "$ROOT/firmware/tests/test_imu.c" -lm -o "$OUT/test_imu"
F="$ROOT/firmware/fusion"
cc "${CFLAGS[@]}" -I"$F" -DVECTORS="\"$ROOT/tests/vectors\"" "$F/fx_search.c" "$ROOT/firmware/tests/test_search.c" \
   -lm -o "$OUT/test_search"
cc "${CFLAGS[@]}" -I"$F" -DVECTORS="\"$ROOT/tests/vectors\"" "$F/fx_search.c" "$F/fx_lsq.c" "$F/fx_track.c" \
   "$F/fx_solver.c" "$ROOT/firmware/tests/test_solver.c" -lm -o "$OUT/test_solver"
cc "${CFLAGS[@]}" -I"$F" -DVECTORS="\"$ROOT/tests/vectors\"" "$F/fx_search.c" "$F/fx_lsq.c" "$F/fx_track.c" \
   "$F/fx_solver.c" "$F/fx_rtcm.c" "$F/fx_orbit.c" "$F/fx_rx.c" "$F/fx_epoch.c" "$F/fx_compass.c" \
   "$ROOT/firmware/tests/test_rx.c" -lm -o "$OUT/test_rx"
cc "${CFLAGS[@]}" -I"$F" "$F/fx_search.c" "$F/fx_lsq.c" "$F/fx_track.c" "$F/fx_solver.c" "$F/fx_filter.c" \
   "$F/fx_fusion.c" "$ROOT/firmware/tests/test_fusion.c" -lm -o "$OUT/test_fusion"
# the whole chain on a recording (tests/test_fx_chain.py runs it; it needs data/)
cc "${CFLAGS[@]}" -I"$F" "$F/fx_search.c" "$F/fx_lsq.c" "$F/fx_track.c" "$F/fx_solver.c" "$F/fx_rtcm.c" \
   "$F/fx_orbit.c" "$F/fx_rx.c" "$F/fx_epoch.c" "$F/fx_compass.c" "$F/fx_filter.c" "$F/fx_fusion.c" "$F/fx_node.c" \
   "$ROOT/firmware/tests/test_chain.c" -lm -o "$OUT/test_chain"
"$OUT/test_core"
"$OUT/test_imu"
"$OUT/test_search"
"$OUT/test_solver"
"$OUT/test_rx"
