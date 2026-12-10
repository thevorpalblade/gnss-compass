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
