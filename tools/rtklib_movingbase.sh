#!/usr/bin/env bash
# Post-process a dataset with RTKLIB moving-baseline and summarise the solution.
# Usage: tools/rtklib_movingbase.sh DATASET [LAST_N_SECONDS]
#   outputs go to build/<dataset path relative to data/>/
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
ds=$(cd "$1" && pwd); last=${2:-0}
rel=${ds#"$ROOT/data/"}
out="$ROOT/build/$rel"
RNX2RTKP="$ROOT/third_party/RTKLIB/app/consapp/rnx2rtkp/gcc/rnx2rtkp"
baseline=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['baseline_m'])" "$ds/meta.json")

python3 "$ROOT/tools/prepare.py" "$ds" "$out"
"$RNX2RTKP" -k "$ROOT/config/movingbase.conf" -o "$out/movingbase.pos" \
    "$out/rover.obs" "$out/base.obs" "$out/base.nav" "$out/rover.nav" >/dev/null 2>&1
python3 "$ROOT/tools/summarise.py" "$out/movingbase.pos" --baseline "$baseline" --last "$last"
