#!/usr/bin/env bash
# Live RTKLIB moving-baseline. Enables MSM7 on both receivers, then runs rtkrcv in the
# foreground (Ctrl-C to stop). Solutions + raw logs go to build/live/<UTC timestamp>/,
# which is a ready-made dataset folder (base.rtcm3, rover.rtcm3) once you add meta.json.
# Output: build/live/<timestamp>/live.pos (RTKLIB format). The live heading view now uses
# the new solver instead: tools/compass_view.py --base ... --rover ...
#
# Usage: tools/run_live.sh BASE_PORT ROVER_PORT        e.g. ttyACM2 ttyACM3
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
base=${1:?base port, e.g. ttyACM0}; rover=${2:?rover port, e.g. ttyACM1}
base=${base#/dev/}; rover=${rover#/dev/}
RTKRCV="$ROOT/third_party/RTKLIB/app/consapp/rtkrcv/gcc/rtkrcv"
[ -x "$RTKRCV" ] || { echo "missing $RTKRCV; run scripts/build_rtklib.sh" >&2; exit 1; }

run="$ROOT/build/live/$(date -u +%Y-%m-%dT%H%M%SZ)"
mkdir -p "$run"
{ cat "$ROOT/config/movingbase.conf"
  sed -e "s#@RUN_DIR@#$run#g" -e "s#@BASE_PORT@#$base#g" -e "s#@ROVER_PORT@#$rover#g" \
      "$ROOT/config/rtkrcv-live.conf.in"; } > "$run/rtkrcv.conf"

python3 "$ROOT/tools/enable_msm.py" "/dev/$base" "/dev/$rover"
echo "running rtkrcv -> $run   (solutions in $run/live.pos)"
cd "$run" && exec "$RTKRCV" -s -nc -o "$run/rtkrcv.conf"
