#!/usr/bin/env bash
# Install the Pi service from this clone: venv, systemd unit, /etc config, state dir. Safe to re-run.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
USER_NAME=$(id -un)

python3 -c 'import sys; sys.exit(0 if sys.version_info >= (3, 11) else 1)' \
  || { echo "need Python 3.11 or newer (tomllib); found $(python3 --version)"; exit 1; }

echo "== venv in $REPO/.venv"
python3 -m venv "$REPO/.venv"
"$REPO/.venv/bin/pip" install -q --upgrade pip
"$REPO/.venv/bin/pip" install -q -r "$REPO/requirements.txt"

echo "== the next steps use sudo: /var/lib/gnss-compass, /etc/gnss-compass.toml, the systemd unit"
sudo install -d -o "$USER_NAME" -g "$(id -gn)" /var/lib/gnss-compass
if [ -e /etc/gnss-compass.toml ]; then
  echo "keeping existing /etc/gnss-compass.toml"
else
  sudo install -m 644 "$REPO/deploy/gnss-compass.example.toml" /etc/gnss-compass.toml
  echo "installed /etc/gnss-compass.toml: edit relay_host and rover_side, then: sudo systemctl restart gnss-compass"
fi
sed -e "s|@USER@|$USER_NAME|g" -e "s|@REPO@|$REPO|g" "$REPO/deploy/gnss-compass.service" \
  | sudo tee /etc/systemd/system/gnss-compass.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable --now gnss-compass
sudo systemctl restart gnss-compass

cat <<'EOF'
== done. In SignalK (Server -> Data Connections) add:
   1. type "Signal K", TCP client, host localhost, port 2111      (heading, variation)
   2. type "NMEA 0183", TCP client, host localhost, port 10110    (position, COG, SOG, satellites)
Check: systemctl status gnss-compass; journalctl -u gnss-compass -f; printf 'status\n' | nc localhost 2110
EOF
