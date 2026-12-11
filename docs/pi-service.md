# Pi service

Runs on the Raspberry Pi 4 next to SignalK (spec: `docs/superpowers/specs/2026-12-10-pi-service-design.md`).

## Install

    git clone git@github.com:thevorpalblade/gnss-compass.git && cd gnss-compass
    scripts/install_pi.sh

Then edit `/etc/gnss-compass.toml`: set `relay_host` (the relay's IP) and `rover_side` (the side of the rover
antenna), and run `sudo systemctl restart gnss-compass`. Needs Python 3.11+. Update with `git pull`, then
`scripts/install_pi.sh` again (it keeps your config).

## SignalK

Add two data connections (Server -> Data Connections):

| Type | Host | Port | Gives |
|---|---|---|---|
| Signal K, TCP | localhost | 2111 | `navigation.headingTrue` (only while the solver tracks), `navigation.magneticVariation` |
| NMEA 0183, TCP | localhost | 10110 | position, course and speed over ground, fix quality, satellites, time, magnetic variation (the service fills the receiver's empty RMC field with its WMM value) |

Attitude (roll, pitch, rate of turn), pressure and the backup compass come from the relay itself: add a third
connection, "Signal K, TCP", relay IP, port 2104.

## Status and recording

    printf 'status\n' | nc localhost 2110
    printf 'record 30\n' | nc localhost 2110       # 30 minutes, at most max_record_min
    printf 'record stop\n' | nc localhost 2110

Recordings go to `/var/lib/gnss-compass/recordings/<UTC time>/`. They are dataset folders like `data/`
(base, rover, IMU, solutions, meta.json), so `tools/solve.py` replays them. They contain your position:
never commit them to the public repo.

## Troubleshooting

- `journalctl -u gnss-compass -f`: once a minute a summary line, plus state changes and relay reconnects.
- `relay ... unreachable`: check `relay_host`; the relay's own status is `printf 'status\n' | nc RELAY 2100`.
- No heading in SignalK: without a fused heading it is only sent in TRACK. `status` shows the solver state
  and the share of TRACK.
- Gyro fusion: `status` has an `imu up|down` line with the filter state (`off`: no IMU data, `tilt`: no fix
  yet, `heading`: fused). While it is `heading` with sigma under `coast_out_sigma_deg`, headingTrue is
  sent at 10 Hz from the filter, corrected for pitch and heel, and keeps coming through short GNSS gaps.
  `gated` counts fixes the filter refused as inconsistent with the gyro (never published, not even as a
  per-fix heading, and never sent to the relay as truth); `resets` counts runs of fixes
  that were jointly inconsistent, after which the next fix sets the heading again.
- The Pi has no clock battery. The variation uses the system date, which only needs to be right to the month.

## First run on the Pi (checklist)

1. `systemctl status gnss-compass` shows active (running).
2. The journal shows `relay ... connected` and, after a minute, a summary line.
3. SignalK shows position from the NMEA connection.
4. Outdoors: `navigation.headingTrue` appears, and the relay's `imu` status shows `truth ok` increasing.
