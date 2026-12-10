# Pi service: relay in, heading and position out to SignalK (sub-project 4)

## Purpose

Run the heading solver on the Raspberry Pi 4 (which is also the SignalK server) against the Pico relay's
receiver streams. Publish true heading and magnetic variation to SignalK, pass the base receiver's NMEA
position sentences through for SignalK to parse, and feed GNSS truth back to the relay so it can calibrate
its compass. Record raw datasets on request for development.

## Scope

- **In:**
  - Relay TCP input with reconnect.
  - The existing solver, unchanged.
  - A SignalK delta server (heading, variation).
  - An NMEA 0183 pass-through server.
  - Truth lines to the relay.
  - WMM2025 variation.
  - A status port with on-demand recording.
  - Ephemeris persistence.
  - An install script, systemd unit and example config.
  - Docs.
- **Out:**
  - Gyro fusion (sub-project 5).
  - SignalK plugins and WebSocket clients.
  - A pip package. The service lives in `compass/service/` so it can become one later.
  - Rust.

## Decisions (from the design discussion)

| Topic | Decision |
|---|---|
| SignalK input | The service **serves** deltas on TCP; SignalK connects with a "Signal K, TCP" data connection (as the relay's IMU on 2104). No tokens, no WebSocket client |
| Roll | GNSS publishes heading only. `navigation.attitude` belongs to the relay IMU. GNSS roll is computed and logged for later fusion |
| Position, COG, SOG | The base stream's NMEA sentences are re-served as plain text on a second port; SignalK parses them with a "NMEA 0183, TCP" connection |
| Variation | WMM2025 through `pygeomag` (pure Python, ships `wmm/WMM_2025.COF`) |
| Raw logging | None by default: SignalK's own logging covers finished values. Raw recording on request only, for development |
| Recording trigger | Text status port on the service (`record N`, `record stop`, `status`) |
| Install | Git clone on the Pi + `scripts/install_pi.sh` (venv, systemd unit, `/etc/gnss-compass.toml`) |
| Structure | One asyncio process; the solver runs inline per epoch |

## Structure

```
compass/service/
  __main__.py     python -m compass.service --config /etc/gnss-compass.toml [--state-dir DIR]
  config.py       TOML -> frozen dataclass; defaults; validation with clear errors
  relay.py        async client for relay 2101/2102: connect, enable MSM7, 5 s silence -> reconnect (1-30 s backoff)
  pipeline.py     compass.receiver.ReceiverDecoder + compass.io.Pairer -> Solver.step; NMEA sentence extractor for the base stream
  outputs.py      LineServer: newline-delimited text to up to 4 clients; slow clients dropped
  signalk.py      delta lines: headingTrue, magneticVariation
  truth.py        persistent connection to relay 2100; sends truth lines
  variation.py    WMM2025 declination from position and date
  recorder.py     dataset folders on request
  status.py       status port commands
deploy/gnss-compass.service, deploy/gnss-compass.example.toml
scripts/install_pi.sh
docs/pi-service.md
```

## Data flow

```
relay :2101 base  ─┐                     ┌─> SignalK deltas  :2111  headingTrue (TRACK only), magneticVariation
relay :2102 rover ─┼─> decode ─> pair ─> solver ─> truth lines ─> relay :2100
                   │                     └─> solution summary (journald); JSONL while recording
base NMEA sentences ────────────────────────> NMEA 0183  :10110  (SignalK: position, COG, SOG, satellites, time)
relay :2103 IMU ─────────────────────────────> recorder only, while recording
status :2110  status | record N | record stop
```

## Ports and config

`/etc/gnss-compass.toml` (example in `deploy/`):

| Key | Default | Meaning |
|---|---|---|
| `relay_host` | (required) | Relay IP or hostname |
| `relay_base_port`, `relay_rover_port`, `relay_status_port`, `relay_imu_port` | 2101, 2102, 2100, 2103 | Relay ports |
| `signalk_port`, `nmea_port`, `status_port` | 2111, 10110, 2110 | Service ports (bound on all interfaces) |
| `rover_side` | (required) | `port` or `starboard`: which side the rover antenna is on. Required here because without it the solver reports the baseline azimuth, not the bow heading, and ignores the offset |
| `heading_offset_deg` | 0 | Mounting correction; any other `compass.config.Config` field may also be set under `[solver]` |
| `state_dir` | `/var/lib/gnss-compass` | Ephemerides and recordings |
| `max_record_min` | 120 | Longest recording |
| `truth_max_sigma_deg` | 1.0 | Truth lines only below this heading sigma |

## Behaviour

**Start-up:**
1. Read the config; a missing or invalid config exits non-zero with a clear message.
2. Load ephemerides from `state_dir/eph.json` if under 4 h old.
3. Start the three servers, so SignalK can connect before the relay is reachable.
4. Connect to the relay and send the MSM7 enable commands (`PAIR432,1`, `PAIR436,1`) on both receiver ports.

**Relay link:** no bytes on either receiver port for 5 s, or a dropped connection, closes both and
reconnects with backoff (1 s doubling to 30 s, reset after 60 s connected). The solver is reset to SEARCH on
every reconnect: integers can't be carried across a gap.

**Each paired epoch:** `Solver.step`. In TRACK:
- A `navigation.headingTrue` delta goes out (radians, 0..2π, offset already applied by the solver).
- If σ < `truth_max_sigma_deg` and a variation is known, a `truth <tow_ms> <heading_deg> <sigma_deg>
  <variation_deg>` line goes to the relay status port. That connection is persistent, reconnects on its
  own, and replies are read and discarded, counted as accepted or rejected for status.

Outside TRACK nothing is sent: SignalK's value goes stale instead of wrong.

**Variation:**
- Computed from the latest GGA fix (quality ≥ 1). Recomputed every 10 min, or when the position moves more
  than 5 km.
- Published every 60 s as `navigation.magneticVariation`, radians, east positive.
- None before the first fix.

**NMEA:** text sentences found between RTCM frames in the base stream, kept only if complete with a valid
checksum, are sent as-is with CRLF. Only the base stream is used, so SignalK sees one position source.

**SignalK delta lines:** `{"updates":[{"$source":"gnss-compass","values":[{"path":...,"value":...}]}]}`, one
per line.

**Ephemerides:** saved to `state_dir/eph.json` every 5 min and on shutdown.

**Outputs:** `LineServer` keeps up to 4 clients per port. A client whose send buffer exceeds 64 KB is
disconnected, so it can never stall the solver.

**Recording:**
- `record N` (minutes, at most `max_record_min`) creates `state_dir/recordings/<UTC yyyy-mm-ddThhmmss>/`
  with these files:
  - `base.rtcm3` and `rover.rtcm3`: the bytes already arriving, no extra connection.
  - `imu.bin`: from a connection to relay 2103 that is opened for the recording only; skipped with a note
    if the relay has no IMU port.
  - `solution.jsonl`: `Solution.as_dict()` per epoch.
  - `meta.json`, in the `tools/capture.py` format, with `"source": "pi-service"`.
- `record stop` or the time limit closes it.
- A recording is refused if `state_dir` has under 1 GB free, or one is already running.

**Status port** (one command per line):
- `status`: one block with:
  - uptime
  - relay up or down and for how long, reconnect count
  - solver state, share of TRACK over the last 10 min, last heading and σ, number of double differences
  - truth lines sent, accepted and rejected
  - variation and its age
  - client counts per port
  - recording path, elapsed time and size
- `record N`, `record stop`.
- Anything else prints help.

**Logging (journald):**
- A summary line once a minute.
- State changes, reconnects, recording start and stop, truth rejections (rate-limited).
- No per-epoch logging outside recordings.

**Crashes:** an unhandled exception logs its traceback and exits non-zero. systemd restarts after 5 s, with
`StartLimitBurst=5` in `StartLimitIntervalSec=120`, so a crash loop stays visible.

## Install (`scripts/install_pi.sh`)

1. Check Python ≥ 3.11 (`tomllib`).
2. Create `.venv/` in the clone and install `requirements.txt` (which gains `pygeomag==1.1.0`).
3. With sudo, announced first:
   - create `/var/lib/gnss-compass`, owned by the invoking user
   - install `deploy/gnss-compass.service` with `User=` set to that user and paths pointing at the clone
   - copy the example config to `/etc/gnss-compass.toml` only if it doesn't exist
   - `systemctl daemon-reload`, `enable --now`
4. Print the two SignalK data connections to add: "Signal K, TCP, localhost:2111" and "NMEA 0183, TCP,
   localhost:10110".

Re-running the script is safe: an existing config is kept, and the venv is updated.

## Testing

**Unit (no network):**
- Config parsing and errors.
- NMEA extraction from mixed binary and text, including sentences split across reads and bad checksums.
- Delta lines.
- Truth-line gating and format.
- Variation against NOAA's official WMM2025 test values.
- Recorder output readable by `tools/solve.py`.

**Integration (no hardware):**
- A fake relay (asyncio servers 2101/2102/2100 on spare ports) replays a dataset at 10× speed. The service
  runs in-process on spare ports, and tests connect as clients. Checked:
  - `headingTrue` deltas match the dataset's truth
  - NMEA lines arrive
  - truth lines reach the fake relay
  - `record 1` writes a dataset that replays to the same headings
- A second test stops and restarts the fake relay mid-stream and expects reconnect and TRACK again.
- Real recordings are gitignored, so these skip without `data/`. A synthetic run from `tests/synth.py`
  covers the plumbing everywhere.

**On this laptop with hardware:** the service in the foreground against the real relay and the local test
SignalK server (npm). NMEA position, COG and SOG appear in SignalK. `headingTrue` needs an outdoor
session.

**On the Pi:** deferred (no access yet). The user runs `install_pi.sh`. The checklist in
`docs/pi-service.md` covers service status, the journald summary line, and SignalK showing heading and
position.

## Later

- Gyro fusion (sub-project 5) reads relay 2103 continuously in this same process.
- A `pyproject.toml` package with a console entry point.
- A SignalK switch for recording, if it's ever needed.
