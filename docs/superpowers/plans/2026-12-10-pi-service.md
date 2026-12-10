# Pi Service Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A Python asyncio service (`python -m compass.service`) for the Raspberry Pi 4. It:
- reads the relay's receiver streams and runs the existing heading solver
- serves SignalK deltas (true heading, magnetic variation) and the base receiver's NMEA sentences on TCP
- sends `truth` lines back to the relay
- records datasets on request

**Architecture:** One asyncio process.
- `relay` loop: connects to relay ports 2101/2102 and feeds bytes to decoders → pairer → `Solver.step`.
- Line servers broadcast to SignalK (2111) and NMEA (10110) clients; a status server (2110) takes commands.
- `TruthLink` keeps a connection to relay port 2100. A `Recorder` writes dataset folders.
- Pure pieces (config, NMEA extraction, delta and truth formatting, WMM variation) are unit-tested. The whole
  service is tested against a fake relay that replays a dataset.

**Tech Stack:** Python 3.11+ (`tomllib`, asyncio), numpy, `pygeomag==1.1.0`, pytest. systemd on the Pi.

**Spec:** `docs/superpowers/specs/2026-12-10-pi-service-design.md`

## Global Constraints

- **Ports (defaults):** service 2111 SignalK deltas, 10110 NMEA 0183, 2110 status; relay 2101 base, 2102
  rover, 2100 status, 2103 IMU. Every port is configurable; port 0 means "pick a free port" (tests).
- **SignalK deltas:**
  - `{"updates":[{"$source":"gnss-compass","values":[{"path":...,"value":...}]}]}` plus `\n`.
  - Radians; heading in 0..2π; variation east-positive.
- **Heading:** `navigation.headingTrue` is sent only in state `TRACK`.
- **Truth lines:**
  - `truth <tow_ms> <heading_deg %.3f> <sigma_deg %.3f> <variation_deg %.2f>\n`
  - Sent only in `TRACK`, with σ < `truth_max_sigma_deg` (default 1.0) and a known variation.
- **Config:** `rover_side` (`port`/`starboard`) and `relay_host` are required.
- **Relay link:** 5 s of silence on either receiver port → reconnect. Backoff 1 s doubling to 30 s, reset
  after 60 s connected. `Solver.reset()` on every new session.
- **Logging:** journald via stderr. No per-epoch logging outside recordings.
- **Recording limits:** at most `max_record_min` (120); refuse below 1 GB free.
- **Variation:** WMM2025 via `pygeomag`; recompute every 10 min or after 5 km.
- **Location privacy:** this repo is public. No recordings, coordinates of the user's location or WiFi names in
  commits. Tests use NOAA's published test points and the generic synthetic position (59.33, 18.07).
- **Tests:** run with `.venv/bin/python -m pytest -q -p no:asyncio` (dev venv made with `uv venv .venv`) (no pytest-asyncio: async tests call
  `asyncio.run`). Dataset-based tests skip when `data/` is absent.
- Commit after each task. Every commit message ends with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo
  ```

## File structure

| File | Responsibility |
|---|---|
| `compass/solver.py` | (modify) add `Solver.reset()` |
| `compass/service/__init__.py` | package marker |
| `compass/service/config.py` | TOML → `ServiceConfig`, validation, `solver_config()` |
| `compass/service/nmea.py` | `NmeaExtractor`: complete, checksum-valid `$G?????` sentences from a mixed stream |
| `compass/service/signalk.py` | delta line builders |
| `compass/service/truth.py` | `truth_line()` gate/format, `TruthLink` persistent connection |
| `compass/service/variation.py` | `declination()`, `Variation` recompute rules |
| `compass/service/outputs.py` | `LineServer` (broadcast, client limit, slow-client drop, line commands) |
| `compass/service/recorder.py` | `Recorder` dataset folders |
| `compass/service/app.py` | `Service`: relay loop, pipeline, periodic jobs, status, run/stop |
| `compass/service/__main__.py` | CLI entry |
| `tests/test_service_units.py` | unit tests: config, nmea, signalk, truth, variation |
| `tests/test_service_io.py` | LineServer and Recorder tests |
| `tests/test_service_e2e.py` | fake-relay end-to-end and reconnect tests (dataset) |
| `deploy/gnss-compass.service` | systemd unit template |
| `deploy/gnss-compass.example.toml` | example config |
| `scripts/install_pi.sh` | venv, unit, config, state dir |
| `docs/pi-service.md` | install, SignalK setup, recording, troubleshooting |
| `requirements.txt` | (modify) add `pygeomag==1.1.0` |

---

### Task 1: Solver reset, config, and the pure building blocks

**Files:**
- Modify: `compass/solver.py`, `requirements.txt`
- Create: `compass/service/__init__.py`, `config.py`, `nmea.py`, `signalk.py`, `truth.py`, `variation.py`, `tests/test_service_units.py`

**Interfaces:**
- Consumes: `compass.config.Config`, `compass.solver.Solution`, `compass.receiver.gnsslog.nmea`, `compass.epochs.LockMonitor`.
- Produces:
  - `Solver.reset()`.
  - `config`: `ServiceConfig` (fields as in Step 3), `ServiceConfig.solver_config() -> Config`, `ConfigError`, `parse(dict) -> ServiceConfig`, `load(path) -> ServiceConfig`.
  - `nmea.NmeaExtractor().feed(bytes) -> list[bytes]`.
  - `signalk.delta(values) -> bytes`, `signalk.heading_true(deg) -> bytes`, `signalk.magnetic_variation(deg) -> bytes`.
  - `truth.truth_line(sol, variation_deg, max_sigma) -> bytes | None`; `truth.TruthLink(host, port)` with `run()`, `send(line) -> bool` and counters `sent`, `accepted`, `rejected`.
  - `variation.declination(lat, lon, h_m, year) -> float`; `variation.Variation` with `update(llh, when) -> bool` and `deg`.

- [ ] **Step 1: Write the failing tests**

`tests/test_service_units.py`:
```python
import datetime
import json
import math

import pytest

from compass.config import Config
from compass.receiver import gnsslog
from compass.service import config as scfg
from compass.service import nmea, signalk, truth, variation
from compass.solver import Solution


def write(tmp_path, text):
    p = tmp_path / "c.toml"
    p.write_text(text)
    return p


def test_config_minimal_and_defaults(tmp_path):
    c = scfg.load(write(tmp_path, 'relay_host = "192.0.2.10"\nrover_side = "starboard"\n'))
    assert (c.signalk_port, c.nmea_port, c.status_port) == (2111, 10110, 2110)
    assert (c.relay_base_port, c.relay_rover_port, c.relay_status_port, c.relay_imu_port) == (2101, 2102, 2100, 2103)
    sc = c.solver_config()
    assert isinstance(sc, Config) and sc.rover_side == "starboard" and sc.heading_offset_deg == 0.0


def test_config_solver_section(tmp_path):
    c = scfg.load(write(tmp_path, 'relay_host = "h"\nrover_side = "port"\nheading_offset_deg = 1.5\n'
                                  '[solver]\nbaseline_m = 1.2\n'))
    sc = c.solver_config()
    assert sc.baseline_m == 1.2 and sc.heading_offset_deg == 1.5 and sc.rover_side == "port"


@pytest.mark.parametrize("text,msg", [
    ('rover_side = "port"\n', "relay_host"),
    ('relay_host = "h"\n', "rover_side"),
    ('relay_host = "h"\nrover_side = "aft"\n', "rover_side"),
    ('relay_host = "h"\nrover_side = "port"\nsignalk_port = 70000\n', "signalk_port"),
    ('relay_host = "h"\nrover_side = "port"\nbogus = 1\n', "bogus"),
    ('relay_host = "h"\nrover_side = "port"\n[solver]\nnot_a_field = 1\n', "not_a_field"),
    ('relay_host = "h"\nrover_side = "port"\n[solver]\nrover_side = "port"\n', "top level"),
    ('relay_host = "h"\nrover_side = \n', "c.toml"),
])
def test_config_errors(tmp_path, text, msg):
    with pytest.raises(scfg.ConfigError, match=msg):
        scfg.load(write(tmp_path, text))


def test_config_missing_file(tmp_path):
    with pytest.raises(scfg.ConfigError, match="cannot read"):
        scfg.load(tmp_path / "nope.toml")


GGA = gnsslog.nmea("GNGGA,123519.00,5919.8000,N,01804.2000,E,1,12,0.8,30.0,M,0.0,M,,")
RMC = gnsslog.nmea("GNRMC,123519.00,A,5919.8000,N,01804.2000,E,0.0,0.0,231226,,,A,V")
RTCM = b"\xd3\x00\x04\x43\x50\x00\x00\x11\x22\x33"


def test_nmea_whole_and_split_across_feeds():
    blob = RTCM + GGA + RTCM + RMC
    x = nmea.NmeaExtractor()
    out = x.feed(blob[:15]) + x.feed(blob[15:-10]) + x.feed(blob[-10:])
    assert out == [GGA, RMC]


def test_nmea_rejects_bad_checksum_proprietary_and_cut():
    cs = int(GGA[-4:-2], 16) ^ 1
    bad = GGA[:-4] + f"{cs:02X}".encode() + b"\r\n"
    pair = gnsslog.nmea("PAIR001,432,0")
    cut = GGA[:20] + RTCM + GGA[20:]
    assert nmea.NmeaExtractor().feed(bad + pair + cut + RMC) == [RMC]


def test_signalk_delta_lines():
    line = signalk.heading_true(352.5)
    assert line.endswith(b"\n")
    u = json.loads(line)["updates"][0]
    assert u["$source"] == "gnss-compass"
    assert u["values"] == [{"path": "navigation.headingTrue", "value": round(math.radians(352.5), 6)}]
    assert json.loads(signalk.heading_true(361.0))["updates"][0]["values"][0]["value"] == round(math.radians(1.0), 6)
    v = json.loads(signalk.magnetic_variation(-3.0))["updates"][0]["values"][0]
    assert v == {"path": "navigation.magneticVariation", "value": round(math.radians(-3.0), 6)}


def sol(state="TRACK", h=352.6, s=0.4):
    return Solution(123456, state, h, 1.0, s, 0.8)


def test_truth_line_gating_and_format():
    assert truth.truth_line(sol(), 6.25, 1.0) == b"truth 123456 352.600 0.400 6.25\n"
    assert truth.truth_line(sol(state="HOLD"), 6.25, 1.0) is None
    assert truth.truth_line(sol(s=1.2), 6.25, 1.0) is None
    assert truth.truth_line(sol(), None, 1.0) is None
    assert truth.truth_line(Solution(1, "TRACK"), 6.25, 1.0) is None


# NOAA WMM2025 test values, height 0 km (https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025_TEST_VALUES.txt)
NOAA = [(2025.0, 80.0, 0.0, 1.28), (2025.0, 0.0, 120.0, -0.16), (2025.0, -80.0, 240.0, 68.78),
        (2027.5, 80.0, 0.0, 2.59), (2027.5, 0.0, 120.0, -0.24), (2027.5, -80.0, 240.0, 68.49)]


@pytest.mark.parametrize("year,lat,lon,want", NOAA)
def test_declination_matches_noaa(year, lat, lon, want):
    assert abs(variation.declination(lat, lon, 0.0, year) - want) < 0.006


def test_variation_recompute_rules():
    v = variation.Variation()
    t0 = datetime.datetime(2026, 12, 10, 12, tzinfo=datetime.timezone.utc)
    m = datetime.timedelta(minutes=1)
    assert v.update(None, t0) is False and v.deg is None
    assert v.update((59.33, 18.07, 30.0), t0) is True
    assert 0.0 < v.deg < 15.0
    assert v.update((59.34, 18.07, 30.0), t0 + 5 * m) is False    # 1.1 km, 5 min
    assert v.update((59.40, 18.07, 30.0), t0 + 6 * m) is True     # 7.8 km
    assert v.update((59.40, 18.07, 30.0), t0 + 17 * m) is True    # 11 min since last
```

Run: `.venv/bin/python -m pytest tests/test_service_units.py -q -p no:asyncio`
Expected: FAIL, `ModuleNotFoundError: No module named 'compass.service'`

- [ ] **Step 2: Solver.reset and requirements**

In `compass/solver.py`, add to `class Solver` after `_to_search`:
```python
    def reset(self):
        """Forget integers and lock history, e.g. after a gap in the data."""
        self.locks = LockMonitor()
        self._to_search()
```

Append to `requirements.txt`:
```
pygeomag==1.1.0
```
Install it into the dev venv: `uv pip install --python .venv/bin/python -r requirements.txt`.

- [ ] **Step 3: config.py**

`compass/service/__init__.py`:
```python
"""The Pi service: relay streams in, heading/variation/NMEA out to SignalK, truth back to the relay."""
```

`compass/service/config.py`:
```python
"""Service configuration: /etc/gnss-compass.toml -> ServiceConfig."""
import dataclasses
import tomllib
from dataclasses import dataclass, field

from compass.config import Config


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class ServiceConfig:
    relay_host: str
    rover_side: str
    heading_offset_deg: float = 0.0
    relay_base_port: int = 2101
    relay_rover_port: int = 2102
    relay_status_port: int = 2100
    relay_imu_port: int = 2103
    bind: str = "0.0.0.0"
    signalk_port: int = 2111
    nmea_port: int = 10110
    status_port: int = 2110
    state_dir: str = "/var/lib/gnss-compass"
    max_record_min: int = 120
    truth_max_sigma_deg: float = 1.0
    silence_s: float = 5.0
    solver: dict = field(default_factory=dict)

    def solver_config(self) -> Config:
        return Config(rover_side=self.rover_side, heading_offset_deg=self.heading_offset_deg, **self.solver)


def parse(d: dict) -> ServiceConfig:
    names = {f.name for f in dataclasses.fields(ServiceConfig)}
    unknown = sorted(set(d) - names)
    if unknown:
        raise ConfigError(f"unknown keys: {', '.join(unknown)}")
    for k in ("relay_host", "rover_side"):
        if k not in d:
            raise ConfigError(f"missing required key: {k}")
    if not isinstance(d["relay_host"], str) or not d["relay_host"]:
        raise ConfigError("relay_host must be a non-empty string")
    if d["rover_side"] not in ("port", "starboard"):
        raise ConfigError("rover_side must be 'port' or 'starboard'")
    for k, v in d.items():
        if k.endswith("_port") and not (isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 65535):
            raise ConfigError(f"{k} must be a port number (0-65535)")
    solver = d.get("solver", {})
    if not isinstance(solver, dict):
        raise ConfigError("[solver] must be a table")
    bad = sorted(set(solver) - {f.name for f in dataclasses.fields(Config)})
    if bad:
        raise ConfigError(f"unknown [solver] keys: {', '.join(bad)}")
    if {"rover_side", "heading_offset_deg"} & set(solver):
        raise ConfigError("set rover_side and heading_offset_deg at the top level, not under [solver]")
    cfg = ServiceConfig(**d)
    try:
        cfg.solver_config()
    except (TypeError, ValueError) as e:
        raise ConfigError(f"[solver]: {e}") from e
    return cfg


def load(path) -> ServiceConfig:
    try:
        with open(path, "rb") as f:
            d = tomllib.load(f)
    except OSError as e:
        raise ConfigError(f"cannot read {path}: {e.strerror}") from e
    except tomllib.TOMLDecodeError as e:
        raise ConfigError(f"{path}: {e}") from e
    return parse(d)
```

- [ ] **Step 4: nmea.py, signalk.py, truth.py, variation.py**

`compass/service/nmea.py`:
```python
"""Complete, checksum-valid NMEA sentences (talker G?, e.g. $GNGGA) from a mixed RTCM3 + text stream.

Sentences cut by an interleaved RTCM frame contain non-printable bytes and never match; the tail after the
last complete match is kept (from its last '$') so a sentence split across reads is found on the next feed."""
import re

_PAT = re.compile(rb"\$(G[A-Z]{4},[\x20-\x7e]*?)\*([0-9A-F]{2})\r?\n")
KEEP = 256


class NmeaExtractor:
    def __init__(self):
        self.buf = b""

    def feed(self, data: bytes) -> list[bytes]:
        buf = self.buf + data
        out, end = [], 0
        for m in _PAT.finditer(buf):
            body = m.group(1)
            cs = 0
            for ch in body:
                cs ^= ch
            if b"$" not in body and cs == int(m.group(2), 16):
                out.append(b"$" + body + b"*" + m.group(2) + b"\r\n")
            end = m.end()
        tail = buf[end:]
        i = tail.rfind(b"$")
        self.buf = tail[i:][-KEEP:] if i >= 0 else b""
        return out
```

`compass/service/signalk.py`:
```python
"""SignalK delta lines from the service ($source gnss-compass, SI units, one JSON object per line)."""
import json
import math

SOURCE = "gnss-compass"


def delta(values) -> bytes:
    msg = {"updates": [{"$source": SOURCE, "values": [{"path": p, "value": v} for p, v in values]}]}
    return (json.dumps(msg, separators=(",", ":")) + "\n").encode()


def heading_true(deg: float) -> bytes:
    return delta([("navigation.headingTrue", round(math.radians(deg % 360.0), 6))])


def magnetic_variation(deg: float) -> bytes:
    return delta([("navigation.magneticVariation", round(math.radians(deg), 6))])
```

`compass/service/truth.py`:
```python
"""Truth lines for the relay's compass calibration, and the persistent link to the relay's status port."""
import asyncio


def truth_line(sol, variation_deg, max_sigma) -> bytes | None:
    if sol.state != "TRACK" or sol.heading_deg is None or sol.sigma_heading_deg is None or variation_deg is None:
        return None
    if not sol.sigma_heading_deg < max_sigma:
        return None
    return f"truth {sol.tow_ms} {sol.heading_deg:.3f} {sol.sigma_heading_deg:.3f} {variation_deg:.2f}\n".encode()


class TruthLink:
    """Keeps a connection to the relay's status port; counts the relay's 'truth ok' / 'truth rejected' replies."""

    def __init__(self, host, port):
        self.host, self.port = host, port
        self.writer = None
        self.sent = self.accepted = self.rejected = 0
        self.last_reject = ""

    async def run(self):
        backoff = 1.0
        while True:
            try:
                reader, self.writer = await asyncio.wait_for(asyncio.open_connection(self.host, self.port), 10)
                backoff = 1.0
                while line := await reader.readline():
                    text = line.decode(errors="replace").strip()
                    if text.startswith("truth ok"):
                        self.accepted += 1
                    elif text.startswith("truth "):
                        self.rejected += 1
                        self.last_reject = text
            except (OSError, TimeoutError):
                pass
            finally:
                w, self.writer = self.writer, None
                if w is not None:
                    w.close()
            await asyncio.sleep(backoff)
            backoff = min(30.0, backoff * 2)

    def send(self, line: bytes) -> bool:
        if self.writer is None or self.writer.is_closing():
            return False
        self.writer.write(line)
        self.sent += 1
        return True
```

`compass/service/variation.py`:
```python
"""Magnetic variation (declination, east positive) from WMM2025 via pygeomag."""
import datetime
import math

from pygeomag import GeoMag, calculate_decimal_year

RECOMPUTE_S = 600
MOVE_M = 5000.0
_GM = None


def declination(lat: float, lon: float, h_m: float, year: float) -> float:
    global _GM
    if _GM is None:
        _GM = GeoMag(coefficients_file="wmm/WMM_2025.COF")
    lon = (lon + 180.0) % 360.0 - 180.0
    r = _GM.calculate(glat=lat, glon=lon, alt=max(-1.0, h_m / 1000.0), time=year, allow_date_outside_lifespan=True)
    return float(r.d)


def _dist_m(a, b) -> float:
    k = math.pi / 180 * 6371000.0
    return math.hypot((b[0] - a[0]) * k, (b[1] - a[1]) * k * math.cos(math.radians(a[0])))


class Variation:
    def __init__(self):
        self.deg = None
        self._at = None
        self._llh = None

    def update(self, llh, when: datetime.datetime) -> bool:
        """Recompute if there's no value, 10 min have passed, or the position moved 5 km. True if recomputed."""
        if llh is None:
            return False
        if (self.deg is not None and (when - self._at).total_seconds() < RECOMPUTE_S
                and _dist_m(self._llh, llh) < MOVE_M):
            return False
        self.deg = declination(llh[0], llh[1], llh[2], calculate_decimal_year(when))
        self._at, self._llh = when, llh
        return True
```

- [ ] **Step 5: Run the tests**

Run: `.venv/bin/python -m pytest tests/test_service_units.py -q -p no:asyncio && .venv/bin/python -m pytest -q -p no:asyncio`
Expected: the new file passes (24 tests), and the full suite still passes.

- [ ] **Step 6: Commit**

```bash
git add compass/solver.py requirements.txt compass/service tests/test_service_units.py
git commit -m "Pi service: config, NMEA extraction, SignalK deltas, truth lines, WMM2025 variation

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 2: Line servers and the recorder

**Files:**
- Create: `compass/service/outputs.py`, `compass/service/recorder.py`, `tests/test_service_io.py`

**Interfaces:**
- Consumes: `Solution.as_dict()`.
- Produces:
  - `LineServer(name, max_clients=4, max_buffer=65536, on_line=None)`: `await start(host, port)`, `.port`, `broadcast(bytes)`, `count()`, `.dropped`, `await close()`. `on_line(str) -> str | None` is called per received line and its reply is written back.
  - `Recorder(root, max_min, imu=None, min_free_bytes=10**9)`: `start(minutes, meta) -> str` (must be called inside a running event loop when `imu` is set), `write(role, bytes)`, `solution(sol)`, `poll() -> bool` (stops when the time is up), `stop() -> str`, `status() -> str`, `.path`, `.last_path`, `.active`.

- [ ] **Step 1: Write the failing tests**

`tests/test_service_io.py`:
```python
import asyncio
import json

from compass.service import outputs, recorder
from compass.solver import Solution


def test_line_server_broadcast_limit_and_commands():
    async def main():
        srv = outputs.LineServer("t", max_clients=2, on_line=lambda line: f"echo {line}\n")
        await srv.start("127.0.0.1", 0)
        r1, w1 = await asyncio.open_connection("127.0.0.1", srv.port)
        r2, w2 = await asyncio.open_connection("127.0.0.1", srv.port)
        await asyncio.sleep(0.05)
        r3, w3 = await asyncio.open_connection("127.0.0.1", srv.port)
        assert await asyncio.wait_for(r3.read(), 1) == b""          # over the limit: closed at once
        assert srv.count() == 2
        srv.broadcast(b"hello\n")
        assert await asyncio.wait_for(r1.readline(), 1) == b"hello\n"
        assert await asyncio.wait_for(r2.readline(), 1) == b"hello\n"
        w1.write(b"ping\n")
        assert await asyncio.wait_for(r1.readline(), 1) == b"echo ping\n"
        for w in (w1, w2, w3):
            w.close()
        await srv.close()
    asyncio.run(main())


def test_line_server_drops_a_client_that_stops_reading():
    async def main():
        srv = outputs.LineServer("t", max_buffer=1 << 16)
        await srv.start("127.0.0.1", 0)
        _r, w = await asyncio.open_connection("127.0.0.1", srv.port)
        await asyncio.sleep(0.05)
        chunk = b"x" * 65535 + b"\n"
        for _ in range(600):                     # ~39 MB: more than the kernel buffers hold
            srv.broadcast(chunk)
            await asyncio.sleep(0)
            if srv.dropped:
                break
        assert srv.dropped == 1 and srv.count() == 0
        w.close()
        await srv.close()
    asyncio.run(main())


def test_recorder_writes_a_dataset(tmp_path):
    rec = recorder.Recorder(tmp_path, max_min=120, min_free_bytes=0)
    assert rec.status() == "recording off"
    assert rec.start(1, {"relay": "192.0.2.10"}).startswith("recording ")
    assert rec.start(1, {}).startswith("refused")
    rec.write("base", b"abc")
    rec.write("rover", b"defg")
    rec.solution(Solution(1000, "SEARCH"))
    d = rec.path
    assert rec.stop().startswith("stopped ")
    assert rec.last_path == d and not rec.active
    assert (d / "base.rtcm3").read_bytes() == b"abc" and (d / "rover.rtcm3").read_bytes() == b"defg"
    meta = json.loads((d / "meta.json").read_text())
    assert meta["source"] == "pi-service" and meta["relay"] == "192.0.2.10" and meta["imu"] == "not recorded"
    assert json.loads((d / "solution.jsonl").read_text().splitlines()[0])["tow_ms"] == 1000
    assert rec.stop() == "not recording"


def test_recorder_limits(tmp_path):
    assert "free" in recorder.Recorder(tmp_path, max_min=5, min_free_bytes=1 << 62).start(1, {})
    rec = recorder.Recorder(tmp_path, max_min=5, min_free_bytes=0)
    assert rec.start(0, {}).startswith("refused")
    assert "at most 5" in rec.start(6, {})


def test_recorder_times_out_and_records_imu(tmp_path):
    async def main():
        got = []

        async def imu(reader, writer):
            writer.write(b"\xa5\x5aimu-bytes")
            await writer.drain()
            got.append(1)
            await asyncio.sleep(5)

        srv = await asyncio.start_server(imu, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        rec = recorder.Recorder(tmp_path, max_min=5, imu=("127.0.0.1", port), min_free_bytes=0)
        rec.start(1, {})
        d = rec.path
        await asyncio.sleep(0.3)
        rec.started -= 61                         # pretend a minute has passed
        assert rec.poll() is True and not rec.active
        await asyncio.sleep(0.1)
        assert (d / "imu.bin").read_bytes() == b"\xa5\x5aimu-bytes"
        assert json.loads((d / "meta.json").read_text())["imu"] == "recorded"
        srv.close()
    asyncio.run(main())
```

Run: `.venv/bin/python -m pytest tests/test_service_io.py -q -p no:asyncio`
Expected: FAIL, `ImportError: cannot import name 'outputs'`

- [ ] **Step 2: outputs.py**

`compass/service/outputs.py`:
```python
"""Newline-delimited TCP servers: broadcast to up to N clients; optional line commands with replies."""
import asyncio
import logging

log = logging.getLogger("gnss-compass")


class LineServer:
    def __init__(self, name, max_clients=4, max_buffer=65536, on_line=None):
        self.name, self.max_clients, self.max_buffer, self.on_line = name, max_clients, max_buffer, on_line
        self.clients = set()
        self.server = None
        self.port = None
        self.dropped = 0

    async def start(self, host, port):
        self.server = await asyncio.start_server(self._handle, host, port)
        self.port = self.server.sockets[0].getsockname()[1]

    async def _handle(self, reader, writer):
        if len(self.clients) >= self.max_clients:
            writer.close()
            return
        self.clients.add(writer)
        try:
            while line := await reader.readline():
                if self.on_line is not None:
                    reply = self.on_line(line.decode(errors="replace").strip())
                    if reply and not writer.is_closing():
                        writer.write(reply.encode())
        except (ConnectionError, OSError):
            pass
        finally:
            self.clients.discard(writer)
            writer.close()

    def broadcast(self, data: bytes):
        for w in list(self.clients):
            if w.is_closing():
                self.clients.discard(w)
            elif w.transport.get_write_buffer_size() > self.max_buffer:
                self.clients.discard(w)
                self.dropped += 1
                log.warning("%s: dropped a client that stopped reading", self.name)
                w.close()
            else:
                w.write(data)

    def count(self) -> int:
        return len(self.clients)

    async def close(self):
        for w in list(self.clients):
            w.close()
        self.clients.clear()
        if self.server is not None:
            self.server.close()
            await self.server.wait_closed()
```

- [ ] **Step 3: recorder.py**

`compass/service/recorder.py`:
```python
"""Dataset recordings on request: base/rover bytes, the relay's IMU stream, solutions, meta.json."""
import asyncio
import datetime
import json
import logging
import pathlib
import shutil
import time

log = logging.getLogger("gnss-compass")


class Recorder:
    def __init__(self, root, max_min, imu=None, min_free_bytes=10**9):
        self.root = pathlib.Path(root)
        self.max_min, self.imu, self.min_free_bytes = max_min, imu, min_free_bytes
        self.active = False
        self.path = self.last_path = None
        self.files = {}
        self.imu_task = None
        self.imu_note = "not recorded"
        self.meta = {}
        self.started = 0.0
        self.minutes = 0

    def start(self, minutes: int, meta: dict) -> str:
        if self.active:
            return f"refused: already recording to {self.path}"
        if not 1 <= minutes <= self.max_min:
            return f"refused: minutes must be 1 to at most {self.max_min}"
        self.root.mkdir(parents=True, exist_ok=True)
        free = shutil.disk_usage(self.root).free
        if free < self.min_free_bytes:
            return f"refused: only {free / 1e9:.1f} GB free"
        now = datetime.datetime.now(datetime.timezone.utc)
        self.path = self.root / now.strftime("%Y-%m-%dT%H%M%S")
        self.path.mkdir()
        self.files = {"base": open(self.path / "base.rtcm3", "wb"), "rover": open(self.path / "rover.rtcm3", "wb"),
                      "solution": open(self.path / "solution.jsonl", "w")}
        self.meta = {"date": now.date().isoformat(), "utc_start": now.strftime("%H:%M:%S"), **meta}
        self.started, self.minutes, self.active = time.monotonic(), minutes, True
        self.imu_note = "not recorded"
        if self.imu is not None:
            self.imu_note = "connecting"
            self.imu_task = asyncio.get_running_loop().create_task(self._imu(*self.imu, self.path / "imu.bin"))
        log.info("recording %d min to %s", minutes, self.path)
        return f"recording {minutes} min to {self.path}"

    async def _imu(self, host, port, path):
        try:
            reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), 5)
        except (OSError, TimeoutError):
            self.imu_note = "relay IMU port unreachable"
            return
        self.imu_note = "recorded"
        try:
            with open(path, "wb") as f:
                while data := await reader.read(65536):
                    f.write(data)
                    f.flush()
        except (OSError, ConnectionError):
            self.imu_note = "IMU connection lost"
        finally:
            writer.close()

    def write(self, role: str, data: bytes):
        if self.active:
            self.files[role].write(data)

    def solution(self, sol):
        if self.active:
            self.files["solution"].write(json.dumps(sol.as_dict()) + "\n")

    def poll(self) -> bool:
        if self.active and time.monotonic() - self.started >= self.minutes * 60:
            self.stop()
            return True
        return False

    def stop(self) -> str:
        if not self.active:
            return "not recording"
        if self.imu_task is not None:
            self.imu_task.cancel()
            self.imu_task = None
        for f in self.files.values():
            f.close()
        elapsed = time.monotonic() - self.started
        files = {"base.rtcm3": "base receiver (relay port)", "rover.rtcm3": "rover receiver (relay port)",
                 "solution.jsonl": "service solutions per epoch (bow heading: rover_side/offset applied)"}
        if self.imu_note == "recorded":
            files["imu.bin"] = "raw IMU frames from the relay (compass/imu/frames.py)"
        self.meta.update({"source": "pi-service", "duration_s": round(elapsed), "imu": self.imu_note, "files": files,
                          "truth": {"heading_deg": None},
                          "heading_convention": "direction from base antenna to rover antenna, degrees true"})
        (self.path / "meta.json").write_text(json.dumps(self.meta, indent=2) + "\n")
        self.active, self.last_path = False, self.path
        size = sum(p.stat().st_size for p in self.path.iterdir()) / 1e6
        log.info("recording stopped: %s (%.1f MB)", self.path, size)
        return f"stopped {self.path} ({size:.1f} MB, {elapsed / 60:.1f} min)"

    def status(self) -> str:
        if not self.active:
            return "recording off" + (f" (last: {self.last_path})" if self.last_path else "")
        size = sum(f.tell() for f in self.files.values()) / 1e6
        return (f"recording {self.path}  {(time.monotonic() - self.started) / 60:.1f}/{self.minutes} min"
                f"  {size:.1f} MB  imu {self.imu_note}")
```

In `test_recorder_writes_a_dataset` the first `status()` is checked before any recording, so `last_path` is
`None` and it returns exactly `"recording off"`.

- [ ] **Step 4: Run the tests**

Run: `.venv/bin/python -m pytest tests/test_service_io.py -q -p no:asyncio`
Expected: 5 passed.

If `test_line_server_drops_a_client_that_stops_reading` is flaky (the kernel absorbing more than expected),
raise the loop count. Don't lower `max_buffer` below 64 KB, since that's the production value.

- [ ] **Step 5: Commit**

```bash
git add compass/service/outputs.py compass/service/recorder.py tests/test_service_io.py
git commit -m "Pi service: line servers and on-request dataset recorder

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 3: The service, its entry point, and end-to-end tests

**Files:**
- Create: `compass/service/app.py`, `compass/service/__main__.py`, `tests/test_service_e2e.py`

**Interfaces:**
- Consumes: everything from Tasks 1–2; `compass.io.Pairer`; `compass.receiver.ReceiverDecoder`; `compass.orbits.EphStore`; `compass.solver.Solver`.
- Produces:
  - `Service(cfg)`: `await run(ready: asyncio.Event | None = None)`, `stop()`, `command(line) -> str`, `status_text() -> str`.
  - Attributes `sk`, `nmea_out`, `status` (each a `LineServer` with `.port`), `rec`, `reconnects`, `relay_up`, `last`.
  - `python -m compass.service --config PATH [--state-dir DIR]`.

- [ ] **Step 1: Write the failing tests**

`tests/test_service_e2e.py`:
```python
"""The whole service against a fake relay replaying a recorded dataset (fast). Needs the local outdoor
dataset: data/ is gitignored in this public repo, so these skip elsewhere."""
import asyncio
import json
import math
import pathlib
import re
import socket
import statistics

import pytest

from compass import io
from compass.orbits import EphStore
from compass.receiver import ReceiverDecoder, gnsslog
from compass.service import config as scfg
from compass.service.app import Service

DATASET = pathlib.Path(__file__).resolve().parent.parent / "data/outdoor/2026-12-09_static-north_12min"
pytestmark = pytest.mark.skipif(not DATASET.exists(), reason="needs the local outdoor dataset")
TRUTH_AZ = 352.65          # tools/solve.py median on this dataset


def epoch_batches(buf: bytes) -> dict:
    """Split a recording into per-epoch byte batches {tow_ms: bytes}, cut at RTCM frame ends, so the fake relay
    can send base and rover in step, one epoch at a time, as the real relay does."""
    dec = ReceiverDecoder(lambda *a, **k: None)
    out, prev, tow = {}, 0, 0
    for off, _mt, fr in gnsslog.iter_frames(buf):
        end = off + len(fr)
        eps = dec.feed(buf[prev:end])
        if eps:
            tow = eps[-1].tow_ms
        out[tow] = out.get(tow, b"") + buf[prev:end]
        prev = end
    out[tow] = out.get(tow, b"") + buf[prev:]
    return out


class FakeRelay:
    """Base/rover ports stream the dataset epoch by epoch, in step; the status port answers truth lines.
    first_fraction < 1 cuts the first session short (the relay closes), to test reconnecting."""

    def __init__(self, pause=0.005, first_fraction=1.0):
        self.batches = {r: epoch_batches((DATASET / f"{r}.rtcm3").read_bytes()) for r in ("base", "rover")}
        self.tows = sorted(set(self.batches["base"]) | set(self.batches["rover"]))
        self.pause, self.first_fraction = pause, first_fraction
        self.sessions = {"base": 0, "rover": 0}
        self.truth_lines = []
        self.finished = asyncio.Event()

    async def start(self):
        self.servers = [await asyncio.start_server(self._stream("base"), "127.0.0.1", 0),
                        await asyncio.start_server(self._stream("rover"), "127.0.0.1", 0),
                        await asyncio.start_server(self._status, "127.0.0.1", 0)]
        self.ports = [s.sockets[0].getsockname()[1] for s in self.servers]

    def _stream(self, role):
        async def handle(reader, writer):
            self.sessions[role] += 1
            frac = self.first_fraction if self.sessions[role] == 1 else 1.0
            for tow in self.tows[:int(len(self.tows) * frac)]:
                writer.write(self.batches[role].get(tow, b""))
                await writer.drain()
                await asyncio.sleep(self.pause)
            if frac == 1.0:
                self.finished.set()
                await asyncio.sleep(30)          # stay connected; the test stops first
            writer.close()
        return handle

    async def _status(self, reader, writer):
        while line := await reader.readline():
            self.truth_lines.append(line.decode())
            writer.write(b"truth ok\n")

    def close(self):
        for s in self.servers:
            s.close()


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def make_service(tmp_path, relay):
    cfg = scfg.parse({"relay_host": "127.0.0.1", "rover_side": "starboard", "heading_offset_deg": -90.0,
                      "relay_base_port": relay.ports[0], "relay_rover_port": relay.ports[1],
                      "relay_status_port": relay.ports[2], "relay_imu_port": free_port(),
                      "bind": "127.0.0.1", "signalk_port": 0, "nmea_port": 0, "status_port": 0,
                      "state_dir": str(tmp_path)})
    svc = Service(cfg)
    svc.rec.min_free_bytes = 0
    return svc


async def collect(reader, out):
    while line := await reader.readline():
        out.append(line)


def headings(lines):
    hs = []
    for ln in lines:
        for v in json.loads(ln)["updates"][0]["values"]:
            if v["path"] == "navigation.headingTrue":
                hs.append(math.degrees(v["value"]))
    return hs


def test_service_end_to_end(tmp_path):
    async def main():
        relay = FakeRelay()
        await relay.start()
        svc = make_service(tmp_path, relay)
        ready = asyncio.Event()
        task = asyncio.create_task(svc.run(ready))
        await ready.wait()
        sk_r, sk_w = await asyncio.open_connection("127.0.0.1", svc.sk.port)     # keep the writers:
        nm_r, nm_w = await asyncio.open_connection("127.0.0.1", svc.nmea_out.port)  # a dropped one closes
        st_r, st_w = await asyncio.open_connection("127.0.0.1", svc.status.port)
        sk, nm = [], []
        collectors = [asyncio.create_task(collect(sk_r, sk)), asyncio.create_task(collect(nm_r, nm))]
        st_w.write(b"record 30\n")
        rec_reply = (await asyncio.wait_for(st_r.readline(), 2)).decode()
        await asyncio.wait_for(relay.finished.wait(), 60)
        await asyncio.sleep(0.5)
        st_w.write(b"status\n")
        await asyncio.sleep(0.3)
        status = (await asyncio.wait_for(st_r.read(4096), 2)).decode()
        st_w.write(b"record stop\n")
        stop_reply = (await asyncio.wait_for(st_r.readline(), 2)).decode()
        svc.stop()
        await task
        sk_w.close()
        nm_w.close()
        for c in collectors:
            c.cancel()
        relay.close()
        return rec_reply, status, stop_reply, sk, nm, relay.truth_lines, svc.rec.last_path

    rec_reply, status, stop_reply, sk, nm, truth_lines, rec_dir = asyncio.run(main())
    assert rec_reply.startswith("recording ")
    hs = headings(sk)
    assert len(hs) >= 10, len(hs)
    err = statistics.median(math.remainder(h - TRUTH_AZ, 360.0) for h in hs)
    assert abs(err) < 3.0, err
    assert any(b"navigation.magneticVariation" in ln for ln in sk)
    assert len(nm) >= 700 and all(ln.startswith(b"$G") and ln.endswith(b"\r\n") for ln in nm)
    assert len(truth_lines) >= 5
    assert all(re.fullmatch(r"truth \d+ \d+\.\d{3} \d+\.\d{3} -?\d+\.\d{2}\n", t) for t in truth_lines)
    assert "relay up" in status and "solver " in status and "truth sent" in status, status
    assert stop_reply.startswith("stopped ")
    assert len(io.replay(rec_dir, EphStore())) >= 600
    meta = json.loads((rec_dir / "meta.json").read_text())
    assert meta["source"] == "pi-service" and meta["imu"] == "relay IMU port unreachable"
    assert (tmp_path / "eph.json").exists()


def test_service_reconnects_and_tracks_again(tmp_path):
    async def main():
        relay = FakeRelay(first_fraction=0.3)
        await relay.start()
        svc = make_service(tmp_path, relay)
        ready = asyncio.Event()
        task = asyncio.create_task(svc.run(ready))
        await ready.wait()
        sk_r, sk_w = await asyncio.open_connection("127.0.0.1", svc.sk.port)
        sk = []
        col = asyncio.create_task(collect(sk_r, sk))
        mark = None
        while not relay.finished.is_set():
            if mark is None and svc.reconnects >= 1:
                mark = len(sk)
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.5)
        svc.stop()
        await task
        sk_w.close()
        col.cancel()
        relay.close()
        return svc.reconnects, relay.sessions, sk[mark or 0:]

    reconnects, sessions, after = asyncio.run(main())
    assert reconnects >= 1 and sessions["base"] >= 2 and sessions["rover"] >= 2
    assert len(headings(after)) >= 10
```

Run: `.venv/bin/python -m pytest tests/test_service_e2e.py -q -p no:asyncio`
Expected: FAIL, `ModuleNotFoundError: No module named 'compass.service.app'`

- [ ] **Step 2: app.py**

`compass/service/app.py`:
```python
"""The service: relay streams in -> solver -> SignalK deltas, NMEA pass-through, truth lines; status port."""
import asyncio
import collections
import datetime
import logging
import pathlib
import time

from compass.io import Pairer
from compass.orbits import EphStore
from compass.receiver import ReceiverDecoder, gnsslog
from compass.service import nmea, signalk, truth, variation
from compass.service.outputs import LineServer
from compass.service.recorder import Recorder
from compass.solver import Solver

log = logging.getLogger("gnss-compass")
ENABLE_RAW = gnsslog.nmea("PAIR432,1") + gnsslog.nmea("PAIR436,1")
HELP = "commands: status | record MINUTES | record stop\n"


class Service:
    def __init__(self, cfg):
        self.cfg = cfg
        self.state_dir = pathlib.Path(cfg.state_dir)
        self.eph_path = self.state_dir / "eph.json"
        self.store = EphStore.load(self.eph_path)
        self.solver = Solver(cfg.solver_config(), self.store)
        self.var = variation.Variation()
        self.sk = LineServer("signalk")
        self.nmea_out = LineServer("nmea")
        self.status = LineServer("status", on_line=self.command)
        self.truth = truth.TruthLink(cfg.relay_host, cfg.relay_status_port)
        self.rec = Recorder(self.state_dir / "recordings", cfg.max_record_min,
                            imu=(cfg.relay_host, cfg.relay_imu_port))
        self.started = self.relay_since = time.monotonic()
        self.relay_up = False
        self.reconnects = 0
        self.recent = collections.deque(maxlen=600)      # solver states over the last ~10 min
        self.last = None
        self._stop = None
        self._new_session()

    # --- pipeline -----------------------------------------------------------------------------------------
    def _new_session(self):
        self.dec = {r: ReceiverDecoder(self.store.add) for r in ("base", "rover")}
        self.pairer = Pairer()
        self.nmea_x = nmea.NmeaExtractor()
        self.solver.reset()

    def on_bytes(self, role: str, data: bytes):
        self.rec.write(role, data)
        if role == "base":
            for s in self.nmea_x.feed(data):
                self.nmea_out.broadcast(s)
        for ep in self.dec[role].feed(data):
            for b, r in self.pairer.add(role, ep):
                self.on_epoch(b, r)

    def on_epoch(self, base, rover):
        sol = self.solver.step(base, rover)
        prev = self.last.state if self.last is not None else None
        self.last = sol
        self.recent.append(sol.state)
        if sol.state != prev:
            log.info("solver %s -> %s", prev, sol.state)
        if self.var.update(self.solver.llh, datetime.datetime.now(datetime.timezone.utc)):
            log.info("magnetic variation %.2f deg", self.var.deg)
            self.sk.broadcast(signalk.magnetic_variation(self.var.deg))
        if sol.state == "TRACK" and sol.heading_deg is not None:
            self.sk.broadcast(signalk.heading_true(sol.heading_deg))
        line = truth.truth_line(sol, self.var.deg, self.cfg.truth_max_sigma_deg)
        if line is not None:
            self.truth.send(line)
        self.rec.solution(sol)

    # --- relay link ---------------------------------------------------------------------------------------
    async def _relay_loop(self):
        backoff = 1.0
        host = self.cfg.relay_host
        while True:
            try:
                (br, bw), (rr, rw) = await asyncio.wait_for(asyncio.gather(
                    asyncio.open_connection(host, self.cfg.relay_base_port),
                    asyncio.open_connection(host, self.cfg.relay_rover_port)), 10)
            except (OSError, TimeoutError) as e:
                log.warning("relay %s unreachable (%s); retry in %.0f s", host, e, backoff)
                await asyncio.sleep(backoff)
                backoff = min(30.0, backoff * 2)
                continue
            for w in (bw, rw):
                w.write(ENABLE_RAW)
            self._new_session()
            self.relay_up, self.relay_since = True, time.monotonic()
            log.info("relay %s connected", host)
            try:
                await self._pump({"base": br, "rover": rr})
            except (ConnectionError, OSError, TimeoutError) as e:
                log.warning("relay link lost: %s", e)
            finally:
                for w in (bw, rw):
                    w.close()
                up_for = time.monotonic() - self.relay_since
                self.relay_up, self.relay_since = False, time.monotonic()
                self.reconnects += 1
            if up_for > 60:
                backoff = 1.0
            await asyncio.sleep(backoff)
            backoff = min(30.0, backoff * 2)

    async def _pump(self, readers: dict):
        tasks = {asyncio.ensure_future(r.read(65536)): role for role, r in readers.items()}
        last = {role: time.monotonic() for role in readers}
        try:
            while True:
                done, _ = await asyncio.wait(tasks, timeout=1.0, return_when=asyncio.FIRST_COMPLETED)
                for t in done:
                    role = tasks.pop(t)
                    data = t.result()
                    if not data:
                        raise ConnectionError(f"relay closed the {role} port")
                    last[role] = time.monotonic()
                    self.on_bytes(role, data)
                    tasks[asyncio.ensure_future(readers[role].read(65536))] = role
                now = time.monotonic()
                for role, t in last.items():
                    if now - t > self.cfg.silence_s:
                        raise TimeoutError(f"no data from {role} for {self.cfg.silence_s:.0f} s")
        finally:
            for t in tasks:
                t.cancel()

    # --- periodic jobs, status ----------------------------------------------------------------------------
    async def _periodic(self):
        n = 0
        while True:
            await asyncio.sleep(1)
            n += 1
            self.rec.poll()
            if n % 60 == 0:
                if self.var.deg is not None:
                    self.sk.broadcast(signalk.magnetic_variation(self.var.deg))
                log.info("%s", self.summary())
            if n % 300 == 0:
                self.save_eph()

    def save_eph(self):
        try:
            self.store.save(self.eph_path)
        except OSError as e:
            log.warning("cannot save ephemerides: %s", e)

    def summary(self) -> str:
        s = self.last
        track = self.recent.count("TRACK") / len(self.recent) if self.recent else 0.0
        hd = f"{s.heading_deg:.1f}" if s is not None and s.heading_deg is not None else "-"
        sg = f"{s.sigma_heading_deg:.2f}" if s is not None and s.sigma_heading_deg is not None else "-"
        return (f"solver {s.state if s else '-'}  track {100 * track:.0f}% of last {len(self.recent)} epochs"
                f"  heading {hd} sigma {sg}  n_dd {s.n_dd if s else '-'}")

    def status_text(self) -> str:
        now = time.monotonic()
        var = f"{self.var.deg:.2f} deg" if self.var.deg is not None else "unknown"
        return (f"uptime {now - self.started:.0f} s  relay {'up' if self.relay_up else 'down'} "
                f"{now - self.relay_since:.0f} s  reconnects {self.reconnects}\n"
                f"{self.summary()}\n"
                f"truth sent {self.truth.sent} ok {self.truth.accepted} rejected {self.truth.rejected}"
                f"  variation {var}\n"
                f"clients signalk {self.sk.count()} nmea {self.nmea_out.count()} status {self.status.count()}\n"
                f"{self.rec.status()}\n")

    def command(self, line: str) -> str:
        parts = line.split()
        if parts == ["status"]:
            return self.status_text()
        if len(parts) == 2 and parts[0] == "record":
            if parts[1] == "stop":
                return self.rec.stop() + "\n"
            if parts[1].isdigit():
                meta = {"relay": self.cfg.relay_host, "rover_side": self.cfg.rover_side,
                        "heading_offset_deg": self.cfg.heading_offset_deg,
                        "baseline_m": self.solver.cfg.baseline_m}
                return self.rec.start(int(parts[1]), meta) + "\n"
        return HELP

    # --- lifecycle ----------------------------------------------------------------------------------------
    async def run(self, ready: asyncio.Event | None = None):
        self._stop = asyncio.Event()
        self.state_dir.mkdir(parents=True, exist_ok=True)
        c = self.cfg
        await self.sk.start(c.bind, c.signalk_port)
        await self.nmea_out.start(c.bind, c.nmea_port)
        await self.status.start(c.bind, c.status_port)
        log.info("serving signalk :%d  nmea :%d  status :%d; relay %s", self.sk.port, self.nmea_out.port,
                 self.status.port, c.relay_host)
        if ready is not None:
            ready.set()
        tasks = [asyncio.create_task(self._relay_loop()), asyncio.create_task(self.truth.run()),
                 asyncio.create_task(self._periodic())]
        stop_wait = asyncio.create_task(self._stop.wait())
        done, _ = await asyncio.wait([stop_wait, *tasks], return_when=asyncio.FIRST_COMPLETED)
        error = next((t.exception() for t in done if t is not stop_wait and not t.cancelled() and t.exception()),
                     None)
        for t in [stop_wait, *tasks]:
            t.cancel()
        await asyncio.gather(stop_wait, *tasks, return_exceptions=True)
        if self.rec.active:
            self.rec.stop()
        self.save_eph()
        for s in (self.sk, self.nmea_out, self.status):
            await s.close()
        if error is not None:
            raise error

    def stop(self):
        if self._stop is not None:
            self._stop.set()
```

- [ ] **Step 3: __main__.py**

`compass/service/__main__.py`:
```python
"""python -m compass.service --config /etc/gnss-compass.toml"""
import argparse
import asyncio
import dataclasses
import logging
import signal
import sys

from compass.service import config
from compass.service.app import Service


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m compass.service", description=__doc__)
    ap.add_argument("--config", default="/etc/gnss-compass.toml")
    ap.add_argument("--state-dir", help="override state_dir (ephemerides, recordings)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        cfg = config.load(a.config)
    except config.ConfigError as e:
        print(f"config error: {e}", file=sys.stderr)
        return 2
    if a.state_dir:
        cfg = dataclasses.replace(cfg, state_dir=a.state_dir)
    svc = Service(cfg)

    async def go():
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.add_signal_handler(sig, svc.stop)
        await svc.run()

    asyncio.run(go())
    return 0


if __name__ == "__main__":
    sys.exit(main())
```

- [ ] **Step 4: Run the tests**

Run: `.venv/bin/python -m pytest tests/test_service_e2e.py -q -p no:asyncio`
Expected: 2 passed, in under a minute.

The fake relay sends base and rover one epoch at a time, in step (`epoch_batches`). Splitting the files into
equal byte chunks instead drifts them more than the Pairer's 5 s apart and loses epochs. Keep every
`open_connection` writer referenced: a writer that gets garbage-collected closes its socket.

Then: `.venv/bin/python -m pytest -q -p no:asyncio` (all green) and
`.venv/bin/python -m compass.service --config /nonexistent` (prints `config error: cannot read ...`, exit code 2).

- [ ] **Step 5: Commit**

```bash
git add compass/service/app.py compass/service/__main__.py tests/test_service_e2e.py
git commit -m "Pi service: relay loop, solver pipeline, status/record commands; end-to-end tests on a fake relay

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 4: Install script, systemd unit, example config and docs

**Files:**
- Create: `deploy/gnss-compass.service`, `deploy/gnss-compass.example.toml`, `scripts/install_pi.sh`, `docs/pi-service.md`
- Modify: `README.md`, `docs/decisions.md`

**Interfaces:**
- Consumes: `python -m compass.service --config`.
- Produces: an installed, enabled `gnss-compass.service` on the Pi.

- [ ] **Step 1: Example config and unit**

`deploy/gnss-compass.example.toml`:
```toml
# /etc/gnss-compass.toml: the Pi service's settings (docs/pi-service.md).
relay_host = "192.168.1.129"      # the relay's IP (or gnss-compass.local if mDNS resolves on the Pi)
rover_side = "starboard"          # side of the rover antenna: "port" or "starboard" (required)
heading_offset_deg = 0.0          # mounting correction: rod not exactly athwartships

# Defaults, change only if needed:
# relay_base_port = 2101
# relay_rover_port = 2102
# relay_status_port = 2100
# relay_imu_port = 2103
# signalk_port = 2111             # SignalK data connection: "Signal K", TCP, localhost:2111
# nmea_port = 10110               # SignalK data connection: "NMEA 0183", TCP, localhost:10110
# status_port = 2110              # `nc PI 2110`: status | record MINUTES | record stop
# state_dir = "/var/lib/gnss-compass"
# max_record_min = 120
# truth_max_sigma_deg = 1.0

# [solver]                        # any compass.config.Config field, e.g.
# baseline_m = 0.893
```

`deploy/gnss-compass.service` (a template; `install_pi.sh` fills in `@USER@` and `@REPO@`):
```ini
[Unit]
Description=GNSS compass: relay -> heading solver -> SignalK
After=network-online.target
Wants=network-online.target
StartLimitIntervalSec=120
StartLimitBurst=5

[Service]
User=@USER@
WorkingDirectory=@REPO@
ExecStart=@REPO@/.venv/bin/python -m compass.service --config /etc/gnss-compass.toml
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

- [ ] **Step 2: install_pi.sh**

`scripts/install_pi.sh`:
```bash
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
```

Run `bash -n scripts/install_pi.sh` (syntax only; the script itself is run on the Pi by the user).

- [ ] **Step 3: docs/pi-service.md**

`docs/pi-service.md`:
```markdown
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
| NMEA 0183, TCP | localhost | 10110 | position, course and speed over ground, fix quality, satellites, time |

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
- No heading in SignalK: it is only sent in TRACK. `status` shows the solver state and the share of TRACK.
- The Pi has no clock battery. The variation uses the system date, which only needs to be right to the month.

## First run on the Pi (checklist)

1. `systemctl status gnss-compass` shows active (running).
2. The journal shows `relay ... connected` and, after a minute, a summary line.
3. SignalK shows position from the NMEA connection.
4. Outdoors: `navigation.headingTrue` appears, and the relay's `imu` status shows `truth ok` increasing.
```

- [ ] **Step 4: README and decisions**

In `README.md` under "Common tasks", after the relay IMU block:
```
# Pi service (runs on the Pi; on this laptop for testing): docs/pi-service.md
python3 -m compass.service --config deploy/gnss-compass.example.toml --state-dir build/service
printf 'status\n' | nc localhost 2110
```

In `docs/decisions.md`, change the sub-project 4 status to
`**Done** (laptop-tested): compass/service/ ([spec](superpowers/specs/2026-12-10-pi-service-design.md)); first Pi install pending`.

- [ ] **Step 5: Commit**

```bash
git add deploy scripts/install_pi.sh docs/pi-service.md README.md docs/decisions.md
git commit -m "Pi service: install script, systemd unit, example config and docs

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 5: Run it on this laptop against the real relay and a local SignalK server

**Files:**
- Modify: `docs/findings.md`

- [ ] **Step 1: Start the service**

Write a scratch config. Use a fresh `mktemp -d` folder, never the repo, because it contains the relay IP:
`relay_host` = the relay's IP, `rover_side = "starboard"`, `state_dir` inside the scratch folder.

Run `python3 -m compass.service --config SCRATCH/svc.toml` in the background.

Check: `printf 'status\n' | nc localhost 2110` shows `relay up`. The relay's own `status` shows one more
client on 2101/2102, and its status port has one more connection: the truth link.

- [ ] **Step 2: SignalK**

Start a local signalk-server (npm, as in the relay IMU bring-up: scratch install, `--cache` in the scratch
folder, `-c` a fresh config folder). Its `settings.json` has three piped providers:
- Signal K TCP to localhost:2111
- NMEA 0183 TCP to localhost:10110
- Signal K TCP to the relay's port 2104

Check:
- `navigation.position`, `navigation.courseOverGroundTrue` and `navigation.speedOverGround` appear with the
  NMEA connection's source.
- `navigation.magneticVariation` appears from `gnss-compass`.
- Indoors the solver usually won't reach TRACK, so no `headingTrue`. Note that; the e2e test covers it.

- [ ] **Step 3: Recording**

Send `record 1` to the service, wait about 70 s, then check:
- the folder has base, rover, imu and solution files
- `meta.json` has `"imu": "recorded"`
- `tools/solve.py <folder>` replays it

The recording stays in the scratch folder: it contains the position, so never move it into `data/`
without the user's say-so.

- [ ] **Step 4: Stop everything, record findings, commit**

Stop the service (SIGTERM: it saves ephemerides and exits 0) and the SignalK server. Add a section
"Pi service: first run on the laptop" to `docs/findings.md`: what worked, and what was not verified (TRACK
outdoors, the Pi itself).

```bash
.venv/bin/python -m pytest -q -p no:asyncio
git add docs/findings.md
git commit -m "Pi service: laptop run against the relay and a local SignalK server

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```
