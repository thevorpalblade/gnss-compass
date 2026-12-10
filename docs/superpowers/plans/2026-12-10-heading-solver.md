# Heading Solver Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A Python package `compass/` that turns two LC29H(AA) raw RTCM3 streams (replayed from `data/` or live) into a validated heading and roll per 1 Hz epoch, using carrier phase only, with no false fixes.

**Architecture:** Stream bytes → per-receiver decoder (MSM7, ephemeris, NMEA) → epoch pairing by GPS time → satellite geometry from broadcast orbits → within-system double differences → state machine. The state machine runs a sphere search (Li et al. 2018) to start (SEARCH), then a fixed-integer per-epoch least-squares tracker with per-satellite slip repair (TRACK), with HOLD when too few satellites have known integers. `Solution` records are the only output interface.

**Tech Stack:** Python ≥ 3.11, numpy ≥ 1.26, pyserial ≥ 3.5, pytest ≥ 8. RTKLIB convbin (built by `scripts/build_rtklib.sh`) is used **only in tests** as an independent reference.

**Spec:** `docs/superpowers/specs/2026-12-10-heading-solver-design.md` (read it first). Background: `docs/decisions.md`, `docs/research.md`, `docs/findings.md`.

## Global Constraints

- Carrier phase only in the solution. Pseudorange is decoded but never used for b.
- GLONASS (1087) is not decoded. Systems used: G (GPS), E (Galileo), C (BeiDou, excluding GEO PRNs 1–5 and 59–63). QZSS (J) is decoded but has no ephemeris decoder, so it is never used.
- Signals seen on this hardware: G/E `1C` (1575.42 MHz) and `5Q` (1176.45 MHz); C `2I` (1561.098 MHz) and `5P` (1176.45 MHz). Each MSM7 epoch arrives as 1077, 1087, 1097, 1127, then 1117, which has multiple-message bit 0. BeiDou epoch time = GPS time − 14 s.
- Double-difference sign convention (proven by `tools/afm.py`, which gives the confirmed 352.7°): `phi_dd = (L_rover − L_base)_sat − (L_rover − L_base)_ref ≈ u·b/λ + N`, with `u = −(e_sat − e_ref)`, e = unit ENU vector receiver→satellite, b = rover − base in ENU.
- Dataset heading convention (`meta.json` `truth.heading_deg`): azimuth of b, base → rover. With `Config.rover_side = None`, the solver reports exactly that.
- Default parameter values are those listed in `Config` (Task 1). Tuning (Task 12) changes defaults only with dataset evidence, recorded in `docs/findings.md`.
- No false fixes takes priority over availability.
- `compass/` reuses `tools/gnsslog.py` (RTCM framing, CRC, NMEA checksums); `compass/receiver.py` puts `tools/` on `sys.path` itself.
- The satellite-geometry unit test checks against RTKLIB's single-point az/el (`rnx2rtkp -y 2`), within 0.15°. The receivers' GSV values are rounded to 1° and are too coarse for this.
- Run tests with: `python3 -m pytest -q -p no:asyncio`.
- Commit after each task. Every commit message ends with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo
  ```
- Never use `rm` on globs built from variables. Write temporary output to fresh `mktemp -d` folders or `build/`.

## File structure

| File | Responsibility |
|---|---|
| `compass/__init__.py` | package marker |
| `compass/config.py` | `Config` dataclass: every tunable value |
| `compass/rtcm.py` | `Bits`, `SigObs`, `MsmMsg`, `decode_msm7`, `Eph`, `decode_eph` |
| `compass/orbits.py` | `sat_ecef`, `llh_to_ecef`, `enu_matrix`, `EphStore` (with disk cache), `geometry` |
| `compass/receiver.py` | `ReceiverEpoch`, `ReceiverDecoder` (bytes → epochs, NMEA position, ephemeris to store) |
| `compass/io.py` | `replay`, `Pairer`, `open_stream`, `live` |
| `compass/epochs.py` | `LockMonitor`, `DDSet`, `form_dd`, `DDSet.rereference` |
| `compass/lsq.py` | `Fit`, `solve_baseline` |
| `compass/validate.py` | `check` |
| `compass/search.py` | `Grid`, `surface`, `minima`, `SearchResult`, `search` |
| `compass/track.py` | `TrackResult`, `Tracker` |
| `compass/solver.py` | `Solution`, `heading_roll`, `Solver` |
| `compass/geo.py` | `azimuth_deg`, `tilt_deg`, `angdiff`, `circ_spread`, `circ_median` |
| `tools/solve.py` | CLI: replay a dataset or run live; JSONL output plus summary |
| `tools/compass_view.py` | rewritten live view on top of `Solver` |
| `tests/conftest.py` | puts the repo root and `tools/` on `sys.path` |
| `tests/synth.py` | synthetic receiver epochs with known baseline |
| `tests/test_*.py` | one file per module, plus `test_solver_datasets.py` |

---

### Task 1: Package skeleton, Config, geometry helpers, MSM7 decoder

**Files:**
- Create: `compass/__init__.py`, `compass/config.py`, `compass/geo.py`, `compass/rtcm.py`, `tests/conftest.py`, `tests/test_rtcm.py`
- Modify: `pyrightconfig.json`

**Interfaces:**
- Produces:
  - `Config` (frozen dataclass; fields below).
  - `geo.azimuth_deg(b) -> float` (0..360), `geo.tilt_deg(b) -> float`.
  - `geo.angdiff(a, b) -> float` (0..180), `geo.circ_spread(degs) -> float` (max pairwise angdiff), `geo.circ_median(degs) -> float`.
  - `rtcm.Bits(payload)` with `.u(n)` and `.s(n)`.
  - `rtcm.SigObs(code, freq_hz, pr_m, cp_cyc, cn0, lock, half)`.
  - `rtcm.MsmMsg(sys, tow_ms, multi, sats: dict[str, list[SigObs]])`.
  - `rtcm.decode_msm7(frame: bytes) -> MsmMsg | None`, where `frame` is a whole RTCM3 frame as yielded by `gnsslog.iter_frames`.
  - Constants `rtcm.C`, `rtcm.WEEK_MS`, `rtcm.L5_HZ = 1176.45e6`.

- [ ] **Step 1: Write conftest and the failing tests**

`tests/conftest.py`:
```python
import pathlib, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tools", ROOT / "tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
```

`tests/test_rtcm.py`:
```python
import pathlib, subprocess, sys

import pytest

import gnsslog
from compass import geo, rtcm

ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-09_static-north_2min"
needs_rtklib = pytest.mark.skipif(
    not (ROOT / "third_party/RTKLIB/app/consapp/convbin/gcc/convbin").exists(),
    reason="run scripts/build_rtklib.sh")


def test_bits_unsigned_and_signed():
    b = rtcm.Bits(bytes([0b10110000, 0xFF]))
    assert b.u(1) == 1
    assert b.s(3) == 3           # bits 011
    assert b.u(4) == 0           # bits 0000
    assert b.u(8) == 0xFF
    b = rtcm.Bits(bytes([0b11100000]))
    assert b.s(3) == -1          # bits 111
    assert b.u(5) == 0


def test_geo_helpers():
    assert geo.azimuth_deg([0.0, 1.0, 0.0]) == pytest.approx(0.0)
    assert geo.azimuth_deg([1.0, 0.0, 0.0]) == pytest.approx(90.0)
    assert geo.azimuth_deg([-1.0, -1.0, 0.0]) == pytest.approx(225.0)
    assert geo.tilt_deg([0.0, 1.0, 1.0]) == pytest.approx(45.0)
    assert geo.angdiff(350, 10) == pytest.approx(20)
    assert geo.circ_spread([359, 1, 2]) == pytest.approx(3)
    assert geo.circ_median([358, 359, 1, 2, 3]) == pytest.approx(1, abs=1e-9)


def test_decode_msm7_structure_on_real_data():
    raw = (DS / "base.rtcm3").read_bytes()
    msgs = [rtcm.decode_msm7(fr) for _, mt, fr in gnsslog.iter_frames(raw) if mt in (1077, 1097, 1117, 1127)]
    msgs = [m for m in msgs if m]
    assert {m.sys for m in msgs} >= {"G", "E", "C"}
    g = next(m for m in msgs if m.sys == "G" and m.sats)
    codes = {o.code for obs in g.sats.values() for o in obs}
    assert codes <= {"1C", "5Q"} and "1C" in codes
    c = next(m for m in msgs if m.sys == "C" and m.sats)
    assert {o.code for obs in c.sats.values() for o in obs} <= {"2I", "5P"}
    # each epoch: QZSS message closes it
    assert any(m.sys == "J" and not m.multi for m in msgs)
    # BeiDou time already shifted to GPS time: every BeiDou epoch has a GPS epoch at the same time
    gps_t = {m.tow_ms for m in msgs if m.sys == "G"}
    bds_t = [m.tow_ms for m in msgs if m.sys == "C"]
    assert sum(t in gps_t for t in bds_t) >= 0.95 * len(bds_t)
    o = g.sats[next(iter(g.sats))][0]
    assert 2.0e7 < o.pr_m < 2.6e7 and 10 < o.cn0 < 60 and 0 <= o.lock < 1024


def read_rinex_phase(fn):
    """{sec_of_day: {sat: {code: cycles}}} for all L* observables in a RINEX 3 obs file."""
    types, out, hdr, t, cur = {}, {}, True, None, None
    for l in open(fn):
        if hdr:
            if "SYS / # / OBS TYPES" in l:
                if l[0] != " ":
                    cur = l[0]
                    types[cur] = []
                types[cur] += l[7:58].split()
            hdr = "END OF HEADER" not in l
            continue
        if l.startswith(">"):
            f = l[1:].split()
            t = int(f[3]) * 3600 + int(f[4]) * 60 + round(float(f[5]))
            out[t] = {}
            continue
        sat = l[:3].replace(" ", "0")
        for k, ty in enumerate(types.get(l[0], [])):
            s = l[3 + 16 * k:3 + 16 * k + 14].strip()
            if ty.startswith("L") and s:
                out[t].setdefault(sat, {})[ty[1:]] = float(s)
    return out


@needs_rtklib
def test_msm7_phase_matches_rtklib(tmp_path):
    subprocess.run([sys.executable, str(ROOT / "tools/prepare.py"), str(DS), str(tmp_path)],
                   check=True, capture_output=True)
    ref = read_rinex_phase(tmp_path / "base.obs")
    raw = (tmp_path / "base.rtcm3").read_bytes()
    n = 0
    for _, mt, fr in gnsslog.iter_frames(raw):
        m = rtcm.decode_msm7(fr) if mt in (1077, 1097, 1127) else None
        if not m:
            continue
        t = (m.tow_ms // 1000) % 86400
        for sat, obs in m.sats.items():
            for o in obs:
                r = ref.get(t, {}).get(sat, {}).get(o.code)
                if r is None or o.cp_cyc is None:
                    continue
                d = o.cp_cyc - r
                assert abs(d - round(d)) < 0.002, (t, sat, o.code, o.cp_cyc, r)
                n += 1
    assert n > 1000
```
- [ ] **Step 2: Run the tests and see them fail**

Run: `python3 -m pytest tests/test_rtcm.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass'`

- [ ] **Step 3: Implement**

`compass/__init__.py`:
```python
"""Dual-antenna GNSS heading solver (see docs/superpowers/specs/2026-12-10-heading-solver-design.md)."""
```

`compass/config.py`:
```python
from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    baseline_m: float = 0.893
    # masks
    elev_mask_deg: float = 15.0
    cn0_mask: float = 33.0
    # search
    grid_step_deg: float = 2.5
    max_tilt_deg: float = 45.0
    stack_k: int = 5
    stack_spread_deg: float = 10.0
    ratio_min: float = 1.3
    # least squares / validation
    sigma_phase_cyc: float = 0.02
    sigma_len_m: float = 0.01
    len_tol_m: float = 0.03
    res_rms_max_cyc: float = 0.1
    min_dd: int = 6
    min_systems: int = 2
    # acquisition
    agree_n: int = 3
    agree_deg: float = 2.0
    # tracking
    res_slip_cyc: float = 0.25
    refix_res_max_cyc: float = 0.1
    gf_jump_m: float = 0.05
    hold_min_sats: int = 5
    hold_timeout_s: float = 30.0
    xcheck_every: int = 10
    xcheck_ratio: float = 2.0
    xcheck_deg: float = 5.0
    # mounting: None = report raw baseline azimuth/tilt (dataset convention)
    rover_side: str | None = None        # "port" | "starboard" | None
    heading_offset_deg: float = 0.0
```

`compass/geo.py`:
```python
import math

import numpy as np


def azimuth_deg(b) -> float:
    return math.degrees(math.atan2(b[0], b[1])) % 360.0


def tilt_deg(b) -> float:
    return math.degrees(math.atan2(b[2], math.hypot(b[0], b[1])))


def angdiff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def circ_spread(degs) -> float:
    d = list(degs)
    return max((angdiff(x, y) for x in d for y in d), default=0.0)


def circ_median(degs) -> float:
    d = np.asarray(list(degs), float)
    ref = math.degrees(math.atan2(np.sin(np.radians(d)).mean(), np.cos(np.radians(d)).mean()))
    return (ref + float(np.median((d - ref + 180.0) % 360.0 - 180.0))) % 360.0
```

`compass/rtcm.py`:
```python
"""RTCM3 MSM7 and broadcast-ephemeris decoding for the LC29H(AA) streams."""
from dataclasses import dataclass, field

C = 299792458.0
RANGE_MS = C * 1e-3
WEEK_MS = 604800 * 1000
L5_HZ = 1176.45e6

SYS = {1077: "G", 1097: "E", 1117: "J", 1127: "C"}
FREQ = {
    ("G", "1"): 1575.42e6, ("G", "2"): 1227.60e6, ("G", "5"): L5_HZ,
    ("J", "1"): 1575.42e6, ("J", "2"): 1227.60e6, ("J", "5"): L5_HZ,
    ("E", "1"): 1575.42e6, ("E", "5"): L5_HZ, ("E", "7"): 1207.14e6, ("E", "8"): 1191.795e6,
    ("E", "6"): 1278.75e6,
    ("C", "2"): 1561.098e6, ("C", "1"): 1575.42e6, ("C", "5"): L5_HZ, ("C", "7"): 1207.14e6,
    ("C", "6"): 1268.52e6, ("C", "8"): 1191.795e6,
}
# MSM signal-mask index (1-based, MSB first) -> RINEX code (as RTKLIB rtcm3.c msm_sig_*)
SIG = {
    "G": {2: "1C", 3: "1P", 4: "1W", 8: "2C", 9: "2P", 10: "2W", 15: "2S", 16: "2L", 17: "2X",
          22: "5I", 23: "5Q", 24: "5X", 30: "1S", 31: "1L", 32: "1X"},
    "J": {2: "1C", 15: "2S", 16: "2L", 17: "2X", 22: "5I", 23: "5Q", 24: "5X", 30: "1S", 31: "1L",
          32: "1X"},
    "E": {2: "1C", 3: "1A", 4: "1B", 5: "1X", 6: "1Z", 8: "6C", 9: "6A", 10: "6B", 11: "6X", 12: "6Z",
          14: "7I", 15: "7Q", 16: "7X", 18: "8I", 19: "8Q", 20: "8X", 22: "5I", 23: "5Q", 24: "5X"},
    "C": {2: "2I", 3: "2Q", 4: "2X", 8: "6I", 9: "6Q", 10: "6X", 14: "7I", 15: "7Q", 16: "7X",
          22: "5D", 23: "5P", 24: "5X", 25: "7D", 30: "1D", 31: "1P", 32: "1X"},
}


class Bits:
    """MSB-first bit reader over an RTCM3 payload."""

    def __init__(self, payload: bytes):
        self.v = int.from_bytes(payload, "big")
        self.n = len(payload) * 8
        self.pos = 0

    def u(self, k: int) -> int:
        self.pos += k
        return (self.v >> (self.n - self.pos)) & ((1 << k) - 1)

    def s(self, k: int) -> int:
        x = self.u(k)
        return x - (1 << k) if x >> (k - 1) else x


@dataclass
class SigObs:
    code: str            # RINEX code, e.g. "1C"
    freq_hz: float
    pr_m: float | None   # pseudorange (diagnostics only)
    cp_cyc: float | None  # carrier phase, cycles (same sign as range)
    cn0: float           # dB-Hz
    lock: int            # MSM7 extended lock-time indicator (0..1023); a decrease = slip
    half: bool           # half-cycle ambiguity unresolved


@dataclass
class MsmMsg:
    sys: str
    tow_ms: int          # GPS time of week, ms (BeiDou converted)
    multi: bool          # more MSM messages follow for this epoch
    sats: dict = field(default_factory=dict)   # "G05" -> [SigObs]


def decode_msm7(frame: bytes) -> MsmMsg | None:
    b = Bits(frame[3:-3])
    mt = b.u(12)
    sys = SYS.get(mt)
    if sys is None:
        return None
    b.u(12)                                   # reference station id
    tow = b.u(30)
    tow_ms = (tow + 14000) % WEEK_MS if sys == "C" else tow
    multi = bool(b.u(1))
    b.u(3); b.u(7); b.u(2); b.u(2); b.u(1); b.u(3)   # IODS, reserved, clk steer, ext clk, smooth, interval
    satmask, sigmask = b.u(64), b.u(32)
    sats = [i + 1 for i in range(64) if satmask >> (63 - i) & 1]
    sigs = [i + 1 for i in range(32) if sigmask >> (31 - i) & 1]
    ncell = len(sats) * len(sigs)
    if ncell > 64:
        return None
    cellmask = b.u(ncell) if ncell else 0
    pairs = [(s, g) for s in sats for g in sigs]
    cells = [pairs[k] for k in range(ncell) if cellmask >> (ncell - 1 - k) & 1]
    ns, nc = len(sats), len(cells)
    rint = [b.u(8) for _ in range(ns)]
    [b.u(4) for _ in range(ns)]               # extended satellite info
    rmod = [b.u(10) for _ in range(ns)]
    [b.s(14) for _ in range(ns)]              # rough phase-range rate
    fpr = [b.s(20) for _ in range(nc)]
    fcp = [b.s(24) for _ in range(nc)]
    lock = [b.u(10) for _ in range(nc)]
    half = [b.u(1) for _ in range(nc)]
    cnr = [b.u(10) for _ in range(nc)]
    [b.s(15) for _ in range(nc)]              # fine phase-range rate
    rough = {s: (None if rint[k] == 255 else rint[k] + rmod[k] / 1024.0) for k, s in enumerate(sats)}
    out: dict[str, list[SigObs]] = {}
    for k, (s, g) in enumerate(cells):
        code = SIG[sys].get(g)
        if code is None or rough[s] is None:
            continue
        f = FREQ.get((sys, code[0]))
        if f is None:
            continue
        pr = None if fpr[k] == -(1 << 19) else (rough[s] + fpr[k] * 2.0 ** -29) * RANGE_MS
        cp = None if fcp[k] == -(1 << 23) else (rough[s] + fcp[k] * 2.0 ** -31) * RANGE_MS * f / C
        out.setdefault(f"{sys}{s:02d}", []).append(
            SigObs(code, f, pr, cp, cnr[k] / 16.0, lock[k], bool(half[k])))
    return MsmMsg(sys, tow_ms, multi, out)
```

`pyrightconfig.json`:
```json
{
  "extraPaths": ["tools", ".", "tests"]
}
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_rtcm.py -q -p no:asyncio`
Expected: 4 passed. The RINEX test needs `third_party/RTKLIB`; if it's missing, run `scripts/build_rtklib.sh` first.

If `test_msm7_phase_matches_rtklib` fails, print the first mismatching `(sat, code)`. The likely causes are a bit-width or field-order error, so recheck the MSM7 field list against RTCM 10403.3 Table 3.5-79/80 (DF405 20 bits, DF406 24, DF407 10, DF420 1, DF408 10, DF404 15). Do not loosen the tolerance.

- [ ] **Step 5: Commit**

```bash
git add compass/ tests/conftest.py tests/test_rtcm.py pyrightconfig.json
git commit -m "compass: package skeleton, config, geo helpers, MSM7 decoder

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 2: Broadcast ephemeris decoding (1019, 1042, 1046)

**Files:**
- Modify: `compass/rtcm.py` (append)
- Test: `tests/test_rtcm.py` (append)

**Interfaces:**
- Produces: `rtcm.Eph` dataclass with fields
  `sat: str, week: int, toe: float, toc: float, sqrtA, e, i0, omega0, omega, M0, dn, idot, omegadot, cuc, cus, crc, crs, cic, cis, af0, af1, af2: float, iode: int, health: int`.
  All angles in radians and rates in rad/s. `toe` is in the satellite's own system time (BeiDou: BDT).
  Also `rtcm.decode_eph(frame: bytes) -> Eph | None` and `rtcm.EPH_TYPES = (1019, 1042, 1046)`.

- [ ] **Step 1: Write the failing test**

Append to `tests/test_rtcm.py`:
```python
def test_decode_eph_plausible():
    raw = (DS / "base.rtcm3").read_bytes()
    ephs = [rtcm.decode_eph(fr) for _, mt, fr in gnsslog.iter_frames(raw) if mt in rtcm.EPH_TYPES]
    ephs = [e for e in ephs if e]
    by = {s: [e for e in ephs if e.sat[0] == s] for s in "GEC"}
    assert all(by[s] for s in "GEC"), {s: len(v) for s, v in by.items()}
    for e in by["G"]:
        assert 5150 < e.sqrtA < 5160 and 0 <= e.e < 0.05
        assert 0.85 < e.i0 < 1.05                     # ~55 deg
        assert 0 <= e.toe < 604800 and e.toe % 16 == 0
    for e in by["E"]:
        assert 5435 < e.sqrtA < 5445 and 0.9 < e.i0 < 1.05   # ~56 deg
    for e in by["C"]:
        assert 5280 < e.sqrtA < 6500                  # MEO ~5282, IGSO ~6493
```

- [ ] **Step 2: Run and see it fail**

Run: `python3 -m pytest tests/test_rtcm.py::test_decode_eph_plausible -q -p no:asyncio`
Expected: FAIL with `AttributeError: module 'compass.rtcm' has no attribute 'decode_eph'`

- [ ] **Step 3: Implement (append to `compass/rtcm.py`)**

```python
PI = 3.1415926535898           # GPS ICD value
EPH_TYPES = (1019, 1042, 1046)
_SC = PI                       # semicircles -> radians


@dataclass
class Eph:
    sat: str
    week: int
    toe: float
    toc: float
    sqrtA: float
    e: float
    i0: float
    omega0: float
    omega: float
    M0: float
    dn: float
    idot: float
    omegadot: float
    cuc: float
    cus: float
    crc: float
    crs: float
    cic: float
    cis: float
    af0: float
    af1: float
    af2: float
    iode: int
    health: int


# (name or None, bits, signed, scale) in transmission order after the 12-bit message number
_GPS1019 = [("prn", 6, 0, 1), ("week", 10, 0, 1), (None, 4, 0, 1), (None, 2, 0, 1),
            ("idot", 14, 1, 2**-43 * _SC), ("iode", 8, 0, 1), ("toc", 16, 0, 16),
            ("af2", 8, 1, 2**-55), ("af1", 16, 1, 2**-43), ("af0", 22, 1, 2**-31), (None, 10, 0, 1),
            ("crs", 16, 1, 2**-5), ("dn", 16, 1, 2**-43 * _SC), ("M0", 32, 1, 2**-31 * _SC),
            ("cuc", 16, 1, 2**-29), ("e", 32, 0, 2**-33), ("cus", 16, 1, 2**-29),
            ("sqrtA", 32, 0, 2**-19), ("toe", 16, 0, 16), ("cic", 16, 1, 2**-29),
            ("omega0", 32, 1, 2**-31 * _SC), ("cis", 16, 1, 2**-29), ("i0", 32, 1, 2**-31 * _SC),
            ("crc", 16, 1, 2**-5), ("omega", 32, 1, 2**-31 * _SC), ("omegadot", 24, 1, 2**-43 * _SC),
            (None, 8, 1, 1), ("health", 6, 0, 1)]
_GAL1046 = [("prn", 6, 0, 1), ("week", 12, 0, 1), ("iode", 10, 0, 1), (None, 8, 0, 1),
            ("idot", 14, 1, 2**-43 * _SC), ("toc", 14, 0, 60), ("af2", 6, 1, 2**-59),
            ("af1", 21, 1, 2**-46), ("af0", 31, 1, 2**-34), ("crs", 16, 1, 2**-5),
            ("dn", 16, 1, 2**-43 * _SC), ("M0", 32, 1, 2**-31 * _SC), ("cuc", 16, 1, 2**-29),
            ("e", 32, 0, 2**-33), ("cus", 16, 1, 2**-29), ("sqrtA", 32, 0, 2**-19),
            ("toe", 14, 0, 60), ("cic", 16, 1, 2**-29), ("omega0", 32, 1, 2**-31 * _SC),
            ("cis", 16, 1, 2**-29), ("i0", 32, 1, 2**-31 * _SC), ("crc", 16, 1, 2**-5),
            ("omega", 32, 1, 2**-31 * _SC), ("omegadot", 24, 1, 2**-43 * _SC),
            (None, 10, 1, 1), (None, 10, 1, 1), ("health", 2, 0, 1)]
_BDS1042 = [("prn", 6, 0, 1), ("week", 13, 0, 1), (None, 4, 0, 1), ("idot", 14, 1, 2**-43 * _SC),
            ("iode", 5, 0, 1), ("toc", 17, 0, 8), ("af2", 11, 1, 2**-66), ("af1", 22, 1, 2**-50),
            ("af0", 24, 1, 2**-33), (None, 5, 0, 1), ("crs", 18, 1, 2**-6),
            ("dn", 16, 1, 2**-43 * _SC), ("M0", 32, 1, 2**-31 * _SC), ("cuc", 18, 1, 2**-31),
            ("e", 32, 0, 2**-33), ("cus", 18, 1, 2**-31), ("sqrtA", 32, 0, 2**-19),
            ("toe", 17, 0, 8), ("cic", 18, 1, 2**-31), ("omega0", 32, 1, 2**-31 * _SC),
            ("cis", 18, 1, 2**-31), ("i0", 32, 1, 2**-31 * _SC), ("crc", 18, 1, 2**-6),
            ("omega", 32, 1, 2**-31 * _SC), ("omegadot", 24, 1, 2**-43 * _SC),
            (None, 10, 1, 1), (None, 10, 1, 1), ("health", 1, 0, 1)]
_EPH = {1019: ("G", _GPS1019), 1046: ("E", _GAL1046), 1042: ("C", _BDS1042)}


def decode_eph(frame: bytes) -> Eph | None:
    b = Bits(frame[3:-3])
    mt = b.u(12)
    if mt not in _EPH:
        return None
    sysc, spec = _EPH[mt]
    v = {}
    for name, bits, signed, scale in spec:
        x = b.s(bits) if signed else b.u(bits)
        if name:
            v[name] = x * scale
    prn = int(v.pop("prn"))
    if prn == 0:
        return None
    return Eph(sat=f"{sysc}{prn:02d}", week=int(v.pop("week")), iode=int(v.pop("iode")),
               health=int(v.pop("health")), **v)
```

- [ ] **Step 4: Run the test and see it pass**

Run: `python3 -m pytest tests/test_rtcm.py -q -p no:asyncio`
Expected: 5 passed

- [ ] **Step 5: Commit**

```bash
git add compass/rtcm.py tests/test_rtcm.py
git commit -m "compass: decode GPS/Galileo/BeiDou broadcast ephemeris

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 3: Receiver decoder (bytes → epochs, position, ephemeris)

**Files:**
- Create: `compass/receiver.py`, `tests/test_receiver.py`

**Interfaces:**
- Consumes: `rtcm.decode_msm7`, `rtcm.decode_eph`, `rtcm.EPH_TYPES`, `gnsslog.iter_frames`, `gnsslog.sentences`.
- Produces:
  - `ReceiverEpoch(tow_ms: int, sats: dict[str, list[SigObs]], pos_llh: tuple[float, float, float] | None)`.
  - `ReceiverDecoder(eph_sink=None)`, where `eph_sink` is a callable taking an `Eph` (e.g. `EphStore.add`).
  - `ReceiverDecoder.feed(data: bytes) -> list[ReceiverEpoch]`.
- Rules:
  - MSM epochs are dropped until an RMC with status `A` has been seen. This removes the cold-start bogus time-of-week.
  - An epoch is emitted when an MSM message with `multi == False` arrives, or when an MSM with a different `tow_ms` arrives.
  - `pos_llh` is (lat°, lon°, ellipsoidal height m = altitude + geoid separation) from the latest GGA with fix quality > 0.

- [ ] **Step 1: Write the failing tests**

`tests/test_receiver.py`:
```python
import pathlib, statistics

from compass.receiver import ReceiverDecoder

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT2 = ROOT / "data/outdoor/2026-12-09_static-north_2min"
COLD = ROOT / "data/indoor-hard/2026-12-09_window_rover-cold-start_10min"


def test_epochs_complete_and_one_per_second():
    eps = ReceiverDecoder().feed((OUT2 / "base.rtcm3").read_bytes())
    assert len(eps) > 60
    tows = [e.tow_ms for e in eps]
    assert all(b > a for a, b in zip(tows, tows[1:]))
    steps = [b - a for a, b in zip(tows, tows[1:])]
    assert statistics.median(steps) == 1000
    e = eps[len(eps) // 2]
    assert {s[0] for s in e.sats} >= {"G", "E", "C"}
    assert e.pos_llh is not None and 50 < e.pos_llh[0] < 70


def test_chunked_feed_equals_whole_feed():
    raw = (OUT2 / "rover.rtcm3").read_bytes()
    whole = ReceiverDecoder().feed(raw)
    d, chunked = ReceiverDecoder(), []
    for i in range(0, len(raw), 777):
        chunked += d.feed(raw[i:i + 777])
    assert [e.tow_ms for e in chunked] == [e.tow_ms for e in whole]
    assert sum(len(e.sats) for e in chunked) == sum(len(e.sats) for e in whole)


def test_cold_start_bogus_tow_dropped():
    eps = ReceiverDecoder().feed((COLD / "rover.rtcm3").read_bytes())
    med = statistics.median(e.tow_ms for e in eps)
    assert all(abs(e.tow_ms - med) < 6 * 3600 * 1000 for e in eps)


def test_ephemeris_goes_to_sink():
    got = []
    ReceiverDecoder(eph_sink=got.append).feed((OUT2 / "base.rtcm3").read_bytes())
    assert {e.sat[0] for e in got} >= {"G", "E", "C"}
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_receiver.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.receiver'`

- [ ] **Step 3: Implement `compass/receiver.py`**

```python
"""One receiver's byte stream -> ReceiverEpochs (MSM7), ephemerides, NMEA position."""
import pathlib, sys
from dataclasses import dataclass, field

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "tools"))
import gnsslog  # noqa: E402  (shared RTCM framing / NMEA helpers in tools/)
from compass import rtcm  # noqa: E402


@dataclass
class ReceiverEpoch:
    tow_ms: int
    sats: dict = field(default_factory=dict)      # "G05" -> [SigObs]
    pos_llh: tuple | None = None                  # (lat deg, lon deg, ellipsoidal h m)


def _llh_from_gga(f):
    try:
        if f[5] in ("", "0"):
            return None
        lat = int(f[1][:2]) + float(f[1][2:]) / 60.0
        lon = int(f[3][:3]) + float(f[3][3:]) / 60.0
        if f[2] == "S":
            lat = -lat
        if f[4] == "W":
            lon = -lon
        return (lat, lon, float(f[8]) + float(f[10] or 0.0))
    except (ValueError, IndexError):
        return None


class ReceiverDecoder:
    KEEP = 2048   # max bytes carried between feeds (an RTCM3 frame is <= 1029 bytes)

    def __init__(self, eph_sink=None):
        self.buf = b""
        self.eph_sink = eph_sink
        self.time_ok = False
        self.llh = None
        self.cur: ReceiverEpoch | None = None

    def feed(self, data: bytes) -> list[ReceiverEpoch]:
        buf = self.buf + data
        items = [(off, off + len(fr), 0, (mt, fr)) for off, mt, fr in gnsslog.iter_frames(buf)]
        for off, kind, f in gnsslog.sentences(buf, ("GGA", "RMC")):
            items.append((off, buf.index(b"*", off) + 3, 1, (kind, f)))
        items.sort(key=lambda x: x[0])
        out, consumed = [], 0
        for off, end, k, v in items:
            if off < consumed:
                continue
            consumed = end
            if k == 1:
                self._nmea(*v)
            else:
                out += self._rtcm(*v)
        tail = buf[consumed:]
        self.buf = tail[-self.KEEP:]
        return out

    def _nmea(self, kind, f):
        if kind.endswith("RMC") and len(f) > 8 and f[1] == "A" and len(f[8]) == 6 and int(f[8][4:6]) < 80:
            self.time_ok = True
        elif kind.endswith("GGA"):
            llh = _llh_from_gga(f)
            if llh:
                self.llh = llh

    def _flush(self):
        ep, self.cur = self.cur, None
        return [ep] if ep is not None else []

    def _rtcm(self, mt, fr):
        if mt in rtcm.EPH_TYPES:
            e = rtcm.decode_eph(fr)
            if e and self.eph_sink:
                self.eph_sink(e)
            return []
        m = rtcm.decode_msm7(fr)
        if m is None or not self.time_ok:
            return []
        out = []
        if self.cur is not None and self.cur.tow_ms != m.tow_ms:
            out += self._flush()
        if self.cur is None:
            self.cur = ReceiverEpoch(m.tow_ms, {}, self.llh)
        self.cur.sats.update(m.sats)
        if not m.multi:
            out += self._flush()
        return out
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_receiver.py -q -p no:asyncio`
Expected: 4 passed

- [ ] **Step 5: Commit**

```bash
git add compass/receiver.py tests/test_receiver.py
git commit -m "compass: receiver decoder (epochs, position, ephemeris; cold-start guard)

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 4: Orbits, ephemeris store with disk cache, geometry

**Files:**
- Create: `compass/orbits.py`, `tests/test_orbits.py`

**Interfaces:**
- Consumes: `rtcm.Eph`, `ReceiverDecoder`, `afm.los` and RTKLIB `rnx2rtkp` (test only).
- Produces:
  - `sat_ecef(eph: Eph, tow_s: float) -> np.ndarray`. `tow_s` is GPS time of week; BeiDou is converted internally.
  - `llh_to_ecef(lat_deg, lon_deg, h_m) -> np.ndarray` and `enu_matrix(lat_deg, lon_deg) -> np.ndarray` (rows E, N, U).
  - `EphStore` with `.add(eph)`, `.get(sat, tow_s) -> Eph | None`, `.save(path, now=None)` and `EphStore.load(path, now=None, max_age_s=4*3600) -> EphStore`.
  - `geometry(store, sats, tow_ms, llh) -> dict[str, tuple[np.ndarray, float]]`, mapping each satellite to its (unit ENU vector receiver→satellite, elevation in degrees). It contains only GPS, Galileo and non-GEO BeiDou satellites with an ephemeris (GPS also needs health 0).

- [ ] **Step 1: Write the failing tests**

`tests/test_orbits.py`:
```python
import math, pathlib, subprocess, sys

import numpy as np
import pytest

import afm
from compass import geo, orbits
from compass.receiver import ReceiverDecoder

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT2 = ROOT / "data/outdoor/2026-12-09_static-north_2min"


def test_llh_ecef_enu():
    x = orbits.llh_to_ecef(0.0, 0.0, 0.0)
    assert x == pytest.approx([6378137.0, 0.0, 0.0])
    R = orbits.enu_matrix(0.0, 0.0)
    assert R @ np.array([0, 0, 1.0]) == pytest.approx([0, 1, 0])   # +Z is north at lat 0
    assert R @ np.array([1.0, 0, 0]) == pytest.approx([0, 0, 1])   # +X is up at (0,0)


needs_rtklib = pytest.mark.skipif(
    not (ROOT / "third_party/RTKLIB/app/consapp/rnx2rtkp/gcc/rnx2rtkp").exists(),
    reason="run scripts/build_rtklib.sh")


@needs_rtklib
def test_geometry_matches_rtklib(tmp_path):
    """Our line of sight vs RTKLIB's single-point az/el (0.1 deg resolution)."""
    subprocess.run([sys.executable, str(ROOT / "tools/prepare.py"), str(OUT2), str(tmp_path)],
                   check=True, capture_output=True)
    subprocess.run([str(ROOT / "third_party/RTKLIB/app/consapp/rnx2rtkp/gcc/rnx2rtkp"), "-p", "0",
                    "-y", "2", "-sys", "G,E,C", "-o", str(tmp_path / "sp.pos"),
                    str(tmp_path / "base.obs"), str(tmp_path / "base.nav")],
                   check=True, capture_output=True)
    ref = {}
    for l in open(tmp_path / "sp.pos.stat"):
        if l.startswith("$SAT"):
            f = l.split(",")
            ref[(round(float(f[2]) * 1000), f[3])] = (float(f[5]), float(f[6]))
    store = orbits.EphStore()
    eps = ReceiverDecoder(eph_sink=store.add).feed((tmp_path / "base.rtcm3").read_bytes())
    n = 0
    for ep in eps:
        for sat, (u, el) in orbits.geometry(store, set(ep.sats), ep.tow_ms, ep.pos_llh).items():
            r = ref.get((ep.tow_ms, sat))
            if not r or r[1] < 5:
                continue
            sep = math.degrees(math.acos(min(1.0, float(u @ afm.los(*r)))))
            assert sep < 0.15, (sat, ep.tow_ms, sep)
            n += 1
    assert n > 1000


def test_store_prefers_nearest_toe_and_cache_roundtrip(tmp_path):
    raw = (OUT2 / "base.rtcm3").read_bytes()
    store = orbits.EphStore()
    ReceiverDecoder(eph_sink=store.add).feed(raw)
    sat = next(s for s in store.eph if s[0] == "G")
    e = store.get(sat, next(iter(store.eph[sat].values())).toe + 60)
    assert e is not None
    assert store.get(sat, (e.toe + 7 * 3600) % 604800) is None          # > 4 h from any toe
    p = tmp_path / "eph.json"
    store.save(p, now=1000.0)
    again = orbits.EphStore.load(p, now=1000.0 + 3600)
    assert again.get(sat, e.toe + 60) == e
    stale = orbits.EphStore.load(p, now=1000.0 + 5 * 3600)
    assert stale.get(sat, e.toe + 60) is None
    assert orbits.EphStore.load(tmp_path / "missing.json").eph == {}
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_orbits.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.orbits'`

- [ ] **Step 3: Implement `compass/orbits.py`**

```python
"""Broadcast-orbit satellite positions and receiver->satellite geometry.

Light time and Earth rotation during signal travel are ignored: they move the line of
sight by ~1e-5 rad, i.e. ~10 um over a 0.9 m baseline.
"""
import json, math, time
from dataclasses import asdict

import numpy as np

from compass.rtcm import Eph

WGS84_A, WGS84_F = 6378137.0, 1 / 298.257223563
MU = {"G": 3.986005e14, "E": 3.986004418e14, "C": 3.986004418e14}
OMGE = {"G": 7.2921151467e-5, "E": 7.2921151467e-5, "C": 7.292115e-5}
HALF_WEEK = 302400.0
MAX_AGE_S = 4 * 3600


def _wrap(dt):
    return (dt + HALF_WEEK) % (2 * HALF_WEEK) - HALF_WEEK


def _sys_time(sat: str, tow_s: float) -> float:
    return tow_s - 14.0 if sat[0] == "C" else tow_s


def is_bds_geo(sat: str) -> bool:
    return sat[0] == "C" and (int(sat[1:]) <= 5 or int(sat[1:]) >= 59)


def sat_ecef(eph: Eph, tow_s: float) -> np.ndarray:
    s = eph.sat[0]
    A = eph.sqrtA ** 2
    tk = _wrap(_sys_time(eph.sat, tow_s) - eph.toe)
    n = math.sqrt(MU[s] / A ** 3) + eph.dn
    M = eph.M0 + n * tk
    E = M
    for _ in range(30):
        dE = (M - E + eph.e * math.sin(E)) / (1 - eph.e * math.cos(E))
        E += dE
        if abs(dE) < 1e-13:
            break
    v = math.atan2(math.sqrt(1 - eph.e ** 2) * math.sin(E), math.cos(E) - eph.e)
    phi = v + eph.omega
    s2, c2 = math.sin(2 * phi), math.cos(2 * phi)
    u = phi + eph.cus * s2 + eph.cuc * c2
    r = A * (1 - eph.e * math.cos(E)) + eph.crs * s2 + eph.crc * c2
    i = eph.i0 + eph.idot * tk + eph.cis * s2 + eph.cic * c2
    x, y = r * math.cos(u), r * math.sin(u)
    W = eph.omega0 + (eph.omegadot - OMGE[s]) * tk - OMGE[s] * eph.toe
    return np.array([x * math.cos(W) - y * math.cos(i) * math.sin(W),
                     x * math.sin(W) + y * math.cos(i) * math.cos(W),
                     y * math.sin(i)])


def llh_to_ecef(lat_deg: float, lon_deg: float, h_m: float) -> np.ndarray:
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    e2 = WGS84_F * (2 - WGS84_F)
    N = WGS84_A / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return np.array([(N + h_m) * math.cos(la) * math.cos(lo),
                     (N + h_m) * math.cos(la) * math.sin(lo),
                     (N * (1 - e2) + h_m) * math.sin(la)])


def enu_matrix(lat_deg: float, lon_deg: float) -> np.ndarray:
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    return np.array([[-math.sin(lo), math.cos(lo), 0.0],
                     [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
                     [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])


class EphStore:
    def __init__(self):
        self.eph: dict[str, dict[tuple, Eph]] = {}

    def add(self, e: Eph) -> None:
        self.eph.setdefault(e.sat, {})[(int(e.toe), e.iode)] = e

    def get(self, sat: str, tow_s: float) -> Eph | None:
        best, bd = None, None
        for e in self.eph.get(sat, {}).values():
            d = abs(_wrap(_sys_time(sat, tow_s) - e.toe))
            if d <= MAX_AGE_S and (bd is None or d < bd):
                best, bd = e, d
        return best

    def save(self, path, now: float | None = None) -> None:
        data = {"saved_unix": time.time() if now is None else now,
                "eph": [asdict(e) for d in self.eph.values() for e in d.values()]}
        with open(path, "w") as f:
            json.dump(data, f)

    @classmethod
    def load(cls, path, now: float | None = None, max_age_s: float = MAX_AGE_S) -> "EphStore":
        s = cls()
        try:
            with open(path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return s
        if (time.time() if now is None else now) - data.get("saved_unix", 0) > max_age_s:
            return s
        for d in data.get("eph", []):
            s.add(Eph(**d))
        return s


def geometry(store: EphStore, sats, tow_ms: int, llh) -> dict:
    rx = llh_to_ecef(*llh)
    R = enu_matrix(llh[0], llh[1])
    t = tow_ms / 1000.0
    out = {}
    for s in sats:
        if s[0] not in "GEC" or is_bds_geo(s):
            continue
        e = store.get(s, t)
        if e is None or (s[0] == "G" and e.health):
            continue
        d = sat_ecef(e, t) - rx
        u = R @ (d / np.linalg.norm(d))
        out[s] = (u, math.degrees(math.asin(max(-1.0, min(1.0, u[2])))))
    return out
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_orbits.py -q -p no:asyncio`
Expected: 3 passed. If the geometry test fails for BeiDou only, check the −14 s BDT conversion and `OMGE["C"]`; if it fails for all systems, check `enu_matrix` and the sign of `W`.

- [ ] **Step 5: Commit**

```bash
git add compass/orbits.py tests/test_orbits.py
git commit -m "compass: broadcast orbits, ephemeris store with disk cache, geometry

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 5: Sources: replay, epoch pairing, live TCP/serial

**Files:**
- Create: `compass/io.py`, `tests/test_io.py`

**Interfaces:**
- Consumes: `ReceiverDecoder`, `ReceiverEpoch`, `EphStore`.
- Produces:
  - `replay(dataset_dir, store) -> list[tuple[ReceiverEpoch, ReceiverEpoch]]`: (base, rover) pairs in time order.
  - `Pairer(max_age_ms=5000)` with `.add(role: "base"|"rover", ep) -> list[tuple[ReceiverEpoch, ReceiverEpoch]]`.
  - `open_stream(url)`, where url is `tcp://host:port` or `serial:///dev/ttyACM2[?baud=115200]`. It returns an object with `.fileno()`, `.read_some() -> bytes` and `.write(bytes)`.
  - `live(base_url, rover_url, store, enable_msm=True)`: a generator of pairs. With `enable_msm`, it sends `$PAIR432,1` and `$PAIR436,1` to both streams first.

- [ ] **Step 1: Write the failing tests**

`tests/test_io.py`:
```python
import pathlib

from compass import io, orbits
from compass.receiver import ReceiverEpoch

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT2 = ROOT / "data/outdoor/2026-12-09_static-north_2min"


def test_replay_pairs_by_time():
    store = orbits.EphStore()
    pairs = io.replay(OUT2, store)
    assert len(pairs) > 60
    assert all(b.tow_ms == r.tow_ms for b, r in pairs)
    assert [b.tow_ms for b, _ in pairs] == sorted(b.tow_ms for b, _ in pairs)
    assert store.eph


def test_pairer_matches_and_expires():
    p = io.Pairer(max_age_ms=3000)
    assert p.add("base", ReceiverEpoch(1000)) == []
    assert p.add("base", ReceiverEpoch(2000)) == []
    got = p.add("rover", ReceiverEpoch(2000))
    assert [(b.tow_ms, r.tow_ms) for b, r in got] == [(2000, 2000)]
    p.add("base", ReceiverEpoch(9000))          # 1000 is now too old and is dropped
    assert p.add("rover", ReceiverEpoch(1000)) == []
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_io.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError` or `AttributeError` for `compass.io`

- [ ] **Step 3: Implement `compass/io.py`**

```python
"""Byte sources: dataset replay and live TCP/serial streams, plus base/rover epoch pairing."""
import pathlib, select, socket
from urllib.parse import urlparse, parse_qs

from compass.receiver import ReceiverDecoder, gnsslog


def replay(dataset_dir, store) -> list:
    d = pathlib.Path(dataset_dir)
    base = ReceiverDecoder(store.add).feed((d / "base.rtcm3").read_bytes())
    rover = {e.tow_ms: e for e in ReceiverDecoder(store.add).feed((d / "rover.rtcm3").read_bytes())}
    return [(b, rover[b.tow_ms]) for b in base if b.tow_ms in rover]


class Pairer:
    def __init__(self, max_age_ms: int = 5000):
        self.max_age_ms = max_age_ms
        self.pending = {"base": {}, "rover": {}}
        self.latest = 0

    def add(self, role: str, ep) -> list:
        other = "rover" if role == "base" else "base"
        self.latest = max(self.latest, ep.tow_ms)
        out = []
        if ep.tow_ms in self.pending[other]:
            o = self.pending[other].pop(ep.tow_ms)
            out.append((ep, o) if role == "base" else (o, ep))
        elif self.latest - ep.tow_ms <= self.max_age_ms:
            self.pending[role][ep.tow_ms] = ep
        for r in self.pending.values():
            for t in [t for t in r if self.latest - t > self.max_age_ms]:
                del r[t]
        return out


class _Tcp:
    def __init__(self, host, port):
        self.s = socket.create_connection((host, port), timeout=10)
        self.s.setblocking(False)

    def fileno(self):
        return self.s.fileno()

    def read_some(self) -> bytes:
        try:
            data = self.s.recv(65536)
        except BlockingIOError:
            return b""
        if not data:
            raise ConnectionError("stream closed")
        return data

    def write(self, data: bytes):
        self.s.sendall(data)


class _Serial:
    def __init__(self, path, baud):
        import serial
        self.p = serial.Serial(path, baud, timeout=0)

    def fileno(self):
        return self.p.fileno()

    def read_some(self) -> bytes:
        return self.p.read(65536)

    def write(self, data: bytes):
        self.p.write(data)


def open_stream(url: str):
    u = urlparse(url)
    if u.scheme == "tcp":
        return _Tcp(u.hostname, u.port)
    if u.scheme == "serial":
        baud = int(parse_qs(u.query).get("baud", ["115200"])[0])
        return _Serial(u.path, baud)
    raise ValueError(f"unsupported source {url!r} (use tcp://host:port or serial:///dev/...)")


def live(base_url: str, rover_url: str, store, enable_msm: bool = True):
    streams = {"base": open_stream(base_url), "rover": open_stream(rover_url)}
    if enable_msm:
        for s in streams.values():
            s.write(gnsslog.nmea("PAIR432,1"))
            s.write(gnsslog.nmea("PAIR436,1"))
    dec = {r: ReceiverDecoder(store.add) for r in streams}
    pairer = Pairer()
    by_fd = {s.fileno(): r for r, s in streams.items()}
    while True:
        ready, _, _ = select.select(list(by_fd), [], [], 5.0)
        if not ready:
            raise TimeoutError("no data from receivers for 5 s")
        for fd in ready:
            role = by_fd[fd]
            for ep in dec[role].feed(streams[role].read_some()):
                yield from pairer.add(role, ep)
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_io.py -q -p no:asyncio`
Expected: 2 passed

- [ ] **Step 5: Commit**

```bash
git add compass/io.py tests/test_io.py
git commit -m "compass: replay, epoch pairing and live tcp/serial sources

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 6: Synthetic data, lock monitoring and double differences

**Files:**
- Create: `tests/synth.py`, `compass/epochs.py`, `tests/test_epochs.py`

**Interfaces:**
- Consumes: `ReceiverEpoch`, `SigObs`, `Config`, `rtcm.C`.
- Produces:
  - `LockMonitor()` with `.update(role, ep) -> set[tuple[str, str]]`: the (sat, code) pairs whose lock indicator dropped since the last epoch for that role.
  - `DDSet`, a dataclass with these fields (n rows, aligned):
    - `tow_ms: int`
    - `sat`, `ref`, `sys`: `list[str]`
    - `freq`, `lam`, `phi`, `el`: `np.ndarray (n,)`
    - `u`: `np.ndarray (n, 3)`
    - `slip`: `np.ndarray (n,) bool`
  - It also has `__len__`, `.subset(idx) -> DDSet` and `.rereference(sys, freq, new_ref) -> DDSet`.
  - `form_dd(base, rover, geom, cfg, slipped=frozenset()) -> DDSet`.
  - Test helpers: `synth.sky(n_per_sys=6, seed=0) -> dict[sat, (az, el)]` and `synth.epochs(b, sky, tow_ms, noise_cyc=0.0, seed=0, cn0=45.0, lock=10, extra_cycles=None) -> (base, rover, geom)`. `extra_cycles` maps (sat, code) to an integer added to the rover phase (a simulated slip).

- [ ] **Step 1: Write the synthetic helper and the failing tests**

`tests/synth.py`:
```python
"""Synthetic two-receiver epochs with a known baseline (ENU, rover - base)."""
import math, zlib

import numpy as np

from compass.receiver import ReceiverEpoch
from compass.rtcm import C, SigObs

CODES = {"G": [("1C", 1575.42e6), ("5Q", 1176.45e6)],
         "E": [("1C", 1575.42e6), ("5Q", 1176.45e6)],
         "C": [("2I", 1561.098e6), ("5P", 1176.45e6)]}
LLH = (59.33, 18.07, 30.0)


def unit(az, el):
    a, e = math.radians(az), math.radians(el)
    return np.array([math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), math.sin(e)])


def sky(n_per_sys=6, seed=0):
    rng = np.random.default_rng(seed)
    return {f"{s}{k + 6:02d}": (float(rng.uniform(0, 360)), float(rng.uniform(20, 85)))
            for s in "GEC" for k in range(n_per_sys)}


def _h(*parts):
    return zlib.crc32("/".join(parts).encode())


def epochs(b, sky_, tow_ms, noise_cyc=0.0, seed=0, cn0=45.0, lock=10, extra_cycles=None):
    rng = np.random.default_rng(seed)
    b = np.asarray(b, float)
    base, rover, geom = {}, {}, {}
    for sat, (az, el) in sky_.items():
        e = unit(az, el)
        geom[sat] = (e, el)
        rho = 2.2e7 + _h(sat) % 100000
        for code, f in CODES[sat[0]]:
            lam = C / f
            nb, nr = _h(sat, code, "b") % 997, _h(sat, code, "r") % 991
            xr = (extra_cycles or {}).get((sat, code), 0)
            cpb = rho / lam + nb + 3.3 / lam + rng.normal(0, noise_cyc)
            cpr = (rho - e @ b) / lam + nr + xr + 7.1 / lam + rng.normal(0, noise_cyc)
            base.setdefault(sat, []).append(SigObs(code, f, rho, cpb, cn0, lock, False))
            rover.setdefault(sat, []).append(SigObs(code, f, rho, cpr, cn0, lock, False))
    return ReceiverEpoch(tow_ms, base, LLH), ReceiverEpoch(tow_ms, rover, LLH), geom
```

`tests/test_epochs.py`:
```python
import numpy as np

import synth
from compass.config import Config
from compass.epochs import LockMonitor, form_dd
from compass.receiver import ReceiverEpoch
from compass.rtcm import SigObs

B = np.array([0.3, -0.8, 0.1]) * 0.893 / np.linalg.norm([0.3, -0.8, 0.1])


def is_int(x, tol=1e-6):
    return np.all(np.abs(x - np.round(x)) < tol)


def test_form_dd_sign_and_structure():
    sk = synth.sky()
    b, r, g = synth.epochs(B, sk, 1000)
    dd = form_dd(b, r, g, Config())
    # 3 systems x 2 bands x (6 sats - 1 ref)
    assert len(dd) == 30
    assert is_int(dd.phi - dd.u @ B / dd.lam)
    for k in range(len(dd)):
        grp = [j for j in range(len(dd)) if dd.sys[j] == dd.sys[k] and dd.freq[j] == dd.freq[k]]
        assert all(dd.ref[j] == dd.ref[k] for j in grp)
        assert sk[dd.ref[k]][1] >= max(sk[dd.sat[j]][1] for j in grp)   # ref is highest


def test_masks_exclude_low_cn0_low_elev_and_half_cycle():
    sk = synth.sky()
    b, r, g = synth.epochs(B, sk, 1000)
    sats = sorted(sk)
    b.sats[sats[0]][0].cn0 = 20.0                       # weak on base, band 1
    g[sats[1]] = (g[sats[1]][0], 5.0)                   # below elevation mask
    r.sats[sats[2]][1].half = True                      # half-cycle flag, band 5
    dd = form_dd(b, r, g, Config())
    rows = set(zip(dd.sat, dd.freq))
    assert (sats[0], b.sats[sats[0]][0].freq_hz) not in rows and sats[0] in dd.ref + dd.sat
    assert sats[1] not in dd.sat and sats[1] not in dd.ref
    assert (sats[2], r.sats[sats[2]][1].freq_hz) not in rows


def test_rereference_keeps_integer_property():
    b, r, g = synth.epochs(B, synth.sky(), 1000)
    dd = form_dd(b, r, g, Config())
    k = 0
    new = dd.rereference(dd.sys[k], dd.freq[k], dd.sat[k])
    assert len(new) == len(dd)
    grp = [j for j in range(len(new)) if new.sys[j] == dd.sys[k] and new.freq[j] == dd.freq[k]]
    assert all(new.ref[j] == dd.sat[k] for j in grp)
    assert dd.ref[k] in [new.sat[j] for j in grp]
    assert is_int(new.phi - new.u @ B / new.lam)


def test_lock_monitor_flags_decrease_only():
    m = LockMonitor()
    ep = lambda lock: ReceiverEpoch(0, {"G10": [SigObs("1C", 1575.42e6, 0, 0, 45, lock, False)]})
    assert m.update("base", ep(5)) == set()
    assert m.update("base", ep(9)) == set()
    assert m.update("base", ep(2)) == {("G10", "1C")}
    assert m.update("rover", ep(1)) == set()          # roles are independent


def test_slipped_rows_marked_and_ref_avoids_slipped():
    sk = synth.sky()
    b, r, g = synth.epochs(B, sk, 1000)
    gps = sorted((s for s in sk if s[0] == "G"), key=lambda s: -sk[s][1])
    top, other = gps[0], gps[3]
    dd = form_dd(b, r, g, Config(), slipped={(top, "1C"), (other, "1C")})
    l1 = [k for k in range(len(dd)) if dd.sys[k] == "G" and dd.freq[k] == 1575.42e6]
    assert all(dd.ref[k] != top for k in l1)
    flagged = {dd.sat[k] for k in l1 if dd.slip[k]}
    assert flagged == {top, other}
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_epochs.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.epochs'`

- [ ] **Step 3: Implement `compass/epochs.py`**

```python
"""Lock monitoring and within-system double differences per frequency."""
from dataclasses import dataclass, field, replace

import numpy as np

from compass.rtcm import C

# one signal per (system, frequency); first match wins
PREFER = ["1C", "1X", "2I", "1P", "5Q", "5X", "5I", "5P", "5D"]


class LockMonitor:
    def __init__(self):
        self.last: dict[tuple, int] = {}

    def update(self, role: str, ep) -> set:
        out = set()
        for sat, obs in ep.sats.items():
            for o in obs:
                key = (role, sat, o.code)
                prev = self.last.get(key)
                if prev is not None and o.lock < prev:
                    out.add((sat, o.code))
                self.last[key] = o.lock
        return out


@dataclass
class DDSet:
    tow_ms: int
    sat: list = field(default_factory=list)
    ref: list = field(default_factory=list)
    sys: list = field(default_factory=list)
    freq: np.ndarray = field(default_factory=lambda: np.zeros(0))
    lam: np.ndarray = field(default_factory=lambda: np.zeros(0))
    u: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    phi: np.ndarray = field(default_factory=lambda: np.zeros(0))
    el: np.ndarray = field(default_factory=lambda: np.zeros(0))
    slip: np.ndarray = field(default_factory=lambda: np.zeros(0, bool))

    def __len__(self):
        return len(self.sat)

    def subset(self, idx) -> "DDSet":
        idx = list(idx)
        return DDSet(self.tow_ms, [self.sat[i] for i in idx], [self.ref[i] for i in idx],
                     [self.sys[i] for i in idx], self.freq[idx], self.lam[idx], self.u[idx],
                     self.phi[idx], self.el[idx], self.slip[idx])

    def rereference(self, sys: str, freq: float, new_ref: str) -> "DDSet":
        """Express the (sys, freq) group relative to new_ref (one of its row satellites)."""
        grp = [k for k in range(len(self)) if self.sys[k] == sys and self.freq[k] == freq]
        kn = next(k for k in grp if self.sat[k] == new_ref)
        old = self.ref[kn]
        out = replace(self, sat=list(self.sat), ref=list(self.ref), u=self.u.copy(),
                      phi=self.phi.copy(), slip=self.slip.copy(), el=self.el.copy())
        u_n, phi_n = self.u[kn].copy(), self.phi[kn]
        for k in grp:
            out.ref[k] = new_ref
            if k == kn:   # this row becomes (old_ref - new_ref); its el is left as is
                out.sat[k], out.u[k], out.phi[k] = old, -u_n, -phi_n
            else:
                out.u[k] = self.u[k] - u_n
                out.phi[k] = self.phi[k] - phi_n
        return out


def form_dd(base, rover, geom: dict, cfg, slipped=frozenset()) -> "DDSet":
    groups: dict[tuple, list] = {}
    for sat in sorted(set(base.sats) & set(rover.sats) & set(geom)):
        e, el = geom[sat]
        if el < cfg.elev_mask_deg:
            continue
        ob = {o.code: o for o in base.sats[sat]}
        orv = {o.code: o for o in rover.sats[sat]}
        chosen: dict[float, tuple] = {}
        for code in PREFER:
            a, b = ob.get(code), orv.get(code)
            if not a or not b or a.cp_cyc is None or b.cp_cyc is None or a.half or b.half:
                continue
            if min(a.cn0, b.cn0) < cfg.cn0_mask or a.freq_hz in chosen:
                continue
            chosen[a.freq_hz] = (code, b.cp_cyc - a.cp_cyc)
        for f, (code, sd) in chosen.items():
            groups.setdefault((sat[0], f), []).append((sat, code, sd, e, el))
    rows = []
    for (sysc, f), g in groups.items():
        if len(g) < 2:
            continue
        clean = [x for x in g if (x[0], x[1]) not in slipped] or g
        ref = max(clean, key=lambda x: x[4])
        for sat, code, sd, e, el in g:
            if sat == ref[0]:
                continue
            rows.append((sat, ref[0], sysc, f, C / f, -(e - ref[3]), sd - ref[2], el,
                         (sat, code) in slipped or (ref[0], ref[1]) in slipped))
    if not rows:
        return DDSet(base.tow_ms)
    cols = list(zip(*rows))
    return DDSet(base.tow_ms, list(cols[0]), list(cols[1]), list(cols[2]), np.array(cols[3]),
                 np.array(cols[4]), np.array(cols[5]), np.array(cols[6]), np.array(cols[7]),
                 np.array(cols[8], bool))
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_epochs.py -q -p no:asyncio`
Expected: 5 passed

- [ ] **Step 5: Commit**

```bash
git add tests/synth.py compass/epochs.py tests/test_epochs.py
git commit -m "compass: lock monitor, within-system double differences, re-referencing

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 7: Constrained least squares and validation

**Files:**
- Create: `compass/lsq.py`, `compass/validate.py`, `tests/test_lsq.py`

**Interfaces:**
- Produces:
  - `Fit(b: np.ndarray, cov: np.ndarray, res: np.ndarray, free_len: float)`. `res` holds the phase residuals in cycles. `free_len` is the length of the unconstrained solution, which is what the length check uses.
  - `solve_baseline(u, lam, y, L, sigma_phase, sigma_len, b0=None) -> Fit`, where `y = phi − N`.
  - `validate.check(fit, systems, cfg, min_dd) -> list[str]`, returning failure reasons from {"length", "tilt", "count", "residual", "systems"}.

- [ ] **Step 1: Write the failing tests**

`tests/test_lsq.py`:
```python
import numpy as np
import pytest

from compass.config import Config
from compass.lsq import solve_baseline
from compass.validate import check


def make(n=12, noise=0.0, seed=1, b=(0.5, -0.7, 0.2)):
    rng = np.random.default_rng(seed)
    b = np.asarray(b) * 0.893 / np.linalg.norm(b)
    u = rng.normal(size=(n, 3))
    lam = np.full(n, 0.19)
    y = u @ b / lam + rng.normal(0, noise, n)
    return u, lam, y, b


def test_exact_recovery_and_constraint():
    u, lam, y, b = make()
    fit = solve_baseline(u, lam, y, 0.893, 0.02, 0.01)
    assert fit.b == pytest.approx(b, abs=1e-6)
    assert fit.free_len == pytest.approx(0.893, abs=1e-6)
    assert np.abs(fit.res).max() < 1e-6
    assert fit.cov.shape == (3, 3)


def test_noisy_recovery_mm_level():
    u, lam, y, b = make(n=20, noise=0.02)
    fit = solve_baseline(u, lam, y, 0.893, 0.02, 0.01)
    assert np.linalg.norm(fit.b - b) < 0.005


def test_check_reasons():
    cfg = Config()
    u, lam, y, b = make()
    fit = solve_baseline(u, lam, y, 0.893, 0.02, 0.01)
    assert check(fit, ["G", "E"], cfg, 6) == []
    assert "systems" in check(fit, ["G"], cfg, 6)
    assert "count" in check(fit, ["G", "E"], cfg, 50)
    bad = solve_baseline(u, lam, y + 0.3 * np.sign(u[:, 0]), 0.893, 0.02, 0.01)
    assert set(check(bad, ["G", "E"], cfg, 6)) & {"residual", "length"}
    tilted = solve_baseline(*make(b=(0.1, 0.1, 1.0))[:3], 0.893, 0.02, 0.01)
    assert "tilt" in check(tilted, ["G", "E"], cfg, 6)
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_lsq.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.lsq'`

- [ ] **Step 3: Implement**

`compass/lsq.py`:
```python
"""Weighted least squares for the baseline with fixed integers and a length pseudo-observation."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Fit:
    b: np.ndarray
    cov: np.ndarray
    res: np.ndarray        # phase residuals, cycles
    free_len: float        # |b| of the unconstrained solution


def solve_baseline(u, lam, y, L, sigma_phase, sigma_len, b0=None, iters=8) -> Fit:
    A = np.asarray(u) / np.asarray(lam)[:, None]
    y = np.asarray(y, float)
    b_free = np.linalg.lstsq(A, y, rcond=None)[0]
    b = np.array(b0, float) if b0 is not None else b_free.copy()
    if not np.all(np.isfinite(b)) or np.linalg.norm(b) < 1e-6:
        b = np.array([0.0, L, 0.0])
    for _ in range(iters):
        nb = np.linalg.norm(b)
        H = np.vstack([A / sigma_phase, (b / nb)[None, :] / sigma_len])
        r = np.concatenate([(y - A @ b) / sigma_phase, [(L - nb) / sigma_len]])
        db = np.linalg.lstsq(H, r, rcond=None)[0]
        b = b + db
        if np.linalg.norm(db) < 1e-8:
            break
    nb = np.linalg.norm(b)
    H = np.vstack([A / sigma_phase, (b / nb)[None, :] / sigma_len])
    return Fit(b, np.linalg.inv(H.T @ H), y - A @ b, float(np.linalg.norm(b_free)))
```

`compass/validate.py`:
```python
"""Per-epoch acceptance checks shared by SEARCH and TRACK."""
import math

import numpy as np


def check(fit, systems, cfg, min_dd) -> list:
    out = []
    if abs(fit.free_len - cfg.baseline_m) > cfg.len_tol_m:
        out.append("length")
    b = fit.b
    if abs(math.degrees(math.atan2(b[2], math.hypot(b[0], b[1])))) > cfg.max_tilt_deg:
        out.append("tilt")
    if len(fit.res) < min_dd:
        out.append("count")
    elif math.sqrt(float(np.mean(fit.res ** 2))) > cfg.res_rms_max_cyc:
        out.append("residual")
    if len(set(systems)) < cfg.min_systems:
        out.append("systems")
    return out
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_lsq.py -q -p no:asyncio`
Expected: 3 passed

- [ ] **Step 5: Commit**

```bash
git add compass/lsq.py compass/validate.py tests/test_lsq.py
git commit -m "compass: length-constrained baseline least squares and validation checks

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 8: Sphere search (Li 2018)

**Files:**
- Create: `compass/search.py`, `tests/test_search.py`

**Interfaces:**
- Consumes: `DDSet`, `solve_baseline`, `Fit`, `check`, `geo.circ_spread`, `Config`.
- Produces:
  - `Grid(cfg)` with `.az`, `.tilt` (degree axes), `.shape` and `.B` (m, 3) candidate baselines of length L.
  - `surface(dd, grid) -> np.ndarray (m,)`: the mean squared fractional residual per candidate.
  - `minima(s2d) -> np.ndarray (k, 2)`: local-minimum grid indices, best first.
  - `SearchResult(accepted: bool, fit: Fit | None, N: np.ndarray | None, ratio: float, n_dd: int, systems: list[str], reasons: list[str])`.
  - `search(stack: list[tuple[DDSet, np.ndarray]], cfg, grid) -> SearchResult`, where `stack` holds (dd, surface(dd)) and the last entry is the current epoch.

- [ ] **Step 1: Write the failing tests**

`tests/test_search.py`:
```python
import numpy as np

import synth
from compass import geo
from compass.config import Config
from compass.epochs import form_dd
from compass.search import Grid, minima, search, surface

CFG = Config()
GRID = Grid(CFG)


def b_of(az, tilt, L=0.893):
    return L * synth.unit(az, tilt)


def run(az, tilt, noise=0.0, seed=0, n=6, epochs=1):
    sk = synth.sky(n, seed)
    st = []
    for k in range(epochs):
        b, r, g = synth.epochs(b_of(az, tilt), sk, 1000 * (k + 1), noise, seed + k)
        dd = form_dd(b, r, g, CFG)
        st.append((dd, surface(dd, GRID)))
    return search(st, CFG, GRID), st[-1][0]


def test_grid_bounds():
    assert GRID.B.shape == (len(GRID.az) * len(GRID.tilt), 3)
    assert np.allclose(np.linalg.norm(GRID.B, axis=1), 0.893)
    assert GRID.tilt.min() == -45 and GRID.tilt.max() == 45


def test_minima_finds_wrapped_azimuth_minimum():
    s = np.ones(GRID.shape)
    s[0, 5] = 0.1          # azimuth 0 deg: neighbours wrap to 357.5 deg
    s[40, 10] = 0.5
    m = minima(s)
    assert tuple(m[0]) == (0, 5) and tuple(m[1]) == (40, 10)


def test_recovers_heading_noiseless_and_noisy():
    for az, tilt in [(352.7, -6.0), (180.0, 0.0), (91.3, 20.0)]:
        for noise in (0.0, 0.03):
            res, dd = run(az, tilt, noise)
            assert res.accepted, (az, tilt, noise, res.reasons)
            b_true = b_of(az, tilt)
            assert np.array_equal(res.N, np.round(dd.phi - dd.u @ b_true / dd.lam))  # exact integers
            tol = 0.5 if noise == 0 else 1.5      # DD noise 0.06 cycles -> heading sigma ~0.33 deg
            assert geo.angdiff(geo.azimuth_deg(res.fit.b), az) < tol
            assert abs(geo.tilt_deg(res.fit.b) - tilt) < 2 * tol


def test_rejects_too_few_rows():
    sk = {k: v for k, v in synth.sky(6).items() if k[0] == "G"}
    sk = dict(list(sk.items())[:3])
    b, r, g = synth.epochs(b_of(10, 0), sk, 1000)
    dd = form_dd(b, r, g, CFG)
    res = search([(dd, surface(dd, GRID))], CFG, GRID)
    assert not res.accepted and "count" in res.reasons


def test_rejects_heavy_noise():
    res, _ = run(30.0, 0.0, noise=0.25)
    assert not res.accepted


def test_stacking_same_heading_accepted():
    res, _ = run(200.0, 5.0, noise=0.02, epochs=5)
    assert res.accepted and geo.angdiff(geo.azimuth_deg(res.fit.b), 200.0) < 0.5


def test_stack_spread_rule_falls_back_to_last_epoch():
    sk = synth.sky(6, 0)
    st = []
    for k, az in enumerate([10.0, 120.0, 250.0]):
        b, r, g = synth.epochs(b_of(az, 0.0), sk, 1000 * (k + 1), 0.0, k)
        dd = form_dd(b, r, g, CFG)
        st.append((dd, surface(dd, GRID)))
    res, single = search(st, CFG, GRID), search(st[-1:], CFG, GRID)
    assert res.ratio == single.ratio
    assert geo.angdiff(geo.azimuth_deg(res.fit.b), 250.0) < 0.5
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_search.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.search'`

- [ ] **Step 3: Implement `compass/search.py`**

```python
"""Code-free sphere search (Li, Cui, Zhao, Lu 2018, Sensors 18:2114).

Li's weight |e_j - e_i| cancels against the 1/|e_j - e_i| in the distance to the circle
plane, so the score is the plain fractional residual in cycles.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from compass import geo
from compass.lsq import Fit, solve_baseline
from compass.validate import check


class Grid:
    def __init__(self, cfg):
        self.az = np.arange(0.0, 360.0, cfg.grid_step_deg)
        self.tilt = np.arange(-cfg.max_tilt_deg, cfg.max_tilt_deg + 1e-9, cfg.grid_step_deg)
        A, T = np.meshgrid(np.radians(self.az), np.radians(self.tilt), indexing="ij")
        self.shape = A.shape
        self.B = cfg.baseline_m * np.stack(
            [np.cos(T) * np.sin(A), np.cos(T) * np.cos(A), np.sin(T)], -1).reshape(-1, 3)


def surface(dd, grid) -> np.ndarray:
    if len(dd) == 0:
        return np.zeros(len(grid.B))
    x = dd.phi[None, :] - grid.B @ (dd.u / dd.lam[:, None]).T
    rem = x - np.round(x)
    return np.mean(rem ** 2, axis=1)


def minima(s2d) -> np.ndarray:
    pad = np.pad(s2d, ((0, 0), (1, 1)), constant_values=np.inf)
    n_t = s2d.shape[1]
    is_min = np.ones(s2d.shape, bool)
    for da in (-1, 0, 1):
        for dt in (-1, 0, 1):
            if da == 0 and dt == 0:
                continue
            nb = np.roll(pad, da, axis=0)[:, 1 + dt:1 + dt + n_t]
            is_min &= s2d <= nb
    idx = np.argwhere(is_min)
    return idx[np.argsort(s2d[is_min], kind="stable")]


@dataclass
class SearchResult:
    accepted: bool
    fit: Fit | None = None
    N: np.ndarray | None = None
    ratio: float = 0.0
    n_dd: int = 0
    systems: list = field(default_factory=list)
    reasons: list = field(default_factory=list)


def _angle(a, b):
    c = float(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def search(stack, cfg, grid) -> SearchResult:
    dd = stack[-1][0]
    systems = sorted(set(dd.sys))
    if len(dd) < cfg.min_dd:
        return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["count"])
    surfs = [s for _, s in stack]
    if len(surfs) > 1:
        bests = [grid.az[np.unravel_index(int(np.argmin(s)), grid.shape)[0]] for s in surfs]
        if geo.circ_spread(bests) > cfg.stack_spread_deg:
            surfs = surfs[-1:]
    s = np.sqrt(np.mean(surfs, axis=0)).reshape(grid.shape)
    mins = minima(s)
    i1 = tuple(mins[0])
    b1 = grid.B[np.ravel_multi_index(i1, grid.shape)]
    s1, s2 = float(s[i1]), None
    for m in mins[1:]:
        bm = grid.B[np.ravel_multi_index(tuple(m), grid.shape)]
        if _angle(b1, bm) > 2 * cfg.grid_step_deg:
            s2 = float(s[tuple(m)])
            break
    ratio = float("inf") if s2 is None else s2 / max(s1, 1e-9)
    b, fit, N = b1, None, None
    for _ in range(2):
        N = np.round(dd.phi - dd.u @ b / dd.lam)
        fit = solve_baseline(dd.u, dd.lam, dd.phi - N, cfg.baseline_m, cfg.sigma_phase_cyc,
                             cfg.sigma_len_m, b0=b)
        b = fit.b
    reasons = check(fit, systems, cfg, cfg.min_dd)
    if ratio < cfg.ratio_min:
        reasons.append("ratio")
    return SearchResult(not reasons, fit, N.astype(int), ratio, len(dd), systems, reasons)
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_search.py -q -p no:asyncio`
Expected: 7 passed. If `test_recovers_heading_noiseless_and_noisy` fails, check the sign of `u` in `form_dd` against the Global Constraints first; the synthetic generator uses the same convention.

- [ ] **Step 5: Commit**

```bash
git add compass/search.py tests/test_search.py
git commit -m "compass: sphere search with separate-minima ratio test and stacking

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 9: Fixed-integer tracker with slip repair

**Files:**
- Create: `compass/track.py`, `tests/test_track.py`

**Interfaces:**
- Consumes: `DDSet` (with `rereference`), `solve_baseline`, `Fit`, `check`, `Config`.
- Produces:
  - `TrackResult(ok: bool, fit: Fit | None, n_used: int, systems: list[str], slipped: list[str], refixed: list[str], reason: str)`. `reason` is `"few"` when fewer than `cfg.hold_min_sats` rows are usable; otherwise it is a comma-joined list of `check` failures, or `""`.
  - `Tracker(cfg)` with `.reset()`, `.init(dd, N)` and `.step(dd) -> TrackResult`.
  - Integers are stored as `M[((sys, freq), sat)]`; the DD integer of row k is `M[sat] − M[ref]`.

- [ ] **Step 1: Write the failing tests**

`tests/test_track.py`:
```python
import numpy as np

import synth
from compass import geo
from compass.config import Config
from compass.epochs import LockMonitor, form_dd
from compass.track import Tracker

CFG = Config()


def b_at(k):
    # athwartships rod rolling +-20 deg with a 6 s period: the up component swings ~0.3 m
    roll = 20 * np.sin(2 * np.pi * k / 6)
    return 0.893 * synth.unit(270.0, roll)


def start(sk):
    b, r, g = synth.epochs(b_at(0), sk, 0)
    dd = form_dd(b, r, g, CFG)
    N = np.round(dd.phi - dd.u @ b_at(0) / dd.lam).astype(int)
    t = Tracker(CFG)
    t.init(dd, N)
    return t


def test_tracks_rolling_baseline():
    sk = synth.sky(seed=3)
    t = start(sk)
    M0 = dict(t.M)
    for k in range(1, 30):
        b, r, g = synth.epochs(b_at(k), sk, 1000 * k, noise_cyc=0.02, seed=k)
        res = t.step(form_dd(b, r, g, CFG))
        assert res.ok, (k, res.reason)
        d = res.fit.b - b_at(k)
        # noise 0.02 cycle/obs: sigma ~3 mm horizontal, ~8 mm vertical for this sky
        assert np.hypot(d[0], d[1]) < 0.015 and abs(d[2]) < 0.035, (k, d)
    assert t.M == M0          # integers never changed


def test_flagged_slip_is_refixed():
    sk = synth.sky(seed=3)
    t, locks = start(sk), LockMonitor()
    victim = sorted(s for s in sk if s[0] == "E")[2]
    for k in range(1, 6):
        slip = {(victim, "1C"): 7} if k >= 3 else None
        lock = 10
        b, r, g = synth.epochs(b_at(k), sk, 1000 * k, 0.01, k, extra_cycles=slip, lock=lock)
        if k == 3:
            for o in r.sats[victim]:
                o.lock = 1            # receiver reports loss of lock
        sl = locks.update("base", b) | locks.update("rover", r)
        res = t.step(form_dd(b, r, g, CFG, sl))
        assert res.ok, (k, res.reason)
        assert np.linalg.norm(res.fit.b - b_at(k)) < 0.01
        if k == 3:
            assert victim in res.slipped and victim in res.refixed


def test_unflagged_slip_caught_by_residual():
    sk = synth.sky(seed=4)
    t = start(sk)
    victim = sorted(s for s in sk if s[0] == "G")[1]
    b, r, g = synth.epochs(b_at(1), sk, 1000, 0.01, 1, extra_cycles={(victim, "5Q"): 3})
    res = t.step(form_dd(b, r, g, CFG))
    assert res.ok
    assert victim in res.slipped
    assert geo.angdiff(geo.azimuth_deg(res.fit.b), geo.azimuth_deg(b_at(1))) < 0.5


def test_few_satellites_reports_few():
    sk = synth.sky(seed=5)
    t = start(sk)
    small = dict(list(((s, v) for s, v in sk.items() if s[0] == "G"))[:3])
    b, r, g = synth.epochs(b_at(1), small, 1000)
    res = t.step(form_dd(b, r, g, CFG))
    assert not res.ok and res.reason == "few"


def test_reference_change_handled():
    sk = synth.sky(seed=6)
    t = start(sk)
    gps = sorted((s for s in sk if s[0] == "G"), key=lambda s: -sk[s][1])
    sk2 = dict(sk)
    del sk2[gps[0]]                       # the GPS reference sets; a new reference is chosen
    b, r, g = synth.epochs(b_at(1), sk2, 1000)
    res = t.step(form_dd(b, r, g, CFG))
    assert res.ok, res.reason
    assert np.linalg.norm(res.fit.b - b_at(1)) < 0.005
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_track.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.track'`

- [ ] **Step 3: Implement `compass/track.py`**

```python
"""TRACK mode: per-epoch fixed-integer baseline, slip detection and repair by rounding."""
from dataclasses import dataclass, field

import numpy as np

from compass.lsq import Fit, solve_baseline
from compass.rtcm import L5_HZ
from compass.validate import check


@dataclass
class TrackResult:
    ok: bool
    fit: Fit | None = None
    n_used: int = 0
    systems: list = field(default_factory=list)
    slipped: list = field(default_factory=list)
    refixed: list = field(default_factory=list)
    reason: str = ""


class Tracker:
    def __init__(self, cfg):
        self.cfg = cfg
        self.M: dict[tuple, int] = {}
        self.gf: dict[tuple, float] = {}
        self.b = None

    def reset(self):
        self.M.clear()
        self.gf.clear()
        self.b = None

    def init(self, dd, N):
        self.reset()
        for k in range(len(dd)):
            g = (dd.sys[k], float(dd.freq[k]))
            self.M[(g, dd.ref[k])] = 0
            self.M[(g, dd.sat[k])] = int(N[k])

    # -- helpers ---------------------------------------------------------
    def _g(self, dd, k):
        return (dd.sys[k], float(dd.freq[k]))

    def _known(self, dd, k):
        g = self._g(dd, k)
        return (g, dd.sat[k]) in self.M and (g, dd.ref[k]) in self.M

    def _N(self, dd, k):
        g = self._g(dd, k)
        return self.M[(g, dd.sat[k])] - self.M[(g, dd.ref[k])]

    def _drop(self, dd, k, slipped):
        if self.M.pop((self._g(dd, k), dd.sat[k]), None) is not None:
            slipped.append(dd.sat[k])

    def _gf_check(self, dd, slipped):
        new = {}
        for k in range(len(dd)):
            if dd.freq[k] == L5_HZ:
                continue
            for j in range(len(dd)):
                if (dd.freq[j] == L5_HZ and dd.sys[j] == dd.sys[k] and dd.sat[j] == dd.sat[k]
                        and dd.ref[j] == dd.ref[k]):
                    key = (dd.sys[k], dd.sat[k], dd.ref[k])
                    gf = dd.lam[k] * dd.phi[k] - dd.lam[j] * dd.phi[j]
                    prev = self.gf.get(key)
                    if prev is not None and abs(gf - prev) > self.cfg.gf_jump_m:
                        self._drop(dd, k, slipped)
                        self._drop(dd, j, slipped)
                    new[key] = gf
        self.gf = new

    def _rebase(self, dd):
        for g in sorted({self._g(dd, k) for k in range(len(dd))}):
            rows = [k for k in range(len(dd)) if self._g(dd, k) == g]
            if (g, dd.ref[rows[0]]) in self.M:
                continue
            cand = [k for k in rows if (g, dd.sat[k]) in self.M]
            if cand:
                best = max(cand, key=lambda k: dd.el[k])
                dd = dd.rereference(g[0], dd.freq[best], dd.sat[best])
        return dd

    def _solve(self, dd, rows):
        N = np.array([self._N(dd, k) for k in rows])
        c = self.cfg
        return solve_baseline(dd.u[rows], dd.lam[rows], dd.phi[rows] - N, c.baseline_m,
                              c.sigma_phase_cyc, c.sigma_len_m, b0=self.b)

    # -- main --------------------------------------------------------------
    def step(self, dd) -> TrackResult:
        c = self.cfg
        slipped: list = []
        for k in np.nonzero(dd.slip)[0]:
            self._drop(dd, int(k), slipped)
        self._gf_check(dd, slipped)
        dd = self._rebase(dd)
        rows = [k for k in range(len(dd)) if self._known(dd, k)]
        fit = None
        while len(rows) >= c.hold_min_sats:
            fit = self._solve(dd, rows)
            w = int(np.argmax(np.abs(fit.res)))
            if abs(fit.res[w]) <= c.res_slip_cyc:
                break
            self._drop(dd, rows.pop(w), slipped)
            fit = None
        if fit is None:
            return TrackResult(False, n_used=len(rows), slipped=slipped, reason="few")
        refixed = []
        for k in range(len(dd)):
            g = self._g(dd, k)
            if k in rows or (g, dd.ref[k]) not in self.M:
                continue
            x = dd.phi[k] - dd.u[k] @ fit.b / dd.lam[k]
            nk = round(x)
            if abs(x - nk) <= c.refix_res_max_cyc:
                self.M[(g, dd.sat[k])] = self.M[(g, dd.ref[k])] + int(nk)
                rows.append(k)
                refixed.append(dd.sat[k])
        if refixed:
            fit = self._solve(dd, rows)
        self.b = fit.b
        systems = sorted({dd.sys[k] for k in rows})
        fails = check(fit, systems, c, c.hold_min_sats)
        return TrackResult(not fails, fit, len(rows), systems, slipped, refixed, ",".join(fails))
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_track.py -q -p no:asyncio`
Expected: 5 passed

- [ ] **Step 5: Commit**

```bash
git add compass/track.py tests/test_track.py
git commit -m "compass: fixed-integer tracker with per-satellite slip detection and repair

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 10: Solver state machine and Solution output

**Files:**
- Create: `compass/solver.py`, `tests/test_solver.py`

**Interfaces:**
- Consumes: everything above.
- Produces:
  - `Solution` (dataclass) with fields:
    - `tow_ms: int`, `state: str`
    - `heading_deg`, `roll_deg`, `sigma_heading_deg`, `sigma_roll_deg`: `float | None`
    - `baseline_enu: list | None`, `length_err_m: float | None`
    - `n_dd: int`, `systems: list`, `ratio: float | None`, `flags: list`
    - `.as_dict()`
  - `heading_roll(b, cfg) -> (heading_deg, roll_deg)`.
  - `Solver(cfg=Config(), store=None)` with `.step(base, rover, geom=None) -> Solution`. With `geom=None`, geometry is computed from `store` and the latest NMEA position.

- [ ] **Step 1: Write the failing tests**

`tests/test_solver.py`:
```python
import numpy as np
import pytest

import synth
from compass import geo
from compass.config import Config
from compass.solver import Solver, heading_roll


def test_heading_roll_conventions():
    b = 0.893 * synth.unit(100.0, -10.0)          # rover lower, azimuth 100
    assert heading_roll(b, Config()) == pytest.approx((100.0, -10.0))
    h, r = heading_roll(b, Config(rover_side="starboard", heading_offset_deg=1.0))
    assert h == pytest.approx(9.0) and r == pytest.approx(10.0)   # starboard down = +roll
    h, r = heading_roll(b, Config(rover_side="port"))
    assert h == pytest.approx(190.0) and r == pytest.approx(-10.0)


def test_search_then_track_static():
    sk = synth.sky(seed=7)
    b_true = 0.893 * synth.unit(352.7, -6.0)
    s = Solver(Config())
    states = []
    for k in range(12):
        b, r, g = synth.epochs(b_true, sk, 1000 * (k + 1), noise_cyc=0.02, seed=k)
        sol = s.step(b, r, geom=g)
        states.append(sol.state)
        if sol.heading_deg is not None:
            assert geo.angdiff(sol.heading_deg, 352.7) < 0.5
            assert sol.sigma_heading_deg is not None and sol.sigma_heading_deg < 1.0
    assert states[:2] == ["SEARCH", "SEARCH"]
    assert states[2] == "TRACK" and all(x == "TRACK" for x in states[2:])


def test_hold_then_timeout_to_search():
    sk = synth.sky(seed=8)
    few = dict(list(((k, v) for k, v in sk.items() if k[0] == "G"))[:3])
    b_true = 0.893 * synth.unit(45.0, 0.0)
    s = Solver(Config(hold_timeout_s=3))
    for k in range(4):
        s.step(*synth.epochs(b_true, sk, 1000 * (k + 1), 0.01, k)[:2],
               geom=synth.epochs(b_true, sk, 0)[2])
    assert s.state == "TRACK"
    out = []
    for k in range(4, 10):
        b, r, g = synth.epochs(b_true, few, 1000 * (k + 1))
        out.append(s.step(b, r, geom=g).state)
    assert out[0] == "HOLD" and out[-1] == "SEARCH"


def test_no_position_no_output():
    b, r, g = synth.epochs([0, 0.893, 0], synth.sky(), 1000)
    b.pos_llh = r.pos_llh = None
    sol = Solver(Config()).step(b, r)
    assert sol.heading_deg is None and "no-position" in sol.flags
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_solver.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'compass.solver'`

- [ ] **Step 3: Implement `compass/solver.py`**

```python
"""SEARCH / TRACK / HOLD state machine producing Solution records."""
import math
from collections import deque
from dataclasses import asdict, dataclass, field

import numpy as np

from compass import geo
from compass.config import Config
from compass.epochs import LockMonitor, form_dd
from compass.orbits import EphStore, geometry
from compass.rtcm import WEEK_MS
from compass.search import Grid, search, surface
from compass.track import Tracker


@dataclass
class Solution:
    tow_ms: int
    state: str
    heading_deg: float | None = None
    roll_deg: float | None = None
    sigma_heading_deg: float | None = None
    sigma_roll_deg: float | None = None
    baseline_enu: list | None = None
    length_err_m: float | None = None
    n_dd: int = 0
    systems: list = field(default_factory=list)
    ratio: float | None = None
    flags: list = field(default_factory=list)

    def as_dict(self):
        return asdict(self)


def heading_roll(b, cfg) -> tuple:
    a, t = geo.azimuth_deg(b), geo.tilt_deg(b)
    if cfg.rover_side is None:
        return a, t
    if cfg.rover_side == "starboard":
        return (a - 90.0 - cfg.heading_offset_deg) % 360.0, -t
    return (a + 90.0 - cfg.heading_offset_deg) % 360.0, t


def _sigmas(b, cov):
    E, N, U = b
    H2 = E * E + N * N
    H = math.sqrt(H2)
    ja = np.array([N, -E, 0.0]) / H2
    jt = np.array([-E * U, -N * U, H2]) / (H * (H2 + U * U))
    return (math.degrees(math.sqrt(max(ja @ cov @ ja, 0.0))),
            math.degrees(math.sqrt(max(jt @ cov @ jt, 0.0))))


class Solver:
    def __init__(self, cfg: Config = Config(), store: EphStore | None = None):
        self.cfg = cfg
        self.store = store if store is not None else EphStore()
        self.grid = Grid(cfg)
        self.locks = LockMonitor()
        self.tracker = Tracker(cfg)
        self.llh = None
        self._to_search()

    def _to_search(self):
        self.state = "SEARCH"
        self.tracker.reset()
        self.stack = deque(maxlen=self.cfg.stack_k)
        self.agree: list = []
        self.fail = 0
        self.hold_since = None
        self.n_track = 0

    def _out(self, t, state, fit, n_dd, systems, ratio=None, flags=()):
        h, r = heading_roll(fit.b, self.cfg)
        sh, sr = _sigmas(fit.b, fit.cov)
        return Solution(t, state, h, r, sh, sr, [float(x) for x in fit.b],
                        float(fit.free_len - self.cfg.baseline_m), n_dd, list(systems), ratio, list(flags))

    def step(self, base, rover, geom=None) -> Solution:
        t = base.tow_ms
        slipped = self.locks.update("base", base) | self.locks.update("rover", rover)
        if geom is None:
            self.llh = base.pos_llh or rover.pos_llh or self.llh
            if self.llh is None:
                return Solution(t, self.state, flags=["no-position"])
            geom = geometry(self.store, set(base.sats) & set(rover.sats), t, self.llh)
        dd = form_dd(base, rover, geom, self.cfg, slipped)
        if self.state in ("TRACK", "HOLD"):
            return self._track(dd, t)
        return self._search(dd, t)

    def _search(self, dd, t):
        c = self.cfg
        if len(dd) == 0:
            self.agree.clear()
            return Solution(t, "SEARCH", flags=["no-dd"])
        self.stack.append((dd, surface(dd, self.grid)))
        sr = search(list(self.stack), c, self.grid)
        if not sr.accepted:
            self.agree.clear()
            return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems,
                            ratio=sr.ratio, flags=list(sr.reasons))
        self.agree = (self.agree + [geo.azimuth_deg(sr.fit.b)])[-c.agree_n:]
        if len(self.agree) == c.agree_n and geo.circ_spread(self.agree) <= c.agree_deg:
            self.tracker.init(dd, sr.N)
            self.tracker.b = sr.fit.b
            self.state, self.n_track = "TRACK", 0
            return self._out(t, "TRACK", sr.fit, sr.n_dd, sr.systems, sr.ratio, ["fixed"])
        return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems, ratio=sr.ratio,
                        flags=["agreeing"])

    def _track(self, dd, t):
        c = self.cfg
        tr = self.tracker.step(dd)
        if tr.ok:
            self.state, self.fail, self.hold_since = "TRACK", 0, None
            self.n_track += 1
            if self.n_track % c.xcheck_every == 0:
                sr = search([(dd, surface(dd, self.grid))], c, self.grid)
                if (sr.accepted and sr.ratio >= c.xcheck_ratio and
                        geo.angdiff(geo.azimuth_deg(sr.fit.b), geo.azimuth_deg(tr.fit.b)) > c.xcheck_deg):
                    self._to_search()
                    return Solution(t, "SEARCH", flags=["xcheck-disagree"])
            flags = (["refixed:" + ",".join(tr.refixed)] if tr.refixed else []) + \
                    (["slipped:" + ",".join(tr.slipped)] if tr.slipped else [])
            return self._out(t, "TRACK", tr.fit, tr.n_used, tr.systems, flags=flags)
        if tr.reason == "few":
            self.state = "HOLD"
            if self.hold_since is None:
                self.hold_since = t
            if (t - self.hold_since) % WEEK_MS > c.hold_timeout_s * 1000:
                self._to_search()
                return Solution(t, "SEARCH", flags=["hold-timeout"])
            return Solution(t, "HOLD", n_dd=tr.n_used, flags=["few"])
        self.fail += 1
        if self.fail >= 2:
            self._to_search()
            return Solution(t, "SEARCH", flags=["track-failed", tr.reason])
        return Solution(t, "TRACK", n_dd=tr.n_used, flags=["invalid", tr.reason])
```

- [ ] **Step 4: Run the tests and see them pass**

Run: `python3 -m pytest tests/test_solver.py -q -p no:asyncio`
Expected: 4 passed

- [ ] **Step 5: Commit**

```bash
git add compass/solver.py tests/test_solver.py
git commit -m "compass: SEARCH/TRACK/HOLD solver and Solution output

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 11: `tools/solve.py` and dataset acceptance tests

**Files:**
- Create: `tools/solve.py`, `tests/test_solver_datasets.py`
- Modify: `README.md` (Common commands: add `solve.py`)

**Interfaces:**
- Consumes: `io.replay`, `io.live`, `Solver`, `Config`, `EphStore`.
- Produces:
  - `solve.run_dataset(path, cfg) -> list[Solution]` and `solve.summarise(sols, meta) -> dict`.
  - The summary dict has these keys:
    - `epochs`, `states` (dict of counts), `availability` (fraction with heading)
    - `heading_median`, `heading_spread_p95`
    - `false_fixes` (count of headings outside the truth tolerance; with no truth, any heading counts)
  - CLI:
    - `tools/solve.py DATASET [--set key=value ...] [--out FILE]`
    - `tools/solve.py --base URL --rover URL [--set ...] [--eph-cache build/eph.json]`

- [ ] **Step 1: Write the failing dataset tests**

`tests/test_solver_datasets.py`:
```python
"""Acceptance tests from the design spec, on every dataset in data/."""
import json, pathlib, time

import pytest

import solve
from compass import geo
from compass.config import Config

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data"
DATASETS = sorted(p.parent for p in DATA.rglob("meta.json") if (p.parent / "rover.rtcm3").exists())
OUT12 = DATA / "outdoor/2026-12-09_static-north_12min"


def utc_sod(tow_ms):
    return (tow_ms // 1000 - 18) % 86400


@pytest.mark.parametrize("ds", DATASETS, ids=lambda p: p.name)
def test_no_false_fixes(ds):
    meta = json.loads((ds / "meta.json").read_text())
    sols = solve.run_dataset(ds, Config())
    s = solve.summarise(sols, meta)
    assert s["false_fixes"] == 0, s


def test_outdoor_good_segment_tracks_near_reference():
    sols = solve.run_dataset(OUT12, Config())
    lo, hi = 17 * 3600 + 15 * 60 + 52, 17 * 3600 + 20 * 60 + 59
    seg = [x for x in sols if lo <= utc_sod(x.tow_ms) <= hi]
    hd = [x.heading_deg for x in seg if x.heading_deg is not None]
    assert any(x.state == "TRACK" for x in seg)
    assert hd and geo.angdiff(geo.circ_median(hd), 352.7) < 3.0


def test_replay_speed():
    ds = DATA / "indoor-hard/2026-12-10_big-window_56min"
    t0 = time.perf_counter()
    solve.run_dataset(ds, Config())
    assert time.perf_counter() - t0 < 60
```

- [ ] **Step 2: Run and see them fail**

Run: `python3 -m pytest tests/test_solver_datasets.py -q -p no:asyncio`
Expected: FAIL with `ModuleNotFoundError: No module named 'solve'`

- [ ] **Step 3: Implement `tools/solve.py`**

```python
#!/usr/bin/env python3
"""Run the heading solver on a dataset (replay) or on live receiver streams.

Usage:
  solve.py DATASET [--set key=value ...] [--out FILE]
  solve.py --base tcp://host:2101 --rover tcp://host:2102 [--set ...] [--eph-cache build/eph.json]
  (serial:///dev/ttyACM2 also works as a URL; MSM output is enabled on connect)
Dataset replay writes JSONL to build/solve/<dataset>.jsonl and prints a summary. With no mount
configured (rover_side), heading = baseline azimuth base -> rover, the dataset convention.
"""
import argparse, dataclasses, json, pathlib, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from compass import geo, io  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.solver import Solver  # noqa: E402


def make_config(sets) -> Config:
    kw = {}
    types = {f.name: f.type for f in dataclasses.fields(Config)}
    for s in sets or []:
        k, v = s.split("=", 1)
        if k not in types:
            raise SystemExit(f"unknown config key {k!r}")
        t = types[k]
        kw[k] = None if v == "None" else int(v) if t is int else float(v) if t is float else v
    return Config(**kw)


def run_dataset(path, cfg: Config) -> list:
    store = EphStore()
    pairs = io.replay(path, store)
    s = Solver(cfg, store)
    return [s.step(b, r) for b, r in pairs]


def summarise(sols, meta) -> dict:
    truth = (meta or {}).get("truth", {}) or {}
    hd = [x.heading_deg for x in sols if x.heading_deg is not None]
    states: dict = {}
    for x in sols:
        states[x.state] = states.get(x.state, 0) + 1
    if truth.get("heading_deg") is None:
        false = len(hd)
    else:
        tol = truth.get("heading_tol_deg", 10)
        false = sum(geo.angdiff(h, truth["heading_deg"]) > tol for h in hd)
    med = geo.circ_median(hd) if hd else None
    spread = None
    if hd:
        d = sorted(geo.angdiff(h, med) for h in hd)
        spread = d[int(0.95 * (len(d) - 1))]
    return {"epochs": len(sols), "states": states, "availability": len(hd) / max(len(sols), 1),
            "heading_median": med, "heading_spread_p95": spread, "false_fixes": false}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", nargs="?")
    ap.add_argument("--base")
    ap.add_argument("--rover")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--out")
    ap.add_argument("--eph-cache", default=str(ROOT / "build/eph.json"))
    a = ap.parse_args()
    cfg = make_config(a.set)
    if a.dataset:
        ds = pathlib.Path(a.dataset).resolve()
        meta = json.loads((ds / "meta.json").read_text()) if (ds / "meta.json").exists() else {}
        sols = run_dataset(ds, cfg)
        out = pathlib.Path(a.out) if a.out else ROOT / "build/solve" / f"{ds.name}.jsonl"
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w") as f:
            for x in sols:
                f.write(json.dumps(x.as_dict()) + "\n")
        print(json.dumps(summarise(sols, meta), indent=2))
        print(f"wrote {out}")
        return
    if not (a.base and a.rover):
        ap.error("give DATASET or both --base and --rover")
    store = EphStore.load(a.eph_cache)
    s = Solver(cfg, store)
    n = 0
    for b, r in io.live(a.base, a.rover, store):
        x = s.step(b, r)
        print(json.dumps(x.as_dict()), flush=True)
        n += 1
        if n % 60 == 0:
            pathlib.Path(a.eph_cache).parent.mkdir(parents=True, exist_ok=True)
            store.save(a.eph_cache)


if __name__ == "__main__":
    main()
```

Add to `README.md` under "Common commands":
```markdown
- `python3 tools/solve.py data/outdoor/2026-12-09_static-north_12min`: replay a dataset through the heading solver (`compass/`); prints a summary and writes per-epoch JSONL to `build/solve/`.
- `python3 tools/solve.py --base serial:///dev/ttyACM2 --rover serial:///dev/ttyACM3`: run the solver live (also `tcp://host:port`).
```

- [ ] **Step 4: Run the tests**

Run: `python3 -m pytest tests/test_solver_datasets.py -q -p no:asyncio`
Expected: all `test_no_false_fixes` cases, `test_outdoor_good_segment_tracks_near_reference` and `test_replay_speed` pass.

If any fail **with the default `Config`**, do NOT change test thresholds. Leave the failures and record them; Task 12 tunes `Config` on evidence. Commit the tool and tests either way. If `test_replay_speed` fails, profile with `python3 -m cProfile -s cumtime tools/solve.py <56min dataset> | head -30` and fix the hot spot. Usual suspects: `decode_msm7` big-int shifts (switch `Bits` to slicing a precomputed bit string), or `geometry` per epoch.

- [ ] **Step 5: Commit**

```bash
git add tools/solve.py tests/test_solver_datasets.py README.md
git commit -m "tools/solve.py and dataset acceptance tests for the heading solver

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 12: Tune Config on the datasets

**Files:**
- Modify: `compass/config.py` (defaults only), `docs/findings.md` (append a section)

**Interfaces:**
- Consumes: `tools/solve.py` with `--set` overrides.
- Produces: `Config` defaults under which `tests/test_solver_datasets.py` passes in full.

- [ ] **Step 1: Baseline table**

Run this for every dataset (folders listed in `data/README.md`):
```bash
for d in data/outdoor/* data/indoor-hard/*; do echo "== $d"; python3 tools/solve.py "$d" | head -12; done
```
Record the epochs, states, availability, heading_median and false_fixes per dataset in a table.

- [ ] **Step 2: Eliminate false fixes first**

If any dataset has `false_fixes > 0`, inspect its JSONL (`build/solve/<name>.jsonl`) around the first false fix: state, flags, ratio, n_dd and length_err_m. Then try **one change at a time**, re-running all datasets after each:
1. `--set ratio_min=1.5`, then `1.8`
2. `--set agree_n=4`, then `5`
3. `--set cn0_mask=35`
4. `--set res_rms_max_cyc=0.07`
5. `--set len_tol_m=0.02`

Keep the first change (or smallest combination) that gives `false_fixes == 0` on **all** datasets.

- [ ] **Step 3: Then availability on the outdoor reference**

With zero false fixes held, if the outdoor 12-min good segment never reaches TRACK, or its median is more than 3° from 352.7°, try one change at a time:
1. `--set grid_step_deg=1.5` (the true point may sit between 2.5° grid points and score poorly)
2. `--set stack_k=10`
3. `--set cn0_mask=30`
4. `--set elev_mask_deg=10`
5. `--set hold_min_sats=4`

Reject any change that brings back a false fix.

- [ ] **Step 4: Apply and record**

Set the chosen values as the defaults in `compass/config.py`. Append to `docs/findings.md`:
```markdown
## Heading solver tuning (YYYY-MM-DD)

| Dataset | Epochs | TRACK | Availability | Median heading | False fixes |
|---|---|---|---|---|---|
| ... one row per dataset, final defaults ... |

Changed from the spec's starting values: <key: old -> new, with the dataset evidence for each>.
```

Run: `python3 -m pytest -q -p no:asyncio`
Expected: everything passes, including the old `tests/test_datasets.py`.

If no setting reaches zero false fixes together with outdoor tracking, **stop and report** the table and what was tried instead of weakening the tests.

- [ ] **Step 5: Commit**

```bash
git add compass/config.py docs/findings.md
git commit -m "Tune heading solver defaults on recorded datasets

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 13: Rewire the live view onto the solver

**Files:**
- Modify: `tools/compass_view.py` (replace its contents)
- Modify: `README.md` (update the compass_view line)

**Interfaces:**
- Consumes: `io.live`, `io.replay`, `Solver`, `Solution`, `EphStore`, `solve.make_config`.
- Produces:
  - `tools/compass_view.py --base URL --rover URL [--set ...]` (live).
  - `tools/compass_view.py DATASET [--speed 10]` (replay; 0 = as fast as possible).
  - `render(sol, history) -> str`, a pure function (unit-tested).

- [ ] **Step 1: Write the failing test**

Append to `tests/test_solver.py`:
```python
def test_compass_view_render():
    import compass_view
    from compass.solver import Solution
    sol = Solution(1000, "TRACK", 352.7, -6.1, 0.4, 0.9, [-0.1, 0.88, -0.09], 0.002, 24, ["C", "E", "G"])
    txt = compass_view.render(sol, ["TRACK"] * 5 + ["SEARCH"])
    assert "352.7" in txt and "TRACK" in txt and "24" in txt
    txt2 = compass_view.render(Solution(2000, "SEARCH", flags=["ratio"]), [])
    assert "no heading" in txt2 and "ratio" in txt2
```

- [ ] **Step 2: Run and see it fail**

Run: `python3 -m pytest tests/test_solver.py::test_compass_view_render -q -p no:asyncio`
Expected: FAIL (`render` does not exist in the old `compass_view.py`)

- [ ] **Step 3: Replace `tools/compass_view.py`**

```python
#!/usr/bin/env python3
"""Live terminal view of the heading solver (laptop / development only).

Usage:
  compass_view.py --base serial:///dev/ttyACM2 --rover serial:///dev/ttyACM3 [--set key=value ...]
  compass_view.py --base tcp://gnss-compass.local:2101 --rover tcp://gnss-compass.local:2102
  compass_view.py DATASET [--speed 10]          replay a recorded dataset (0 = no delay)
Heading is green in TRACK and absent otherwise. Ctrl-C quits.
"""
import argparse, pathlib, sys, time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from compass import io  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.solver import Solver  # noqa: E402
from solve import make_config  # noqa: E402

GREEN, YELLOW, RED, DIM, RESET = "\033[32m", "\033[33m", "\033[31m", "\033[2m", "\033[0m"
MARK = {"TRACK": "█", "HOLD": "▄", "SEARCH": "▁"}


def render(sol, history) -> str:
    utc = (sol.tow_ms // 1000 - 18) % 86400
    lines = [f"GPS compass   {utc // 3600:02d}:{utc // 60 % 60:02d}:{utc % 60:02d} UTC   state {sol.state}"]
    if sol.heading_deg is not None:
        lines.append(f"{GREEN}  HEADING {sol.heading_deg:6.1f}°  ± {sol.sigma_heading_deg:.2f}°{RESET}")
        lines.append(f"  roll    {sol.roll_deg:6.1f}°  ± {sol.sigma_roll_deg:.2f}°")
        e, n, u = sol.baseline_enu
        lines.append(f"  baseline E {e:+.3f}  N {n:+.3f}  U {u:+.3f} m   length err {sol.length_err_m * 1000:+.1f} mm")
    else:
        lines.append(f"{YELLOW}  no heading{RESET}")
    ratio = f"{sol.ratio:.2f}" if sol.ratio not in (None, float('inf')) else "-"
    lines.append(f"  DDs {sol.n_dd}  systems {','.join(sol.systems) or '-'}  ratio {ratio}")
    if sol.flags:
        lines.append(f"{DIM}  flags {' '.join(sol.flags)}{RESET}")
    lines.append("  last 60 s: " + "".join(MARK.get(s, "?") for s in history[-60:]))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", nargs="?")
    ap.add_argument("--base")
    ap.add_argument("--rover")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--eph-cache", default=str(ROOT / "build/eph.json"))
    a = ap.parse_args()
    cfg = make_config(a.set)
    if a.dataset:
        store = EphStore()
        pairs = io.replay(a.dataset, store)
    elif a.base and a.rover:
        store = EphStore.load(a.eph_cache)
        pairs = io.live(a.base, a.rover, store)
    else:
        ap.error("give DATASET or both --base and --rover")
    s, hist = Solver(cfg, store), []
    try:
        for b, r in pairs:
            sol = s.step(b, r)
            hist.append(sol.state)
            sys.stdout.write("\033[H\033[J" + render(sol, hist) + "\n")
            sys.stdout.flush()
            if a.dataset and a.speed > 0:
                time.sleep(1.0 / a.speed)
    except KeyboardInterrupt:
        pass
    finally:
        if not a.dataset:
            store.save(a.eph_cache)


if __name__ == "__main__":
    main()
```

Update the README line for `compass_view.py`:
```markdown
- `python3 tools/compass_view.py --base serial:///dev/ttyACM2 --rover serial:///dev/ttyACM3`: live heading view on the laptop (or `DATASET --speed 10` to replay).
```

- [ ] **Step 4: Run the full suite**

Run: `python3 -m pytest -q -p no:asyncio`
Expected: all pass. Also check by hand: `python3 tools/compass_view.py data/outdoor/2026-12-09_static-north_12min --speed 0 | tail -8` ends with a TRACK frame showing a heading near 353°.

- [ ] **Step 5: Commit**

```bash
git add tools/compass_view.py tests/test_solver.py README.md
git commit -m "compass_view: live/replay view on top of the new solver

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```
