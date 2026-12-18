# Pico fusion, phase 3 (the C pipeline from raw receiver bytes): implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The unaided heading pipeline in C from the receivers' raw bytes: RTCM3 framing, MSM7 and broadcast
ephemeris decoding (`compass.rtcm`, `compass.receiver`), base/rover pairing (`compass.io.Pairer`), orbits and
geometry (`compass.orbits`), the lock monitor and `form_dd` (`compass.epochs`), feeding phase 2's solver, with
the same double differences and Solutions as the Python's live path.

**Architecture:** Five modules in `firmware/fusion/`: `fx_rtcm.c` (CRC-24Q, MSM7, ephemerides kept as their raw
bit fields and scaled on use), `fx_orbit.c` (a fixed ephemeris pool, satellite positions, lines of sight),
`fx_rx.c` (the byte decoder, scanning a buffer as `ReceiverDecoder.feed` does, and the pairer), `fx_epoch.c`
(locks, `form_dd`) and `fx_compass.c` (`Solver.step` from bytes). Satellites get a slot in the order compass
sorts their names, so fixed arrays replace the dicts and keep their iteration order. Only what `form_dd` can use is
kept (G/E/C, the PREFER codes), which leaves its output unchanged. The host test feeds the same raw files as
the Python in the same order and replays the Python's search rankings (as in phase 2), so every epoch must
match; committed tests use a synthetic receiver pair encoded by `tools/make_rtcm_synth.py`.

**Tech Stack:** C11 (host: cc with ASan/UBSan; device: Pico SDK 2.3.1), Python 3.11 + numpy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-17-pico-fusion-design.md` (phase 3).

**How this plan was made:** as in phase 2, the code was drafted and run before the plan was written, and the
plan assembled from the verified files. What shaped it is under "Found while drafting".

## Global Constraints

- Public repo: never commit `data/` recordings, coordinates or WiFi details. Dataset vectors go under `build/`
  only (`tools/make_solver_vectors.py --dataset` refuses any other output). Committed streams are synthetic, at a
  made-up place (`tools/make_rtcm_synth.py`: open Atlantic, random orbits).
- No change to the Python pipeline.
- Python semantics kept where they decide something: values computed with the same double operations
  (`pow` where Python writes `**`, `x * (pi / 180)` for `math.radians`, Python's float `%`); dict order (first
  insertion wins ties, a replaced key keeps its place); `max` takes the first of equals; regex `finditer`
  resumes after a match whether or not its checksum passes.
- Static RAM of the whole C side (search + solver + pipeline) next to the relay's 138 KB: under 100 KB.
- Commit messages end with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01AgQoQvwEu5UVUzGC6vH8ns
  ```

## Found while drafting

- **Compare with the live path, not `io.replay`.** `replay` decodes both files whole before solving, so its
  ephemeris store already holds ephemerides from the future. The reference is `ReceiverDecoder.feed` in chunks,
  `io.Pairer` and `Solver.step`, as `io.live` runs them.
- **The feed order goes in the vectors.** Feeding both files by byte fraction let them drift 8 s apart (they carry
  different amounts of ephemeris and NMEA), so `Pairer` (5 s) dropped 109 of 727 epochs. The generator now feeds
  both up to the same epoch in turn and writes each piece as a `feed` line; the C test follows them.
- **`feed()` returns its epochs after the whole chunk.** An ephemeris arriving later in the same chunk is already
  stored when the solver runs; the C holds a completed epoch until its feed ends (or the next epoch starts).
- **Ephemeris pool eviction.** Dropping the ephemeris furthest in time lost Galileo E10's only (older)
  ephemeris to fresh ones of other satellites (26 epochs differed on the 2 h recording). An ephemeris whose toe
  has passed and that is not its satellite's nearest can never be the nearest again, so those go first: exact
  down to 64 slots (48 is too few; the recording has 46 satellites with ephemerides).
- **RAM.** Lines of sight for the satellites in view only (not all 192 slots), 2 epochs waiting per receiver, the
  completed epoch held in place, one MSM buffer for both decoders, 1,100 carried bytes (anything older than the
  longest frame cannot become an item), and one flat member list in `form_dd`.

---

### Task 1: The pipeline in C, exact on a synthetic receiver pair

**Files:**
- Create: `firmware/fusion/fx_rtcm.h`, `fx_rtcm.c`, `fx_orbit.h`, `fx_orbit.c`, `fx_rx.h`, `fx_rx.c`, `fx_epoch.h`, `fx_epoch.c`, `fx_compass.h`, `fx_compass.c`
- Create: `tools/make_rtcm_synth.py`; `tests/vectors/stream_synth/` and `tests/vectors/stream_synth.csv` (generated)
- Create: `firmware/tests/solver_vec.h` (moved out of `test_solver.c`), `firmware/tests/test_rx.c`
- Modify: `tools/make_solver_vectors.py` (`--stream`, the synthetic stream by default), `firmware/tests/test_solver.c`, `scripts/test_firmware.sh`

**Interfaces:**
- Consumes: phase 2's `fx_solver_t`, `fx_solver_init`, `fx_solver_step(s, tow_ms, dd_or_NULL, out)`, `fxd_t`,
  `fx_solution_t`, the `search` hook; `compass.receiver.ReceiverDecoder`, `compass.io.Pairer`, `compass.rtcm`'s
  field specs.
- Produces:
  - `int fx_decode_msm7(const uint8_t *frame, int len, fx_msm_t *out)`, `int fx_decode_eph(...)`,
    `double fx_eph_field(const fx_eph_t *, int field)`, `uint32_t fx_crc24q(const uint8_t *, int)`
  - `fx_store_t` with `fx_store_init/add/get`; `fx_sat_ecef`, `fx_llh_to_ecef`, `fx_enu_matrix`,
    `fx_geometry(store, want[3], tow_ms, llh, fx_geom_t *)`
  - `fx_rx_t`: `fx_rx_init(r, store)`, `fx_rx_feed(r, bytes, n, fx_epoch_fn, ctx)`; `fx_pair_t`: `fx_pair_init`,
    `fx_pair_add(p, role, ep, fx_pair_fn, ctx)` (role 0 base, 1 rover)
  - `fx_locks_init/update`, `fx_form_dd(base, rover, geom, cfg, slips, fxd_t *)`
  - `fx_compass_t`: `fx_compass_init(c, cfg, on_solution, ctx)`, `fx_compass_feed(c, role, bytes, n)`,
    `fx_compass_step(c, base, rover)`
  - Vector lines `source,<dir>` and `feed,<role>,<start>,<end>` (documented in `make_solver_vectors.py`).

- [ ] **Step 1: Write the synthetic receiver pair generator** (`tools/make_rtcm_synth.py`, below) and check the
  Python solves it: 2 epochs `no-position`, then a fix near 352.7 deg, `slipped:G09` and a refix at the 26th epoch.
- [ ] **Step 2: Add the streaming reference** to `tools/make_solver_vectors.py` (below: `epoch_ends`,
  `schedule`, `stream`, `--stream`, the synthetic stream in the default run) and run it:
  `.venv/bin/python tools/make_solver_vectors.py`. Expected: `tests/vectors/stream_synth.csv` with 40 `sol` lines;
  `lsq_cases.csv` and `solver_cases.csv` unchanged.
- [ ] **Step 3: Move the vector helpers** into `firmware/tests/solver_vec.h` (below; `test_solver.c` includes it)
  and write `firmware/tests/test_rx.c` (below); add it to `scripts/test_firmware.sh`. Running it fails to compile
  (`fx_compass.h` missing).
- [ ] **Step 4: Implement** the five modules (below).
- [ ] **Step 5: Run** `scripts/test_firmware.sh`. Expected: `stream_synth.csv: 40 epochs (2 without a position),
  1140 double differences: 0 epochs differ ... 0 Solutions differ, 0 rank-replay errors, 0 unpaired` and
  `95 checks, 0 failures`; the other tests as before.
- [ ] **Step 6: Commit** ("Firmware: the pipeline from raw receiver bytes in C, exact against the Python").

`tools/make_rtcm_synth.py`:

```python
#!/usr/bin/env python3
"""A synthetic receiver pair as raw byte streams: base.rtcm3 and rover.rtcm3 (RTCM3 MSM7 + broadcast
ephemerides + NMEA GGA/RMC, as the LC29H(AA) sends them) and meta.json, for a made-up sky over a made-up place
(open Atlantic; no recording involved), so the C pipeline from raw bytes can be tested and benchmarked with
files that may be committed.

The orbits are random but plausible Keplerian elements, encoded with the same field specs compass.rtcm decodes;
ranges come from the decoded ephemerides (compass.orbits.sat_ecef), as the solver will compute them. Events
along the way exercise the paths of the pipeline: no position for the first epochs, a GPS satellite flagged
unhealthy, a BeiDou GEO (never used), a new ephemeris (new toe and IODE) part way, and a loss of lock (the
lock-time indicator drops) on one rover signal.

    tools/make_rtcm_synth.py [--out tests/vectors/stream_synth] [--epochs 40]
"""
import argparse, json, math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tools"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import gnsslog  # noqa: E402
from compass import rtcm  # noqa: E402
from compass.orbits import enu_matrix, llh_to_ecef, sat_ecef  # noqa: E402

LLH = (12.5, -30.0, 15.0)              # open Atlantic: clearly not a recording site
GEOID = 25.0                           # GGA geoid separation; ellipsoidal height = altitude + this
BASELINE_ENU = 0.893 * np.array([math.sin(math.radians(352.7)) * math.cos(math.radians(-4.0)),
                                 math.cos(math.radians(352.7)) * math.cos(math.radians(-4.0)),
                                 math.sin(math.radians(-4.0))])
T0 = 200000                            # GPS seconds of week of the first epoch
WEEK = 2400
SIGS = {"G": [("1C", 2), ("5Q", 23)], "E": [("1C", 2), ("5Q", 23)], "C": [("2I", 2), ("5P", 23)]}
MT = {"G": 1077, "E": 1097, "C": 1127}
EPH = {"G": (1019, rtcm._GPS1019), "E": (1046, rtcm._GAL1046), "C": (1042, rtcm._BDS1042)}
SQRTA = {"G": 5153.7, "E": 5440.6, "C": 5282.6}
TOE_STEP = {"G": 16, "E": 60, "C": 8}


class BitWriter:
    def __init__(self):
        self.v, self.n = 0, 0

    def put(self, bits, x):
        x = int(x)
        if x < 0:
            x += 1 << bits
        assert 0 <= x < (1 << bits), (bits, x)
        self.v = self.v << bits | x
        self.n += bits

    def payload(self):
        pad = -self.n % 8
        return (self.v << pad).to_bytes((self.n + pad) // 8, "big")


def frame(payload: bytes) -> bytes:
    head = bytes([0xD3, len(payload) >> 8 & 3, len(payload) & 0xFF]) + payload
    return head + gnsslog.crc24q(head).to_bytes(3, "big")


def encode_eph(sys, el):
    """el: field name -> value (scaled units); returns the frame and the Eph it decodes to."""
    mt, spec = EPH[sys]
    w = BitWriter()
    w.put(12, mt)
    for name, bits, signed, scale in spec:
        x = 0 if name is None else round(el[name] / scale)
        x = max(0, min(x, (1 << bits) - 1)) if not signed else max(-(1 << (bits - 1)), min(x, (1 << (bits - 1)) - 1))
        w.put(bits, x)
    fr = frame(w.payload())
    eph = rtcm.decode_eph(fr)
    assert eph is not None
    return fr, eph


def elements(rng, sys, prn, toe, iode):
    return {"prn": prn, "week": WEEK % (1 << (13 if sys == "C" else 12 if sys == "E" else 10)), "iode": iode,
            "idot": rng.normal(0, 1e-10), "toc": toe, "af2": 0.0, "af1": 0.0, "af0": 0.0,
            "crs": rng.normal(0, 50), "dn": 4.5e-9, "M0": rng.uniform(-math.pi, math.pi),
            "cuc": rng.normal(0, 2e-6), "e": rng.uniform(0.001, 0.02), "cus": rng.normal(0, 2e-6),
            "sqrtA": SQRTA[sys], "toe": toe, "cic": rng.normal(0, 1e-7),
            "omega0": rng.uniform(-math.pi, math.pi), "cis": rng.normal(0, 1e-7), "i0": rng.uniform(0.94, 0.98),
            "crc": rng.normal(200, 50), "omega": rng.uniform(-math.pi, math.pi), "omegadot": -8e-9,
            "health": 0}


def sky(rng):
    """Per system 6 satellites above 15 deg at T0, plus a GPS one flagged unhealthy; and a BeiDou GEO (prn 3)."""
    rx = llh_to_ecef(*LLH)
    R = enu_matrix(LLH[0], LLH[1])
    sats = {}
    for sys in "GEC":
        prn, want = 6, 7 if sys == "G" else 6
        while sum(s[0] == sys for s in sats) < want:
            prn += 1
            toe = (T0 - (14 if sys == "C" else 0)) // TOE_STEP[sys] * TOE_STEP[sys]
            for _ in range(200):                       # elements that put it in view
                el = elements(rng, sys, prn, toe, prn % 32)
                fr, eph = encode_eph(sys, el)
                d = sat_ecef(eph, T0) - rx
                up = (R @ (d / np.linalg.norm(d)))[2]
                if up > math.sin(math.radians(15)):
                    break
            else:
                continue
            if sys == "G" and sum(s[0] == "G" for s in sats) == 6:
                el["health"] = 1
                fr, eph = encode_eph(sys, el)
            sats[f"{sys}{prn:02d}"] = {"el": el, "frames": [fr], "ephs": [eph]}
    geo = elements(rng, "C", 3, (T0 - 14) // 8 * 8, 1)
    fr, eph = encode_eph("C", geo)
    sats["C03"] = {"el": geo, "frames": [fr], "ephs": [eph]}
    return sats


def msm7(sys, tow_ms, multi, cells):
    """cells: [(prn, sig id, phase-range ms, lock, cnr)]; one per (prn, signal) present."""
    prns = sorted({c[0] for c in cells})
    sigs = sorted({c[1] for c in cells})
    have = {(c[0], c[1]): c for c in cells}
    w = BitWriter()
    w.put(12, MT[sys])
    w.put(12, 0)
    w.put(30, ((tow_ms - 14000) % rtcm.WEEK_MS) if sys == "C" else tow_ms)
    w.put(1, multi)
    w.put(3 + 7 + 2 + 2 + 1 + 3, 0)
    w.put(64, sum(1 << (64 - p) for p in prns))
    w.put(32, sum(1 << (32 - g) for g in sigs))
    mask = [(p, g) in have for p in prns for g in sigs]
    w.put(len(mask), sum(1 << (len(mask) - 1 - k) for k, m in enumerate(mask) if m))
    rough = {}
    for p in prns:
        phr = min(have[(p, g)][2] for g in sigs if (p, g) in have)
        rough[p] = math.floor(phr * 1024) / 1024
    for p in prns:
        w.put(8, int(rough[p]))
    for p in prns:
        w.put(4, 0)
    for p in prns:
        w.put(10, round((rough[p] - int(rough[p])) * 1024))
    for p in prns:
        w.put(14, 0)
    order = [have[(p, g)] for p in prns for g in sigs if (p, g) in have]
    for c in order:
        w.put(20, 0)                                   # fine pseudorange
    for c in order:
        w.put(24, round((c[2] - rough[c[0]]) * 2 ** 31))
    for c in order:
        w.put(10, c[3])
    for c in order:
        w.put(1, 0)
    for c in order:
        w.put(10, c[4])
    for c in order:
        w.put(15, 0)
    return frame(w.payload())


def nmea(tow_s, with_fix):
    hh, mm, ss = int(tow_s // 3600) % 24, int(tow_s // 60) % 60, tow_s % 60
    t = f"{hh:02d}{mm:02d}{ss:05.2f}"
    lat, lon = abs(LLH[0]), abs(LLH[1])
    la = f"{int(lat):02d}{(lat - int(lat)) * 60:010.7f}"
    lo = f"{int(lon):03d}{(lon - int(lon)) * 60:010.7f}"
    ns, ew = "N" if LLH[0] >= 0 else "S", "E" if LLH[1] >= 0 else "W"
    q = 1 if with_fix else 0
    gga = gnsslog.nmea(f"GNGGA,{t},{la},{ns},{lo},{ew},{q},12,0.8,{LLH[2] - GEOID:.3f},M,{GEOID:.3f},M,,")
    rmc = gnsslog.nmea(f"GNRMC,{t},A,{la},{ns},{lo},{ew},0.0,0.0,150426,,,A,V")
    return gga + rmc


def make(out: pathlib.Path, n_epochs: int, seed: int = 5):
    rng = np.random.default_rng(seed)
    sats = sky(rng)
    rx = {"base": llh_to_ecef(*LLH)}
    rx["rover"] = rx["base"] + enu_matrix(LLH[0], LLH[1]).T @ BASELINE_ENU
    amb = {(s, code, role): int(rng.integers(-500, 500)) for s in sats for code, _ in SIGS[s[0]]
           for role in rx}
    clock = {"base": 1234.5, "rover": -876.25}       # receiver clock terms, metres (cancel in double differences)
    renew = sorted(s for s in sats if s[0] == "E")[1]
    slip = (sorted(s for s in sats if s[0] == "G")[2], "1C")
    streams = {r: bytearray() for r in rx}
    for k in range(n_epochs):
        tow_s = T0 + k
        if k == n_epochs // 2:                       # a new ephemeris (next toe, new IODE): nearest from here on
            el = dict(sats[renew]["el"], toe=sats[renew]["el"]["toe"] + 60, iode=sats[renew]["el"]["iode"] + 1)
            fr, eph = encode_eph("E", el)
            sats[renew]["frames"].append(fr)
            sats[renew]["ephs"].append(eph)
        for role in rx:
            s = streams[role]
            s += nmea(tow_s - 1, with_fix=k >= 2)    # the position arrives from the third epoch
            if k % 10 == 0 or k == n_epochs // 2:
                for sat in sorted(sats):
                    s += sats[sat]["frames"][-1]
            for i, sys in enumerate("GEC"):
                cells = []
                for sat in sorted(x for x in sats if x[0] == sys):
                    eph = sats[sat]["ephs"][-1]
                    rho = np.linalg.norm(sat_ecef(eph, tow_s) - rx[role])
                    for code, sig in SIGS[sys]:
                        f = rtcm.FREQ[(sys, code[0])]
                        lam = rtcm.C / f
                        cyc = (rho + clock[role]) / lam + amb[(sat, code, role)] + rng.normal(0, 0.004)
                        lock = 100 + k
                        if role == "rover" and (sat, code) == slip and k >= 25:
                            lock = k - 25                # the receiver lost lock at k = 25: indicator restarts
                            cyc += 17
                        cells.append((int(sat[1:]), sig, cyc * lam / rtcm.RANGE_MS, min(lock, 1023), 45 * 16))
                s += msm7(sys, tow_s * 1000, int(i < 2), cells)
    out.mkdir(parents=True, exist_ok=True)
    for role, s in streams.items():
        (out / f"{role}.rtcm3").write_bytes(bytes(s))
    az = math.degrees(math.atan2(BASELINE_ENU[0], BASELINE_ENU[1])) % 360
    (out / "meta.json").write_text(json.dumps({
        "description": "synthetic receiver pair (tools/make_rtcm_synth.py): made-up orbits over a made-up place",
        "truth": {"heading_deg": round(az, 3), "heading_tol_deg": 1.0}}, indent=1) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=pathlib.Path, default=ROOT / "tests/vectors/stream_synth")
    ap.add_argument("--epochs", type=int, default=40)
    a = ap.parse_args()
    make(a.out, a.epochs)


if __name__ == "__main__":
    main()
```

`tools/make_solver_vectors.py`:

```python
#!/usr/bin/env python3
"""Test vectors for the C solver (firmware/fusion/fx_lsq.c, fx_track.c, fx_solver.c).

Default: synthetic vectors into tests/vectors/ (deterministic; commit them): lsq_cases.csv (compass.lsq),
solver_cases.csv (compass.solver scenarios: search, fix, track, slips, reference change, hold, timeout) and
stream_synth.csv with its raw streams in stream_synth/ (tools/make_rtcm_synth.py, fed as --stream does). With
--dataset, a recording is replayed through compass.solver.Solver and every epoch is captured; that sky gives away
the recording location, so the output must be under build/ (never committed).

solver file, one record per line ('#' lines are comments):
  scenario,<name>                       a fresh solver with the default Config
  cfg,<field>,<value>                   a Config override (before the scenario's first epoch)
  epoch,<tow_ms>,<n>                    n = -1: no receiver position (step gets no double differences)
  row,<sat>,<ref>,<freq>,<lam>,<uE>,<uN>,<uU>,<phi>,<el>,<slip>
  rank,<n epochs>,<status>,<ia>,<it>,<ratio>   the Python ranking of each search the epoch made, in order
  sol,<tow>,<state>,<heading>,<roll>,<sig h>,<sig r>,<bE>,<bN>,<bU>,<len err>,<n_dd>,<systems>,<ratio>,<flags>
      (none for None; systems as letters; flags joined by ';', last so they may contain commas)
  truth,<from tow ms>,<to tow ms>,<baseline azimuth deg>,<tol deg>   datasets only, from meta.json
  source,<dataset dir>                  streams only: the raw files (base.rtcm3, rover.rtcm3) the C test reads
                                        (relative to this file's directory unless absolute)
  feed,<role>,<start>,<end>             streams only: bytes [start, end) of base (0) or rover (1) go to its decoder;
                                        the epochs they complete follow
"""
import argparse, json, math, os, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tests", ROOT / "tools"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import make_rtcm_synth  # noqa: E402
import make_search_vectors as msv  # noqa: E402
import synth  # noqa: E402
from compass import io, solver as solver_mod  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.lsq import solve_baseline  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.receiver import ReceiverDecoder  # noqa: E402


def f17(x):
    return "none" if x is None else "%.17g" % x


class Capture:
    """Wraps the solver's form_dd and search to record each epoch's double differences and rankings."""

    def __init__(self, f):
        self.f, self.dd, self.ranks = f, None, []
        self.orig_form, self.orig_search = solver_mod.form_dd, solver_mod.search

    def __enter__(self):
        def form(*a, **k):
            self.dd = self.orig_form(*a, **k)
            return self.dd

        def search(stack, cfg, grid, window=None):
            status, ia, it, ratio, _ = msv.expected([d for d, _ in stack], window)
            self.ranks.append((len(stack), status, ia, it, ratio))
            return self.orig_search(stack, cfg, grid, window)

        solver_mod.form_dd, solver_mod.search = form, search
        return self

    def __exit__(self, *exc):
        solver_mod.form_dd, solver_mod.search = self.orig_form, self.orig_search

    def step(self, s, base, rover, geom=None):
        self.dd, self.ranks = None, []
        sol = s.step(base, rover, geom)
        w, dd = self.f.write, self.dd
        w(f"epoch,{base.tow_ms},{-1 if dd is None else len(dd)}\n")
        for k in range(0 if dd is None else len(dd)):
            w("row,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d\n" % (dd.sat[k], dd.ref[k], f17(dd.freq[k]), f17(dd.lam[k]),
                                                      *(f17(x) for x in dd.u[k]), f17(dd.phi[k]), f17(dd.el[k]),
                                                      int(dd.slip[k])))
        for n, status, ia, it, ratio in self.ranks:
            w(f"rank,{n},{status},{ia},{it},{f17(ratio)}\n")
        b = sol.baseline_enu or [None] * 3
        w("sol,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s\n" % (
            sol.tow_ms, sol.state, f17(sol.heading_deg), f17(sol.roll_deg), f17(sol.sigma_heading_deg),
            f17(sol.sigma_roll_deg), *(f17(x) for x in b), f17(sol.length_err_m), sol.n_dd, "".join(sol.systems),
            f17(sol.ratio), ";".join(sol.flags)))
        return sol


# -- least squares ---------------------------------------------------------------------------------------------
def lsq_cases(f):
    rng = np.random.default_rng(21)
    for case in range(24):
        n = int(rng.integers(5, 31))
        e = rng.normal(size=(n + 1, 3))
        e[:, 2] = np.abs(e[:, 2]) + 0.2
        e /= np.linalg.norm(e, axis=1)[:, None]
        lam = rng.choice([0.1903, 0.2548, 0.1920], size=n)
        a = (e[1:] - e[0]) / lam[:, None]
        L = 0.893
        bt = L * (1 + rng.normal(0, 0.01)) * e[int(rng.integers(0, n + 1))]
        y = a @ bt + rng.normal(0, 0.01 if case % 3 else 0.05, n)
        b0 = None if case % 4 == 0 else bt + rng.normal(0, 0.05, 3)
        fit = solve_baseline(a * lam[:, None], lam, y, L, 0.02, 0.01, b0=b0)
        w = f.write
        w("lsq,%d,%d,%s,%s,%s,%s,%s,%s\n" % (n, b0 is not None, *(f17(x) for x in (b0 if b0 is not None else [0] * 3)),
                                             f17(L), f17(0.02), f17(0.01)))
        A = a * lam[:, None] / lam[:, None]     # the rows exactly as solve_baseline forms them
        for k in range(n):
            w("a,%s,%s,%s,%s\n" % (*(f17(x) for x in A[k]), f17(y[k])))
        w("fit,%s,%s,%s\n" % (",".join(f17(x) for x in fit.b), ",".join(f17(x) for x in fit.cov.ravel()),
                              f17(fit.free_len)))
        w("res,%s\n" % ",".join(f17(x) for x in fit.res))


# -- solver scenarios ------------------------------------------------------------------------------------------
def b_of(az, tilt):
    return 0.893 * synth.unit(az, tilt)


def rolling(k):
    return 0.893 * synth.unit(270.0, 20 * math.sin(2 * math.pi * k / 6))


def scenario(cap, name, steps, **cfg):
    cap.f.write(f"scenario,{name}\n")
    for k, v in cfg.items():
        cap.f.write(f"cfg,{k},{v}\n")
    s = solver_mod.Solver(Config(**cfg))
    for base, rover, geom in steps:
        cap.step(s, base, rover, geom)


def static_steps(seed, az, tilt, n, noise=0.02):
    sk = synth.sky(seed=seed)
    for k in range(n):
        yield synth.epochs(b_of(az, tilt), sk, 1000 * (k + 1), noise, k)


def slip_steps():
    sk = synth.sky(seed=3)
    ev = sorted(s for s in sk if s[0] == "E")[2]
    gv = sorted(s for s in sk if s[0] == "G")[1]
    for k in range(30):
        extra = {}
        if k >= 12:
            extra[(ev, "1C")] = 7                   # flagged: the receiver reports loss of lock at k = 12
        if k >= 20:
            extra[(gv, "5Q")] = 3                   # unflagged: caught by the residual or the L1 - L5 check
        b, r, g = synth.epochs(rolling(k), sk, 1000 * (k + 1), 0.01, k, extra_cycles=extra)
        if k == 12:
            for o in r.sats[ev]:
                o.lock = 1
        yield b, r, g


def refchange_steps():
    sk = synth.sky(seed=6)
    top = max((s for s in sk if s[0] == "G"), key=lambda s: sk[s][1])
    sk2 = {s: v for s, v in sk.items() if s != top}
    for k in range(16):
        yield synth.epochs(b_of(200.0, 3.0), sk if k < 8 else sk2, 1000 * (k + 1), 0.02, k)


def hold_steps():
    sk = synth.sky(seed=8)
    few = dict(list(((s, v) for s, v in sk.items() if s[0] == "G"))[:3])
    for k in range(17):
        yield synth.epochs(b_of(45.0, 0.0), few if 5 <= k < 11 else sk, 1000 * (k + 1), 0.01, k)


def turning_steps():
    sk = synth.sky(seed=9)
    for k in range(22):
        b, r, g = synth.epochs(b_of(100.0 + 15.0 * min(k, 8), 2.0), sk, 1000 * (k + 1), 0.02, k)
        if k < 2:
            b.pos_llh = r.pos_llh = None
            g = None
        yield b, r, g


def solver_cases(f):
    cap = Capture(f)
    with cap:
        scenario(cap, "static", static_steps(7, 352.7, -6.0, 15))
        scenario(cap, "slips", slip_steps())
        scenario(cap, "reference-change", refchange_steps())
        scenario(cap, "hold-timeout", hold_steps(), hold_timeout_s=3)
        scenario(cap, "no-position-then-turning", turning_steps())
        scenario(cap, "starboard-mount", static_steps(11, 123.0, 8.0, 12), rover_side="starboard",
                 heading_offset_deg=1.5)
        scenario(cap, "noisy", static_steps(12, 300.0, -20.0, 25, noise=0.06))


def truth_lines(meta: dict, t0_ms: int) -> list:
    """meta.json's truth as `truth,<from tow ms>,<to tow ms>,<baseline azimuth>,<tol>` lines."""
    tr = meta.get("truth") or {}
    if tr.get("segments"):
        return ["truth,%d,%d,%s,%s\n" % (t0_ms + round(s["from_min"] * 60000), t0_ms + round(s["to_min"] * 60000),
                                          f17(s["baseline_az_deg"]), f17(s["tol_deg"])) for s in tr["segments"]]
    if tr.get("heading_deg") is not None and meta.get("rover_side") is None:
        return ["truth,%d,%d,%s,%s\n" % (t0_ms, t0_ms + 7 * 86400000, f17(tr["heading_deg"]),
                                          f17(tr.get("heading_tol_deg", 2.0)))]
    return []


def dataset(f, path, max_epochs=None):
    store = EphStore()
    cap = Capture(f)
    t0 = None
    with cap:
        f.write("scenario,dataset\n")
        s = solver_mod.Solver(Config(), store)
        for k, (b, r) in enumerate(io.replay(path, store)):
            if max_epochs is not None and k >= max_epochs:
                break
            t0 = b.tow_ms if t0 is None else t0
            cap.step(s, b, r)
    meta = json.loads((pathlib.Path(path) / "meta.json").read_text())
    if t0 is not None:
        f.writelines(truth_lines(meta, t0))


CHUNK = 1024


def epoch_ends(data: bytes, step: int = 256) -> dict:
    """tow_ms -> the byte offset by which a ReceiverDecoder has emitted that epoch (fed in step-byte pieces)."""
    dec, out = ReceiverDecoder(), {}
    for i in range(0, len(data), step):
        for ep in dec.feed(data[i:i + step]):
            out.setdefault(ep.tow_ms, min(len(data), i + step))
    return out


def schedule(data, chunk: int = CHUNK):
    """The order the two recordings are fed in as a live pair: (role, start, end), role 0 = base, 1 = rover.
    Both are fed up to the same epoch in turn (as receivers on one clock deliver them), in pieces of at most chunk
    bytes."""
    ends = [epoch_ends(x) for x in data]
    pos = [0, 0]
    for tow in sorted(set(ends[0]) | set(ends[1])) + [None]:
        for role in (0, 1):
            stop = len(data[role]) if tow is None else ends[role].get(tow, pos[role])
            while pos[role] < stop:
                a = pos[role]
                pos[role] = min(stop, a + chunk)
                yield role, a, pos[role]


def stream(f, path, max_epochs=None, chunk=CHUNK, rel_to=None):
    """A recording as compass.io.live sees it: both byte streams fed in pieces to ReceiverDecoder, epochs paired
    by io.Pairer, ephemerides arriving as they are received (io.replay instead decodes whole files first)."""
    d = pathlib.Path(path).resolve()
    data = [(d / "base.rtcm3").read_bytes(), (d / "rover.rtcm3").read_bytes()]
    store = EphStore()
    dec = [ReceiverDecoder(store.add), ReceiverDecoder(store.add)]
    pairer = io.Pairer()
    src = os.path.relpath(d, rel_to) if rel_to else str(d)
    f.write(f"scenario,stream\nsource,{src}\n")
    t0, n = None, 0
    with Capture(f) as cap:
        s = solver_mod.Solver(Config(), store)
        for role, a, b in schedule(data, chunk):
            if max_epochs is not None and n >= max_epochs:
                break
            f.write(f"feed,{role},{a},{b}\n")
            for ep in dec[role].feed(data[role][a:b]):
                for base, rover in pairer.add(("base", "rover")[role], ep):
                    t0 = base.tow_ms if t0 is None else t0
                    cap.step(s, base, rover)
                    n += 1
    if t0 is not None:
        f.writelines(truth_lines(json.loads((d / "meta.json").read_text()), t0))


def bench_header(path):
    """The synthetic "static" scenario as C data, for the Pico benchmark (firmware/apps/search_bench)."""
    rows, sols = [], []

    class Keep(Capture):
        def step(self, s, base, rover, geom=None):
            self.dd, self.ranks = None, []
            sol = s.step(base, rover, geom)
            rows.append(self.dd)
            sols.append(sol)
            return sol

    with Keep(None) as cap:
        s = solver_mod.Solver(Config())
        for b, r, g in static_steps(7, 352.7, -6.0, 15):
            cap.step(s, b, r, g)
    out = ["/* Generated by tools/make_solver_vectors.py --bench-header: the synthetic \"static\" scenario (no real",
           " * location): 15 epochs, truth 352.7 deg. */", "#pragma once", '#include "fx_dd.h"', "#include <math.h>",
           f"#define SOLVER_BENCH_N {len(rows)}", "static const fxd_t solver_bench_dd[SOLVER_BENCH_N] = {"]
    for dd in rows:
        n = len(dd)
        sat = ", ".join("{'%s', %d}" % (x[0], int(x[1:])) for x in dd.sat)
        ref = ", ".join("{'%s', %d}" % (x[0], int(x[1:])) for x in dd.ref)
        u = ", ".join("{%s, %s, %s}" % tuple(f17(v) for v in x) for x in dd.u)
        out.append(f"    {{.tow_ms = {dd.tow_ms}, .n = {n}, .sat = {{{sat}}}, .ref = {{{ref}}},")
        out.append("     .freq = {%s}, .lam = {%s}," % (", ".join(f17(x) for x in dd.freq), ", ".join(f17(x) for x in dd.lam)))
        out.append("     .u = {%s}, .phi = {%s}, .el = {%s}, .slip = {%s}}," % (
            u, ", ".join(f17(x) for x in dd.phi), ", ".join(f17(x) for x in dd.el), ", ".join(str(int(x)) for x in dd.slip)))
    out.append("};")
    out.append("static const char *const solver_bench_state[SOLVER_BENCH_N] = {%s};" %
               ", ".join('"%s"' % x.state for x in sols))
    out.append("static const double solver_bench_heading[SOLVER_BENCH_N] = {%s};" %
               ", ".join("NAN" if x.heading_deg is None else f17(x.heading_deg) for x in sols))
    pathlib.Path(path).write_text("\n".join(out) + "\n")


def bench_stream_header(path):
    """The committed synthetic streams' feed order and the Python's states and headings, for the Pico benchmark
    (the stream bytes themselves are embedded by CMake from tests/vectors/stream_synth/)."""
    vec = ROOT / "tests/vectors"
    feeds, states, headings = [], [], []
    for line in (vec / "stream_synth.csv").read_text().splitlines():
        f = line.split(",")
        if f[0] == "feed":
            feeds.append(tuple(int(x) for x in f[1:4]))
        elif f[0] == "sol":
            states.append(f[2])
            headings.append("NAN" if f[3] == "none" else f[3])
    sizes = [(vec / "stream_synth" / f"{r}.rtcm3").stat().st_size for r in ("base", "rover")]
    out = ["/* Generated by tools/make_solver_vectors.py --bench-stream-header from tests/vectors/stream_synth.csv:",
           " * the synthetic receiver pair (tools/make_rtcm_synth.py, no real location). */", "#pragma once",
           "#include <math.h>", "#include <stdint.h>",
           f"#define STREAM_BASE_N {sizes[0]}", f"#define STREAM_ROVER_N {sizes[1]}",
           "extern const unsigned char stream_base[STREAM_BASE_N], stream_rover[STREAM_ROVER_N];",
           f"#define STREAM_FEEDS {len(feeds)}",
           "static const int32_t stream_feed[STREAM_FEEDS][3] = {" + ", ".join("{%d, %d, %d}" % x for x in feeds) + "};",
           f"#define STREAM_EPOCHS {len(states)}",
           "static const char *const stream_state[STREAM_EPOCHS] = {" + ", ".join(f'"{s}"' for s in states) + "};",
           "static const double stream_heading[STREAM_EPOCHS] = {" + ", ".join(headings) + "};"]
    pathlib.Path(path).write_text("\n".join(out) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", type=pathlib.Path, help="replay this dataset directory")
    ap.add_argument("--out", type=pathlib.Path, help="with --dataset: output file under build/")
    ap.add_argument("--max-epochs", type=int)
    ap.add_argument("--stream", action="store_true",
                    help="with --dataset: feed the raw streams as a live receiver pair would (the C test reads them too)")
    ap.add_argument("--bench-header", type=pathlib.Path, help="write the Pico benchmark's scenario here instead")
    ap.add_argument("--bench-stream-header", type=pathlib.Path,
                    help="write the Pico benchmark's stream schedule and expectations here instead")
    a = ap.parse_args()
    if a.bench_header:
        bench_header(a.bench_header)
        return
    if a.bench_stream_header:
        bench_stream_header(a.bench_stream_header)
        return
    if a.dataset:
        out = (a.out or pathlib.Path("missing")).resolve()
        if (ROOT / "build").resolve() not in out.parents:
            ap.error("--dataset vectors reveal the recording location: --out must be under build/")
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w") as f:
            f.write("# generated by tools/make_solver_vectors.py --dataset\n")
            (stream if a.stream else dataset)(f, a.dataset, a.max_epochs)
        return
    vec = ROOT / "tests/vectors"
    with open(vec / "lsq_cases.csv", "w") as f:
        f.write("# generated by tools/make_solver_vectors.py\n")
        lsq_cases(f)
    with open(vec / "solver_cases.csv", "w") as f:
        f.write("# generated by tools/make_solver_vectors.py\n")
        solver_cases(f)
    make_rtcm_synth.make(vec / "stream_synth", 40)
    with open(vec / "stream_synth.csv", "w") as f:
        f.write("# generated by tools/make_solver_vectors.py (streams: tools/make_rtcm_synth.py)\n")
        stream(f, vec / "stream_synth", rel_to=vec)


if __name__ == "__main__":
    main()
```

`firmware/tests/solver_vec.h`:

```c
/* Shared by the host tests that read tools/make_solver_vectors.py files: parsing, the Python's search ranking
 * replayed into the C solver, and the comparison of one Solution. Static: one test program includes it. */
#ifndef SOLVER_VEC_H
#define SOLVER_VEC_H

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_solver.h"

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static FILE *open_or_die(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    return f;
}

static char *field(char **p) {          /* the next comma-separated field; empty fields are kept */
    char *s = *p;
    if (!s) return "";
    char *c = strchr(s, ',');
    if (c) {
        *c = 0;
        *p = c + 1;
    } else {
        *p = NULL;
    }
    return s;
}

static int num(const char *s, double *v) {   /* 0 for "none" */
    if (!strcmp(s, "none")) return 0;
    *v = strtod(s, NULL);
    return 1;
}

static double rel(double a, double b) { return fabs(a - b) / fmax(1.0, fabs(b)); }

/* -- solver replays ----------------------------------------------------------------------------------------- */
typedef struct {
    int n, status, ia, it;
    double ratio;
} rank_t;

static rank_t ranks[8];
static int n_ranks, used_ranks, rank_errors;

static void replay_search(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n,
                          fxs_result_t *out) {
    (void)ctx;
    (void)c;
    (void)stack;
    *out = (fxs_result_t){.status = FXS_COUNT, .best = -1, .s1 = UINT32_MAX, .s2 = UINT32_MAX};
    if (used_ranks >= n_ranks) {
        rank_errors++;
        return;
    }
    const rank_t *r = &ranks[used_ranks++];
    if (r->n != n) rank_errors++;
    out->status = (fxs_status_t)r->status;
    out->best = r->status == FXS_OK ? r->ia * FXS_NTILT + r->it : -1;
    out->ratio = r->ratio;
}

static int state_of(const char *s) { return !strcmp(s, "TRACK") ? FX_TRACK : !strcmp(s, "HOLD") ? FX_HOLD : FX_SEARCH; }
static const char *state_name(int s) { return s == FX_TRACK ? "TRACK" : s == FX_HOLD ? "HOLD" : "SEARCH"; }

static double angdiff(double a, double b) {
    double d = fmod(fabs(a - b), 360.0);
    return d > 180.0 ? 360.0 - d : d;
}

/* a row line's fields (after "row") into dd->...[k] */
static void parse_row(char *p, fxd_t *dd, int k) {
    char *sat = field(&p), *ref = field(&p);
    dd->sat[k] = (fx_sat_t){sat[0], (uint8_t)atoi(sat + 1)};
    dd->ref[k] = (fx_sat_t){ref[0], (uint8_t)atoi(ref + 1)};
    dd->freq[k] = strtod(field(&p), NULL);
    dd->lam[k] = strtod(field(&p), NULL);
    for (int i = 0; i < 3; i++) dd->u[k][i] = strtod(field(&p), NULL);
    dd->phi[k] = strtod(field(&p), NULL);
    dd->el[k] = strtod(field(&p), NULL);
    dd->slip[k] = (uint8_t)atoi(field(&p));
}

/* a rank line's fields (after "rank") */
static void parse_rank(char *p) {
    rank_t *r = &ranks[n_ranks++];
    r->n = atoi(field(&p));
    r->status = atoi(field(&p));
    r->ia = atoi(field(&p));
    r->it = atoi(field(&p));
    r->ratio = strtod(field(&p), NULL);
}

/* Compares one Solution; returns the reason it differs, or NULL. */
static const char *differs(const fx_solution_t *c, char *p) {
    static char why[512];
    double v[8];
    int has[8];
    int tow = atoi(field(&p));
    int state = state_of(field(&p));
    for (int i = 0; i < 8; i++) has[i] = num(field(&p), &v[i]);   /* heading .. length_err */
    int n_dd = atoi(field(&p));
    char *systems = field(&p);
    double ratio = 0;
    int has_ratio = num(field(&p), &ratio);
    char *flags = p ? p : "";
    if (tow != c->tow_ms) return "tow";
    if (state != c->state) return "state";
    if (has[0] != c->has_fix) return "has_fix";
    if (c->has_fix) {
        double cv[8] = {c->heading_deg, c->roll_deg, c->sigma_heading_deg, c->sigma_roll_deg, c->baseline[0],
                         c->baseline[1], c->baseline[2], c->length_err_m};
        if (angdiff(cv[0], v[0]) > 1e-6 || fabs(cv[1] - v[1]) > 1e-6) {
            snprintf(why, sizeof why, "heading/roll %.9f/%.9f vs %.9f/%.9f", cv[0], cv[1], v[0], v[1]);
            return why;
        }
        if (rel(cv[2], v[2]) > 1e-6 || rel(cv[3], v[3]) > 1e-6) return "sigmas";
        for (int i = 4; i < 8; i++)
            if (fabs(cv[i] - v[i]) > 1e-9) return "baseline/length";
    }
    if (n_dd != c->n_dd) return "n_dd";
    if (strcmp(systems, c->systems)) return "systems";
    if (has_ratio != c->has_ratio || (has_ratio && !(ratio == c->ratio || rel(c->ratio, ratio) < 1e-12)))
        return "ratio";
    if (strcmp(flags, c->flags)) {
        snprintf(why, sizeof why, "flags '%s' vs '%s'", c->flags, flags);
        return why;
    }
    return NULL;
}

#endif
```

`firmware/tests/test_rx.c`:

```c
/* Host test for the C pipeline from raw bytes (fx_rtcm, fx_orbit, fx_rx, fx_epoch, fx_compass) against the
 * Python's live path: tools/make_solver_vectors.py --stream writes, for a recording, the order its two byte
 * streams are fed in ("feed" lines) and what compass.solver.Solver made of every paired epoch: the double
 * differences ("row" lines), the search rankings and the Solution. This program reads the same raw files, feeds
 * them in the same order, replays the rankings into the C solver (as test_solver does: the search is checked by
 * test_search) and compares each epoch's double differences and Solution.
 *
 *   test_rx [PATH]          the Python's rankings replayed: everything must match (no PATH:
 *                           tests/vectors/stream_synth.csv, made-up streams from tools/make_rtcm_synth.py)
 *   test_rx --c-search PATH the C's own search: agreement and the share of fixes within the truth reported */
#include "fx_compass.h"
#include "solver_vec.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif

static fx_compass_t comp;
static FILE *vec;
static char line[8192];
static uint8_t *data[2];
static long size[2];
static int c_search, shown;

static struct {
    int epochs, nopos, rows, dd_bad, sol_bad, py_fix, c_fix, both_fix, same_state, extra, in_truth[2], good[2],
        n_truth;
    double max_du, max_del, max_dphi, max_dh, truth[8][4];
} st;

static uint8_t *read_file(const char *path, long *n) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    fseek(f, 0, SEEK_END);
    *n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *b = malloc((size_t)*n);
    if (fread(b, 1, (size_t)*n, f) != (size_t)*n) exit(2);
    fclose(f);
    return b;
}

/* the expected epoch: its double differences and Solution line */
static fxd_t want;
static int want_n;
static char want_sol[8192];

static int next_line(void) {
    while (fgets(line, sizeof line, vec)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] != '#') return 1;
    }
    return 0;
}

/* reads epoch .. sol; 0 if the file has something else next (the Python made no epoch here) */
static int read_epoch(void) {
    long at = ftell(vec);
    if (!next_line() || strncmp(line, "epoch,", 6)) {
        fseek(vec, at, SEEK_SET);
        return 0;
    }
    char *p = line;
    field(&p);
    want.tow_ms = atoi(field(&p));
    want_n = atoi(field(&p));
    want.n = 0;
    n_ranks = used_ranks = 0;
    while (next_line()) {
        char *q = line, *tag = field(&q);
        if (!strcmp(tag, "row")) parse_row(q, &want, want.n++);
        else if (!strcmp(tag, "rank")) parse_rank(q);
        else if (!strcmp(tag, "sol")) {
            snprintf(want_sol, sizeof want_sol, "%s", q);
            return 1;
        }
    }
    return 0;
}

static int same_sat(fx_sat_t a, fx_sat_t b) { return a.sys == b.sys && a.prn == b.prn; }

static const char *dd_differs(const fxd_t *dd) {
    static char why[256];
    if (want_n < 0) return dd ? "C has a position, Python not" : NULL;
    if (!dd) return "Python has a position, C not";
    if (dd->n != want.n) {
        snprintf(why, sizeof why, "%d rows vs %d", dd->n, want.n);
        return why;
    }
    for (int k = 0; k < dd->n; k++) {
        if (!same_sat(dd->sat[k], want.sat[k]) || !same_sat(dd->ref[k], want.ref[k])) {
            snprintf(why, sizeof why, "row %d: %c%02d-%c%02d vs %c%02d-%c%02d", k, dd->sat[k].sys, dd->sat[k].prn,
                     dd->ref[k].sys, dd->ref[k].prn, want.sat[k].sys, want.sat[k].prn, want.ref[k].sys,
                     want.ref[k].prn);
            return why;
        }
        if (dd->freq[k] != want.freq[k] || dd->lam[k] != want.lam[k]) return "freq/lam";
        if (dd->slip[k] != want.slip[k]) return "slip";
        for (int i = 0; i < 3; i++) st.max_du = fmax(st.max_du, fabs(dd->u[k][i] - want.u[k][i]));
        st.max_del = fmax(st.max_del, fabs(dd->el[k] - want.el[k]));
        st.max_dphi = fmax(st.max_dphi, fabs(dd->phi[k] - want.phi[k]));
        if (st.max_du > 1e-12 || st.max_del > 1e-9 || st.max_dphi > 1e-9) {
            snprintf(why, sizeof why, "row %d: |du| %.3g, |del| %.3g, |dphi| %.3g", k, st.max_du, st.max_del,
                     st.max_dphi);
            return why;
        }
    }
    return NULL;
}

static void in_truth(int who, int32_t tow, double h) {
    for (int k = 0; k < st.n_truth; k++)
        if (tow >= st.truth[k][0] && tow < st.truth[k][1]) {
            st.in_truth[who]++;
            st.good[who] += angdiff(h, st.truth[k][2]) <= st.truth[k][3];
        }
}

static void on_solution(void *ctx, const fx_compass_t *c, const fxd_t *dd, const fx_solution_t *sol) {
    (void)ctx;
    (void)c;
    (void)dd;
    (void)sol;
}

static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    (void)ctx;
    if (!read_epoch()) {
        st.extra++;
        if (shown++ < 10) printf("  C paired epoch %d, the Python did not\n", base->tow_ms);
        return;
    }
    if (!c_search) comp.solver.search = replay_search;
    fx_compass_step(&comp, base, rover);
    const fxd_t *dd = want_n < 0 && !comp.has_llh ? NULL : comp.has_llh ? &comp.dd : NULL;
    const fx_solution_t *sol = &comp.sol;
    st.epochs++;
    st.nopos += want_n < 0;
    st.rows += want.n;
    const char *why = base->tow_ms != want.tow_ms ? "tow" : dd_differs(dd);
    if (why) {
        st.dd_bad++;
        if (shown++ < 10) {
            printf("  epoch %d: double differences: %s\n    C:     ", base->tow_ms, why);
            for (int k = 0; dd && k < dd->n; k++)
                printf(" %c%02d-%c%02d", dd->sat[k].sys, dd->sat[k].prn, dd->ref[k].sys, dd->ref[k].prn);
            printf("\n    Python:");
            for (int k = 0; k < want.n; k++)
                printf(" %c%02d-%c%02d", want.sat[k].sys, want.sat[k].prn, want.ref[k].sys, want.ref[k].prn);
            printf("\n");
        }
    }
    char copy[8192];
    snprintf(copy, sizeof copy, "%s", want_sol);
    char *q = copy;
    field(&q);
    int py_state = state_of(field(&q));
    double h = 0;
    int py_fix = num(field(&q), &h);
    st.py_fix += py_fix;
    st.c_fix += sol->has_fix;
    st.same_state += py_state == sol->state;
    if (py_fix) in_truth(1, base->tow_ms, h);
    if (sol->has_fix) in_truth(0, base->tow_ms, sol->heading_deg);
    if (py_fix && sol->has_fix) {
        st.both_fix++;
        st.max_dh = fmax(st.max_dh, angdiff(sol->heading_deg, h));
    }
    if (c_search) return;
    if (used_ranks != n_ranks) rank_errors++;
    snprintf(copy, sizeof copy, "%s", want_sol);
    why = differs(sol, copy);
    if (why) {
        st.sol_bad++;
        if (shown++ < 10)
            printf("  epoch %d: Solution: %s (C %s, flags '%s')\n", base->tow_ms, why, state_name(sol->state),
                   sol->flags);
    }
}

static void got_epoch(void *ctx, const fx_epoch_t *ep) {
    fx_pair_add(&comp.pair, (int)(intptr_t)ctx, ep, paired, NULL);
}

int main(int argc, char **argv) {
    int a = 1;
    if (argc > 1 && !strcmp(argv[1], "--c-search")) c_search = 1, a++;
    const char *vpath = a < argc ? argv[a] : VECTORS "/stream_synth.csv";   /* default: the synthetic streams */
    vec = open_or_die(vpath);
    fx_cfg_t cfg;
    fx_cfg_default(&cfg);
    fx_compass_init(&comp, &cfg, on_solution, NULL);
    /* the truth lines are at the end: read them first */
    while (next_line()) {
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "truth") && st.n_truth < 8) {
            for (int i = 0; i < 4; i++) st.truth[st.n_truth][i] = strtod(field(&p), NULL);
            st.n_truth++;
        }
    }
    rewind(vec);
    while (next_line()) {
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "source")) {
            char dir[1024], path[1200];                  /* relative to the vectors file's directory */
            const char *slash = strrchr(vpath, '/');
            if (p[0] == '/' || !slash) snprintf(dir, sizeof dir, "%s", p);
            else snprintf(dir, sizeof dir, "%.*s/%s", (int)(slash - vpath), vpath, p);
            snprintf(path, sizeof path, "%s/base.rtcm3", dir);
            data[0] = read_file(path, &size[0]);
            snprintf(path, sizeof path, "%s/rover.rtcm3", dir);
            data[1] = read_file(path, &size[1]);
        } else if (!strcmp(tag, "feed")) {
            int role = atoi(field(&p));
            long s = atol(field(&p)), e = atol(field(&p));
            CHECK(data[role] && e <= size[role]);
            fx_rx_feed(&comp.rx[role], data[role] + s, (int)(e - s), got_epoch, (void *)(intptr_t)role);
        } else if (!strcmp(tag, "epoch")) {
            st.extra--;                                   /* an epoch the C did not pair */
            if (shown++ < 10) printf("  Python epoch %s, the C did not pair it\n", p);
        }
    }
    double gc = st.in_truth[0] ? (double)st.good[0] / st.in_truth[0] : 1.0;
    double gp = st.in_truth[1] ? (double)st.good[1] / st.in_truth[1] : 1.0;
    printf("%s%s: %d epochs (%d without a position), %d double differences: %d epochs differ (max |du| %.2g, "
           "|del| %.2g deg, |dphi| %.2g cyc); %d Solutions differ, %d rank-replay errors, %d unpaired\n",
           vpath, c_search ? " (C search)" : "", st.epochs, st.nopos, st.rows, st.dd_bad, st.max_du, st.max_del,
           st.max_dphi, st.sol_bad, rank_errors, st.extra);
    printf("  states agree %.2f%%; fixes C %d / Python %d (both %d, max heading diff %.4f deg); within the truth: "
           "C %d of %d (%.1f%%), Python %d of %d (%.1f%%)\n",
           st.epochs ? 100.0 * st.same_state / st.epochs : 0.0, st.c_fix, st.py_fix, st.both_fix, st.max_dh,
           st.good[0], st.in_truth[0], 100 * gc, st.good[1], st.in_truth[1], 100 * gp);
    CHECK(st.epochs > 0);
    CHECK(st.extra == 0);
    CHECK(st.dd_bad == 0);
    if (c_search) {
        CHECK(gc >= gp - 0.02);
    } else {
        CHECK(st.sol_bad == 0);
        CHECK(rank_errors == 0);
    }
    printf("%d checks, %d failures\n", checks, fails);
    return fails != 0;
}
```

`firmware/fusion/fx_rtcm.h`:

```c
/* compass.rtcm in C: RTCM3 CRC-24Q, MSM7 observations and broadcast ephemerides (GPS 1019, BeiDou 1042,
 * Galileo 1046) for the LC29H(AA) streams.
 *
 * Only what compass.epochs.form_dd can use is kept: Galileo, BeiDou and GPS satellites (QZSS messages still
 * count for epoch boundaries but carry no observations) and the signal codes of its PREFER list. Satellites
 * get a slot in the order compass sorts their names ("C01" < "E01" < "G01"). */
#ifndef FX_RTCM_H
#define FX_RTCM_H

#include <stdint.h>

#define FX_C 299792458.0
#define FX_WEEK_MS 604800000
#define FX_NSLOT 192            /* 'C' prn 1..64 -> 0..63, 'E' -> 64..127, 'G' -> 128..191 */
#define FX_NCODE 9              /* compass.epochs.PREFER: 1C 1X 2I 1P 5Q 5X 5I 5P 5D */
#define FX_MAXMSM 64            /* MSM cells */

extern const char fx_code_name[FX_NCODE][3];

static inline int fx_slot(char sys, int prn) {
    int base = sys == 'C' ? 0 : sys == 'E' ? 64 : sys == 'G' ? 128 : -1;
    return base < 0 || prn < 1 || prn > 64 ? -1 : base + prn - 1;
}
static inline char fx_slot_sys(int slot) { return slot < 64 ? 'C' : slot < 128 ? 'E' : 'G'; }
static inline int fx_slot_prn(int slot) { return slot % 64 + 1; }

uint32_t fx_crc24q(const uint8_t *p, int n);

typedef struct {                /* one signal: compass.rtcm.SigObs, cut to what form_dd needs */
    uint8_t slot, code;         /* code: index in PREFER */
    uint8_t half, has_cp;
    uint16_t lock, cnr;         /* cn0 = cnr / 16.0 dB-Hz */
    double cp;                  /* carrier phase, cycles */
} fx_obs_t;

typedef struct {
    int32_t tow_ms;             /* GPS time of week (BeiDou converted) */
    int multi;                  /* more MSM messages follow for this epoch */
    int n;
    uint64_t present[3];        /* slots with any decoded signal (also codes not kept): they replace the
                                   epoch's earlier signals of that satellite, as dict.update does */
    fx_obs_t obs[FX_MAXMSM];
} fx_msm_t;

/* frame: a whole RTCM3 frame (0xD3 .. CRC), CRC already checked. Returns 1 for an MSM7 message of G/E/J/C
 * (J with no observations), 0 otherwise (as decode_msm7 returns None). */
int fx_decode_msm7(const uint8_t *frame, int len, fx_msm_t *out);

/* Broadcast ephemeris as transmitted: the orbital fields raw (the bit pattern, signed or not as the message
 * defines it), scaled when used (fx_orbit.c). */
enum { FXE_TOE, FXE_SQRTA, FXE_E, FXE_DN, FXE_M0, FXE_OMEGA, FXE_CUS, FXE_CUC, FXE_CRS, FXE_CRC, FXE_I0,
       FXE_IDOT, FXE_CIS, FXE_CIC, FXE_OMEGA0, FXE_OMEGADOT, FXE_N };
typedef struct {
    uint8_t slot, health;
    uint16_t iode;
    uint32_t raw[FXE_N];
} fx_eph_t;

/* Returns 1 for a 1019/1042/1046 ephemeris with prn != 0 (decode_eph), 0 otherwise. */
int fx_decode_eph(const uint8_t *frame, int len, fx_eph_t *out);
/* The orbital field as compass.rtcm.Eph holds it (scaled, in its units). */
double fx_eph_field(const fx_eph_t *e, int field);

#endif
```

`firmware/fusion/fx_rtcm.c`:

```c
/* compass.rtcm in C. Every value is computed with the same double operations as the Python, so the decoded
 * phases and ephemerides are bit for bit the same. */
#include "fx_rtcm.h"

#include <string.h>

const char fx_code_name[FX_NCODE][3] = {"1C", "1X", "2I", "1P", "5Q", "5X", "5I", "5P", "5D"};

#define RANGE_MS (FX_C * 1e-3)
#define L1 1575.42e6
#define L5 1176.45e6
#define B1 1561.098e6

uint32_t fx_crc24q(const uint8_t *p, int n) {
    static uint32_t table[256];
    if (!table[1])
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i << 16;
            for (int k = 0; k < 8; k++) c = (c << 1) ^ (c & 0x800000 ? 0x1864CFB : 0);
            table[i] = c & 0xFFFFFF;
        }
    uint32_t crc = 0;
    for (int i = 0; i < n; i++) crc = ((crc << 8) & 0xFFFFFF) ^ table[(crc >> 16) ^ p[i]];
    return crc;
}

/* MSB-first bit reader over the payload; a read past the end sets bad */
typedef struct {
    const uint8_t *p;
    int nbits, pos, bad;
} bits_t;

static uint32_t getu(bits_t *b, int k) {
    if (b->pos + k > b->nbits) {
        b->bad = 1;
        b->pos += k;
        return 0;
    }
    uint32_t v = 0;
    for (int i = 0; i < k; i++, b->pos++) v = v << 1 | (b->p[b->pos >> 3] >> (7 - (b->pos & 7)) & 1);
    return v;
}
static int32_t gets(bits_t *b, int k) {
    uint32_t x = getu(b, k);
    return k < 32 && x >> (k - 1) ? (int32_t)(x - (1u << k)) : (int32_t)x;
}
static uint64_t getu64(bits_t *b, int k) {
    uint64_t hi = k > 32 ? getu(b, k - 32) : 0;
    return hi << (k > 32 ? 32 : 0) | getu(b, k > 32 ? 32 : k);
}

/* MSM signal-mask index (1-based) -> PREFER index, -1 for a code form_dd never picks, -2 for no code at all
 * (compass.rtcm.SIG: the cell is dropped). Frequencies follow compass.rtcm.FREQ. */
static int sig_code(char sys, int g, double *f) {
    static const struct { char sys; uint8_t g; int8_t code; } map[] = {
        {'G', 2, 0}, {'G', 3, 3}, {'G', 4, -1}, {'G', 8, -1}, {'G', 9, -1}, {'G', 10, -1}, {'G', 15, -1},
        {'G', 16, -1}, {'G', 17, -1}, {'G', 22, 6}, {'G', 23, 4}, {'G', 24, 5}, {'G', 30, -1}, {'G', 31, -1},
        {'G', 32, 1},
        {'J', 2, -1}, {'J', 15, -1}, {'J', 16, -1}, {'J', 17, -1}, {'J', 22, -1}, {'J', 23, -1}, {'J', 24, -1},
        {'J', 30, -1}, {'J', 31, -1}, {'J', 32, -1},
        {'E', 2, 0}, {'E', 3, -1}, {'E', 4, -1}, {'E', 5, 1}, {'E', 6, -1}, {'E', 8, -1}, {'E', 9, -1},
        {'E', 10, -1}, {'E', 11, -1}, {'E', 12, -1}, {'E', 14, -1}, {'E', 15, -1}, {'E', 16, -1}, {'E', 18, -1},
        {'E', 19, -1}, {'E', 20, -1}, {'E', 22, 6}, {'E', 23, 4}, {'E', 24, 5},
        {'C', 2, 2}, {'C', 3, -1}, {'C', 4, -1}, {'C', 8, -1}, {'C', 9, -1}, {'C', 10, -1}, {'C', 14, -1},
        {'C', 15, -1}, {'C', 16, -1}, {'C', 22, 8}, {'C', 23, 7}, {'C', 24, 5}, {'C', 25, -1}, {'C', 30, -1},
        {'C', 31, 3}, {'C', 32, 1},
    };
    for (unsigned i = 0; i < sizeof map / sizeof *map; i++)
        if (map[i].sys == sys && map[i].g == g) {
            int c = map[i].code;
            if (c >= 0) {
                char band = fx_code_name[c][0];
                *f = band == '5' ? L5 : band == '2' ? B1 : L1;      /* C '2' is B1I; 'G'/'E' never pick a '2' */
            }
            return c;
        }
    return -2;
}

int fx_decode_msm7(const uint8_t *frame, int len, fx_msm_t *out) {
    bits_t b = {frame + 3, (len - 6) * 8, 0, 0};
    int mt = (int)getu(&b, 12);
    char sys = mt == 1077 ? 'G' : mt == 1097 ? 'E' : mt == 1117 ? 'J' : mt == 1127 ? 'C' : 0;
    if (!sys) return 0;
    getu(&b, 12);
    uint32_t tow = getu(&b, 30);
    out->tow_ms = (int32_t)(sys == 'C' ? (tow + 14000) % FX_WEEK_MS : tow);
    out->multi = (int)getu(&b, 1);
    getu(&b, 3 + 7 + 2 + 2 + 1 + 3);
    uint64_t satmask = getu64(&b, 64);
    uint32_t sigmask = getu(&b, 32);
    int sats[64], sigs[32], ns = 0, ng = 0;
    for (int i = 0; i < 64; i++)
        if (satmask >> (63 - i) & 1) sats[ns++] = i + 1;
    for (int i = 0; i < 32; i++)
        if (sigmask >> (31 - i) & 1) sigs[ng++] = i + 1;
    int ncell = ns * ng;
    if (ncell > 64) return 0;
    uint64_t cellmask = ncell ? getu64(&b, ncell) : 0;
    int cs[64], cg[64], nc = 0;
    for (int k = 0; k < ncell; k++)
        if (cellmask >> (ncell - 1 - k) & 1) {
            cs[nc] = k / ng;
            cg[nc++] = sigs[k % ng];
        }
    uint32_t rint[64], rmod[64];
    for (int i = 0; i < ns; i++) rint[i] = getu(&b, 8);
    getu(&b, 4 * ns);
    for (int i = 0; i < ns; i++) rmod[i] = getu(&b, 10);
    b.pos += 14 * ns;                                      /* rough phase-range rates */
    b.pos += 20 * nc;                                      /* fine pseudoranges */
    int32_t fcp[64];
    uint16_t lock[64], cnr[64];
    uint8_t half[64];
    for (int k = 0; k < nc; k++) fcp[k] = gets(&b, 24);
    for (int k = 0; k < nc; k++) lock[k] = (uint16_t)getu(&b, 10);
    for (int k = 0; k < nc; k++) half[k] = (uint8_t)getu(&b, 1);
    for (int k = 0; k < nc; k++) cnr[k] = (uint16_t)getu(&b, 10);
    getu(&b, 15 * nc);                                     /* fine phase-range rates (and the length check) */
    if (b.bad) return 0;
    out->n = 0;
    memset(out->present, 0, sizeof out->present);
    for (int k = 0; k < nc; k++) {
        int s = sats[cs[k]], i = cs[k];
        double f = 0;
        int code = sig_code(sys, cg[k], &f);
        if (code == -2 || rint[i] == 255) continue;        /* no code, or no rough range: no SigObs */
        int slot = sys == 'J' ? -1 : fx_slot(sys, s);
        if (slot < 0) continue;
        out->present[slot / 64] |= 1ull << (slot % 64);
        if (code < 0) continue;
        double rough = rint[i] + rmod[i] / 1024.0;
        fx_obs_t *o = &out->obs[out->n++];
        o->slot = (uint8_t)slot;
        o->code = (uint8_t)code;
        o->has_cp = fcp[k] != -(1 << 23);
        o->cp = o->has_cp ? (rough + fcp[k] * 0x1p-31) * RANGE_MS * f / FX_C : 0.0;
        o->lock = lock[k];
        o->half = half[k];
        o->cnr = cnr[k];
    }
    return 1;
}

/* compass.rtcm._GPS1019 / _BDS1042 / _GAL1046: (field, bits, signed) in transmission order after the message
 * number; FXE_N + k are fields the orbit does not use (prn, week, iode, health, clock, skipped bits). */
enum { X_PRN = FXE_N, X_IODE, X_HEALTH, X_SKIP };
typedef struct { int8_t field, bits, sgn; } spec_t;
static const spec_t GPS[] = {
    {X_PRN, 6, 0}, {X_SKIP, 10, 0}, {X_SKIP, 4, 0}, {X_SKIP, 2, 0}, {FXE_IDOT, 14, 1}, {X_IODE, 8, 0},
    {X_SKIP, 16, 0}, {X_SKIP, 8, 1}, {X_SKIP, 16, 1}, {X_SKIP, 22, 1}, {X_SKIP, 10, 0}, {FXE_CRS, 16, 1},
    {FXE_DN, 16, 1}, {FXE_M0, 32, 1}, {FXE_CUC, 16, 1}, {FXE_E, 32, 0}, {FXE_CUS, 16, 1}, {FXE_SQRTA, 32, 0},
    {FXE_TOE, 16, 0}, {FXE_CIC, 16, 1}, {FXE_OMEGA0, 32, 1}, {FXE_CIS, 16, 1}, {FXE_I0, 32, 1},
    {FXE_CRC, 16, 1}, {FXE_OMEGA, 32, 1}, {FXE_OMEGADOT, 24, 1}, {X_SKIP, 8, 1}, {X_HEALTH, 6, 0}, {-1, 0, 0}};
static const spec_t GAL[] = {
    {X_PRN, 6, 0}, {X_SKIP, 12, 0}, {X_IODE, 10, 0}, {X_SKIP, 8, 0}, {FXE_IDOT, 14, 1}, {X_SKIP, 14, 0},
    {X_SKIP, 6, 1}, {X_SKIP, 21, 1}, {X_SKIP, 31, 1}, {FXE_CRS, 16, 1}, {FXE_DN, 16, 1}, {FXE_M0, 32, 1},
    {FXE_CUC, 16, 1}, {FXE_E, 32, 0}, {FXE_CUS, 16, 1}, {FXE_SQRTA, 32, 0}, {FXE_TOE, 14, 0},
    {FXE_CIC, 16, 1}, {FXE_OMEGA0, 32, 1}, {FXE_CIS, 16, 1}, {FXE_I0, 32, 1}, {FXE_CRC, 16, 1},
    {FXE_OMEGA, 32, 1}, {FXE_OMEGADOT, 24, 1}, {X_SKIP, 10, 1}, {X_SKIP, 10, 1}, {X_HEALTH, 2, 0}, {-1, 0, 0}};
static const spec_t BDS[] = {
    {X_PRN, 6, 0}, {X_SKIP, 13, 0}, {X_SKIP, 4, 0}, {FXE_IDOT, 14, 1}, {X_IODE, 5, 0}, {X_SKIP, 17, 0},
    {X_SKIP, 11, 1}, {X_SKIP, 22, 1}, {X_SKIP, 24, 1}, {X_SKIP, 5, 0}, {FXE_CRS, 18, 1}, {FXE_DN, 16, 1},
    {FXE_M0, 32, 1}, {FXE_CUC, 18, 1}, {FXE_E, 32, 0}, {FXE_CUS, 18, 1}, {FXE_SQRTA, 32, 0},
    {FXE_TOE, 17, 0}, {FXE_CIC, 18, 1}, {FXE_OMEGA0, 32, 1}, {FXE_CIS, 18, 1}, {FXE_I0, 32, 1},
    {FXE_CRC, 18, 1}, {FXE_OMEGA, 32, 1}, {FXE_OMEGADOT, 24, 1}, {X_SKIP, 10, 1}, {X_SKIP, 10, 1},
    {X_HEALTH, 1, 0}, {-1, 0, 0}};

int fx_decode_eph(const uint8_t *frame, int len, fx_eph_t *out) {
    bits_t b = {frame + 3, (len - 6) * 8, 0, 0};
    int mt = (int)getu(&b, 12);
    char sys = mt == 1019 ? 'G' : mt == 1046 ? 'E' : mt == 1042 ? 'C' : 0;
    if (!sys) return 0;
    const spec_t *spec = sys == 'G' ? GPS : sys == 'E' ? GAL : BDS;
    int prn = 0;
    memset(out, 0, sizeof *out);
    for (const spec_t *s = spec; s->field >= 0; s++) {
        uint32_t x = getu(&b, s->bits);
        if (s->field < FXE_N) out->raw[s->field] = x;
        else if (s->field == X_PRN) prn = (int)x;
        else if (s->field == X_IODE) out->iode = (uint16_t)x;
        else if (s->field == X_HEALTH) out->health = (uint8_t)x;
    }
    if (b.bad || prn == 0) return 0;
    out->slot = (uint8_t)fx_slot(sys, prn);
    return 1;
}

/* the field's (bits, signed, scale) for the satellite's system, as the Python spec scales it */
#define PI_ICD 3.1415926535898
double fx_eph_field(const fx_eph_t *e, int field) {
    char sys = fx_slot_sys(e->slot);
    const spec_t *spec = sys == 'G' ? GPS : sys == 'E' ? GAL : BDS;
    const spec_t *s = spec;
    while (s->field != field) s++;
    uint32_t x = e->raw[field];
    double v = s->sgn ? (double)(s->bits < 32 && x >> (s->bits - 1) ? (int64_t)x - ((int64_t)1 << s->bits)
                                                                      : (int64_t)(int32_t)x)
                      : (double)x;
    switch (field) {
    case FXE_TOE: return v * (sys == 'G' ? 16 : sys == 'E' ? 60 : 8);
    case FXE_SQRTA: return v * 0x1p-19;
    case FXE_E: return v * 0x1p-33;
    case FXE_DN: case FXE_IDOT: case FXE_OMEGADOT: return v * (0x1p-43 * PI_ICD);
    case FXE_M0: case FXE_OMEGA: case FXE_I0: case FXE_OMEGA0: return v * (0x1p-31 * PI_ICD);
    case FXE_CRS: case FXE_CRC: return v * (sys == 'C' ? 0x1p-6 : 0x1p-5);
    default: return v * (sys == 'C' ? 0x1p-31 : 0x1p-29);     /* cuc, cus, cic, cis */
    }
}
```

`firmware/fusion/fx_orbit.h`:

```c
/* compass.orbits in C: broadcast-orbit satellite positions, an ephemeris store and the receiver -> satellite
 * geometry (unit vectors in ENU and elevations).
 *
 * The store is a fixed pool. EphStore keeps every ephemeris and picks the one whose toe is nearest; the pool,
 * when full, first drops ephemerides that can never be picked again (toe passed, not their satellite's
 * nearest at the latest epoch), so it gives the same picks as long as the current and upcoming ones fit. */
#ifndef FX_ORBIT_H
#define FX_ORBIT_H

#include "fx_rtcm.h"

#ifndef FX_EPH_SLOTS
#define FX_EPH_SLOTS 96
#endif

typedef struct {
    fx_eph_t e;
    uint32_t seq;                /* first insertion of its (toe, iode): ties go to the earlier, as dict order */
} fx_eph_slot_t;

typedef struct {
    int n;
    uint32_t next_seq;
    int has_now;
    double now_s;                /* GPS seconds of week of the latest geometry */
    fx_eph_slot_t slot[FX_EPH_SLOTS];
} fx_store_t;

typedef struct {                 /* one satellite's line of sight */
    double u[3];                 /* unit vector receiver -> satellite, ENU */
    double el_deg;
} fx_los_t;

void fx_store_init(fx_store_t *s);
void fx_store_add(fx_store_t *s, const fx_eph_t *e);
/* EphStore.get: nearest toe within 4 h, or NULL */
const fx_eph_t *fx_store_get(fx_store_t *s, int slot, double tow_s);

void fx_sat_ecef(const fx_eph_t *e, double tow_s, double out[3]);
void fx_llh_to_ecef(const double llh[3], double out[3]);
void fx_enu_matrix(double lat_deg, double lon_deg, double R[3][3]);

#define FX_MAXVIS 64             /* satellites with a line of sight in one epoch */
#define FX_NOLOS 0xFF

typedef struct {                 /* compass.orbits.geometry()'s dict: idx[slot] into los, or FX_NOLOS */
    uint8_t idx[FX_NSLOT];
    int n;
    fx_los_t los[FX_MAXVIS];
} fx_geom_t;

/* geometry(): a line of sight for each slot with want[slot / 64] bit set that has a usable ephemeris (G/E/C, not a
 * BeiDou GEO, GPS healthy) */
void fx_geometry(fx_store_t *s, const uint64_t want[3], int32_t tow_ms, const double llh[3], fx_geom_t *g);

#endif
```

`firmware/fusion/fx_orbit.c`:

```c
/* compass.orbits in C, with the Python's operations in its order (pow where it writes **), so on the host the
 * positions are bit for bit the same up to numpy's own sums in the line of sight. */
#include "fx_orbit.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define WGS84_A 6378137.0
#define WGS84_F (1 / 298.257223563)
#define HALF_WEEK 302400.0
#define MAX_AGE_S (4 * 3600)
#define DEG2RAD (3.141592653589793 / 180.0)
#define RAD2DEG (180.0 / 3.141592653589793)

static double pymod(double x, double w) {            /* Python's float %: the sign of w */
    double m = fmod(x, w);
    if (m != 0.0) {
        if ((w < 0) != (m < 0)) m += w;
    } else {
        m = copysign(0.0, w);
    }
    return m;
}
static double wrap(double dt) { return pymod(dt + HALF_WEEK, 2 * HALF_WEEK) - HALF_WEEK; }
static double sys_time(int slot, double tow_s) { return fx_slot_sys(slot) == 'C' ? tow_s - 14.0 : tow_s; }

void fx_store_init(fx_store_t *s) { memset(s, 0, sizeof *s); }

void fx_store_add(fx_store_t *s, const fx_eph_t *e) {
    int toe = (int)fx_eph_field(e, FXE_TOE);
    for (int i = 0; i < s->n; i++) {
        fx_eph_t *o = &s->slot[i].e;
        if (o->slot == e->slot && o->iode == e->iode && (int)fx_eph_field(o, FXE_TOE) == toe) {
            *o = *e;                                   /* same key: replaced in place, keeps its order */
            return;
        }
    }
    int k = s->n;
    if (k == FX_EPH_SLOTS) {
        /* Full. An ephemeris whose toe has passed and that is not its satellite's nearest can never be the
         * nearest again (time only moves on), so the oldest of those goes; if there is none, the furthest in
         * time. */
        double now = s->has_now ? s->now_s : fx_eph_field(e, FXE_TOE), oldest = 0, worst = -1;
        int obsolete = -1, furthest = 0;
        for (int i = 0; i < s->n; i++) {
            const fx_eph_t *o = &s->slot[i].e;
            double age = wrap((s->has_now ? sys_time(o->slot, now) : now) - fx_eph_field(o, FXE_TOE));
            if (fabs(age) > worst) worst = fabs(age), furthest = i;
            if (age > 0 && age > oldest && fx_store_get(s, o->slot, now) != o) oldest = age, obsolete = i;
        }
        k = obsolete >= 0 ? obsolete : furthest;
    } else {
        s->n++;
    }
    s->slot[k].e = *e;
    s->slot[k].seq = s->next_seq++;
}

const fx_eph_t *fx_store_get(fx_store_t *s, int slot, double tow_s) {
    const fx_eph_slot_t *best = NULL;
    double bd = 0;
    for (int i = 0; i < s->n; i++) {
        const fx_eph_slot_t *c = &s->slot[i];
        if (c->e.slot != slot) continue;
        double d = fabs(wrap(sys_time(slot, tow_s) - fx_eph_field(&c->e, FXE_TOE)));
        if (d <= MAX_AGE_S && (!best || d < bd || (d == bd && c->seq < best->seq))) best = c, bd = d;
    }
    return best ? &best->e : NULL;
}

void fx_sat_ecef(const fx_eph_t *e, double tow_s, double out[3]) {
    char sys = fx_slot_sys(e->slot);
    double mu = sys == 'G' ? 3.986005e14 : 3.986004418e14;
    double omge = sys == 'C' ? 7.292115e-5 : 7.2921151467e-5;
    double toe = fx_eph_field(e, FXE_TOE), ecc = fx_eph_field(e, FXE_E), sqrta = fx_eph_field(e, FXE_SQRTA);
    double A = pow(sqrta, 2);
    double tk = wrap(sys_time(e->slot, tow_s) - toe);
    double n = sqrt(mu / pow(A, 3)) + fx_eph_field(e, FXE_DN);
    double M = fx_eph_field(e, FXE_M0) + n * tk;
    double E = M;
    for (int i = 0; i < 30; i++) {
        double dE = (M - E + ecc * sin(E)) / (1 - ecc * cos(E));
        E += dE;
        if (fabs(dE) < 1e-13) break;
    }
    double v = atan2(sqrt(1 - pow(ecc, 2)) * sin(E), cos(E) - ecc);
    double phi = v + fx_eph_field(e, FXE_OMEGA);
    double s2 = sin(2 * phi), c2 = cos(2 * phi);
    double u = phi + fx_eph_field(e, FXE_CUS) * s2 + fx_eph_field(e, FXE_CUC) * c2;
    double r = A * (1 - ecc * cos(E)) + fx_eph_field(e, FXE_CRS) * s2 + fx_eph_field(e, FXE_CRC) * c2;
    double i = fx_eph_field(e, FXE_I0) + fx_eph_field(e, FXE_IDOT) * tk + fx_eph_field(e, FXE_CIS) * s2 +
               fx_eph_field(e, FXE_CIC) * c2;
    double x = r * cos(u), y = r * sin(u);
    double W = fx_eph_field(e, FXE_OMEGA0) + (fx_eph_field(e, FXE_OMEGADOT) - omge) * tk - omge * toe;
    out[0] = x * cos(W) - y * cos(i) * sin(W);
    out[1] = x * sin(W) + y * cos(i) * cos(W);
    out[2] = y * sin(i);
}

void fx_llh_to_ecef(const double llh[3], double out[3]) {
    double la = llh[0] * DEG2RAD, lo = llh[1] * DEG2RAD;
    double e2 = WGS84_F * (2 - WGS84_F);
    double N = WGS84_A / sqrt(1 - e2 * pow(sin(la), 2));
    out[0] = (N + llh[2]) * cos(la) * cos(lo);
    out[1] = (N + llh[2]) * cos(la) * sin(lo);
    out[2] = (N * (1 - e2) + llh[2]) * sin(la);
}

void fx_enu_matrix(double lat_deg, double lon_deg, double R[3][3]) {
    double la = lat_deg * DEG2RAD, lo = lon_deg * DEG2RAD;
    double r[3][3] = {{-sin(lo), cos(lo), 0.0},
                      {-sin(la) * cos(lo), -sin(la) * sin(lo), cos(la)},
                      {cos(la) * cos(lo), cos(la) * sin(lo), sin(la)}};
    memcpy(R, r, sizeof r);
}

void fx_geometry(fx_store_t *s, const uint64_t want[3], int32_t tow_ms, const double llh[3], fx_geom_t *g) {
    double rx[3], R[3][3], t = tow_ms / 1000.0;
    fx_llh_to_ecef(llh, rx);
    fx_enu_matrix(llh[0], llh[1], R);
    s->has_now = 1;
    s->now_s = t;
    g->n = 0;
    for (int slot = 0; slot < FX_NSLOT; slot++) {
        g->idx[slot] = FX_NOLOS;
        if (!(want[slot / 64] >> (slot % 64) & 1) || g->n == FX_MAXVIS) continue;
        int prn = fx_slot_prn(slot);
        if (fx_slot_sys(slot) == 'C' && (prn <= 5 || prn >= 59)) continue;     /* BeiDou GEO */
        const fx_eph_t *e = fx_store_get(s, slot, t);
        if (!e || (fx_slot_sys(slot) == 'G' && e->health)) continue;
        double p[3], d[3];
        fx_sat_ecef(e, t, p);
        for (int k = 0; k < 3; k++) d[k] = p[k] - rx[k];
        double norm = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        for (int k = 0; k < 3; k++) d[k] /= norm;
        fx_los_t *l = &g->los[g->n];
        for (int k = 0; k < 3; k++) l->u[k] = R[k][0] * d[0] + R[k][1] * d[1] + R[k][2] * d[2];
        l->el_deg = asin(fmax(-1.0, fmin(1.0, l->u[2]))) * RAD2DEG;
        g->idx[slot] = (uint8_t)g->n++;
    }
}
```

`firmware/fusion/fx_rx.h`:

```c
/* compass.receiver.ReceiverDecoder and compass.io.Pairer in C: one receiver's bytes -> epochs of MSM7 signals
 * with the latest NMEA position, ephemerides into a store; base and rover epochs paired by time. */
#ifndef FX_RX_H
#define FX_RX_H

#include "fx_orbit.h"

#ifndef FX_MAXOBS
#define FX_MAXOBS 96                /* signals per epoch (the recordings: at most 69) */
#endif
#define FXR_KEEP 1100               /* bytes carried between feeds. ReceiverDecoder keeps 2048, but an item not
                                       complete yet starts within the last 1029 bytes (the longest frame), so
                                       anything before cannot become one: the same items either way */
#define FXR_PIECE 512               /* a feed is scanned in pieces of at most this */
#ifndef FXP_CAP
#define FXP_CAP 2                   /* epochs waiting for their partner, per receiver */
#endif

typedef struct {                    /* compass.receiver.ReceiverEpoch */
    int32_t tow_ms;
    int has_llh;
    double llh[3];                  /* lat deg, lon deg, ellipsoidal height m */
    uint64_t sats[3];               /* slots with any signal (the keys of ReceiverEpoch.sats) */
    int n;
    fx_obs_t obs[FX_MAXOBS];
} fx_epoch_t;

typedef void (*fx_epoch_fn)(void *ctx, const fx_epoch_t *ep);

typedef struct {
    fx_store_t *store;              /* ephemerides go here (may be NULL) */
    int time_ok, has_llh, has_cur;
    int cur_done;                   /* cur is complete: passed on when the feed ends (feed() returns its epochs
                                       after the whole chunk, so an ephemeris later in it is already stored) or
                                       when the next epoch starts, whichever is first */
    double llh[3];
    int n;
    uint8_t buf[FXR_KEEP + FXR_PIECE];
    fx_epoch_t cur;
} fx_rx_t;

void fx_rx_init(fx_rx_t *r, fx_store_t *store);
/* ReceiverDecoder.feed: every epoch completed by these bytes goes to fn, in order, after the bytes are decoded
 * (if one feed completes two epochs, the first goes when the second starts) */
void fx_rx_feed(fx_rx_t *r, const uint8_t *data, int n, fx_epoch_fn fn, void *ctx);

typedef void (*fx_pair_fn)(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover);

typedef struct {                    /* compass.io.Pairer, with at most FXP_CAP waiting per receiver */
    int32_t max_age_ms, latest;
    int n[2];
    fx_epoch_t pending[2][FXP_CAP];
} fx_pair_t;

void fx_pair_init(fx_pair_t *p);
/* role 0 = base, 1 = rover */
void fx_pair_add(fx_pair_t *p, int role, const fx_epoch_t *ep, fx_pair_fn fn, void *ctx);

#endif
```

`firmware/fusion/fx_rx.c`:

```c
/* compass.receiver / compass.io.Pairer in C. */
#include "fx_rx.h"

#include <stdlib.h>
#include <string.h>

void fx_rx_init(fx_rx_t *r, fx_store_t *store) {
    memset(r, 0, sizeof *r);
    r->store = store;
}

/* -- NMEA: gnsslog.sentences' regex \$((G[A-Z])(GGA|RMC),([\x20-\x7e]*?))\*([0-9A-Fa-f]{2}) -------------- */
static int hexval(uint8_t c) {
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

/* A regex match at i: its end (past the checksum) and where the body ends ('*'), else 0. */
static int nmea_match(const uint8_t *b, int n, int i, int *star) {
    if (i + 7 > n || b[i] != '$' || b[i + 1] != 'G' || b[i + 2] < 'A' || b[i + 2] > 'Z') return 0;
    if (memcmp(b + i + 3, "GGA,", 4) && memcmp(b + i + 3, "RMC,", 4)) return 0;
    for (int j = i + 7; j < n; j++) {
        if (b[j] < 0x20 || b[j] > 0x7e) return 0;
        if (b[j] == '*' && j + 2 < n && hexval(b[j + 1]) >= 0 && hexval(b[j + 2]) >= 0) {
            *star = j;
            return j + 3;
        }
    }
    return 0;
}

/* fields split at ',', in place */
static int split(char *s, char **f, int cap) {
    int k = 0;
    f[k++] = s;
    for (char *p = s; *p && k < cap; p++)
        if (*p == ',') {
            *p = 0;
            f[k++] = p + 1;
        }
    return k;
}

/* Python's float() / int() on these fields, strictly: an optional sign, digits, at most one '.' */
static int parse_num(const char *s, int len, int allow_dot, double *v) {
    char tmp[32];
    if (len <= 0 || len >= (int)sizeof tmp) return 0;
    int digits = 0, dots = 0;
    for (int i = 0; i < len; i++) {
        char c = s[i];
        if (c >= '0' && c <= '9') digits++;
        else if (c == '.' && allow_dot) dots++;
        else if (!((c == '-' || c == '+') && i == 0)) return 0;
    }
    if (!digits || dots > 1) return 0;
    memcpy(tmp, s, (size_t)len);
    tmp[len] = 0;
    *v = strtod(tmp, NULL);
    return 1;
}

static void nmea(fx_rx_t *r, const uint8_t *b, int start, int star) {
    char s[128], *f[24];
    int len = star - (start + 7);                     /* the fields after "$GxKKK," */
    if (len < 0 || len >= (int)sizeof s) return;
    memcpy(s, b + start + 7, (size_t)len);
    s[len] = 0;
    int nf = split(s, f, 24);
    if (!memcmp(b + start + 3, "RMC", 3)) {
        double yy;
        if (nf > 8 && !strcmp(f[1], "A") && strlen(f[8]) == 6 && parse_num(f[8] + 4, 2, 0, &yy) && yy < 80)
            r->time_ok = 1;
        return;
    }
    if (nf < 6 || !f[5][0] || !strcmp(f[5], "0")) return;  /* _llh_from_gga: no fix */
    double d, m, lo_d, lo_m, h, sep = 0.0;
    if (nf < 9 || strlen(f[1]) < 2 || strlen(f[3]) < 3) return;
    if (!parse_num(f[1], 2, 0, &d) || !parse_num(f[1] + 2, (int)strlen(f[1]) - 2, 1, &m)) return;
    if (!parse_num(f[3], 3, 0, &lo_d) || !parse_num(f[3] + 3, (int)strlen(f[3]) - 3, 1, &lo_m)) return;
    if (!parse_num(f[8], (int)strlen(f[8]), 1, &h)) return;
    if (nf < 11) return;                               /* f[10] is read, IndexError -> None */
    if (f[10][0] && !parse_num(f[10], (int)strlen(f[10]), 1, &sep)) return;
    double lat = d + m / 60.0, lon = lo_d + lo_m / 60.0;
    if (!strcmp(f[2], "S")) lat = -lat;
    if (!strcmp(f[4], "W")) lon = -lon;
    r->llh[0] = lat;
    r->llh[1] = lon;
    r->llh[2] = h + sep;
    r->has_llh = 1;
}

/* -- RTCM ------------------------------------------------------------------------------------------------ */
static int frame_at(const uint8_t *b, int n, int i) {  /* gnsslog.iter_frames at i: the frame's end, else 0 */
    if (b[i] != 0xD3 || (b[i + 1] & 0xFC)) return 0;
    int ln = ((b[i + 1] & 3) << 8) | b[i + 2];
    int end = i + 6 + ln;
    if (end > n || ln < 2) return 0;
    int mt = (b[i + 3] << 4) | (b[i + 4] >> 4);
    if (mt < 1000 || mt > 1230) return 0;
    uint32_t crc = (uint32_t)b[end - 3] << 16 | (uint32_t)b[end - 2] << 8 | b[end - 1];
    return fx_crc24q(b + i, end - i - 3) == crc ? end : 0;
}

static void deliver(fx_rx_t *r, fx_epoch_fn fn, void *ctx) {
    if (r->cur_done) {
        r->cur_done = r->has_cur = 0;
        fn(ctx, &r->cur);
    }
}

static void flush(fx_rx_t *r) { r->cur_done = r->has_cur; }

static void rtcm(fx_rx_t *r, const uint8_t *fr, int len, fx_epoch_fn fn, void *ctx) {
    int mt = (fr[3] << 4) | (fr[4] >> 4);
    if (mt == 1019 || mt == 1042 || mt == 1046) {
        fx_eph_t e;
        if (fx_decode_eph(fr, len, &e) && r->store) fx_store_add(r->store, &e);
        return;
    }
    static fx_msm_t msm;                              /* one message at a time, for every decoder */
    fx_msm_t *m = &msm;
    if (!fx_decode_msm7(fr, len, m) || !r->time_ok) return;
    if (r->has_cur && !r->cur_done && r->cur.tow_ms != m->tow_ms) flush(r);
    deliver(r, fn, ctx);
    fx_epoch_t *c = &r->cur;
    if (!r->has_cur) {
        r->has_cur = 1;
        c->tow_ms = m->tow_ms;
        c->has_llh = r->has_llh;
        memcpy(c->llh, r->llh, sizeof c->llh);
        memset(c->sats, 0, sizeof c->sats);
        c->n = 0;
    }
    /* sats.update(m.sats): a satellite in this message replaces its earlier signals */
    int k = 0;
    for (int i = 0; i < c->n; i++)
        if (!(m->present[c->obs[i].slot / 64] >> (c->obs[i].slot % 64) & 1)) c->obs[k++] = c->obs[i];
    c->n = k;
    for (int i = 0; i < m->n && c->n < FX_MAXOBS; i++) c->obs[c->n++] = m->obs[i];
    for (int w = 0; w < 3; w++) c->sats[w] |= m->present[w];
    if (!m->multi) flush(r);
}

/* one scan of the buffer, as ReceiverDecoder.feed over self.buf + data */
static void scan(fx_rx_t *r, fx_epoch_fn fn, void *ctx) {
    const uint8_t *b = r->buf;
    int n = r->n, consumed = 0, regex_from = 0;
    for (int i = 0; i < n;) {
        int end = i < n - 6 ? frame_at(b, n, i) : 0, star = 0;
        if (end) {
            rtcm(r, b + i, end - i, fn, ctx);
            consumed = i = end;
            continue;
        }
        if (i >= regex_from && b[i] == '$') {
            int mend = nmea_match(b, n, i, &star);
            if (mend) {
                regex_from = mend;                        /* finditer resumes after a match, valid or not */
                uint8_t cs = 0;
                int dollar = 0;
                for (int j = i + 1; j < star; j++) cs ^= b[j], dollar |= b[j] == '$';
                if (!dollar && cs == (hexval(b[star + 1]) << 4 | hexval(b[star + 2]))) {
                    nmea(r, b, i, star);
                    consumed = i = mend;
                    continue;
                }
            }
        }
        i++;
    }
    int keep = n - consumed;
    if (keep > FXR_KEEP) keep = FXR_KEEP;
    memmove(r->buf, r->buf + n - keep, (size_t)keep);
    r->n = keep;
}

void fx_rx_feed(fx_rx_t *r, const uint8_t *data, int n, fx_epoch_fn fn, void *ctx) {
    while (n > 0) {
        int k = n < FXR_PIECE ? n : FXR_PIECE;
        memcpy(r->buf + r->n, data, (size_t)k);
        r->n += k;
        data += k;
        n -= k;
        scan(r, fn, ctx);
    }
    deliver(r, fn, ctx);
}

/* -- pairing --------------------------------------------------------------------------------------------- */
void fx_pair_init(fx_pair_t *p) {
    memset(p, 0, sizeof *p);
    p->max_age_ms = 5000;
}

static void drop(fx_pair_t *p, int role, int i) {
    for (int j = i + 1; j < p->n[role]; j++) p->pending[role][j - 1] = p->pending[role][j];
    p->n[role]--;
}

void fx_pair_add(fx_pair_t *p, int role, const fx_epoch_t *ep, fx_pair_fn fn, void *ctx) {
    int other = !role;
    if (ep->tow_ms > p->latest) p->latest = ep->tow_ms;
    int found = -1;
    for (int i = 0; i < p->n[other]; i++)
        if (p->pending[other][i].tow_ms == ep->tow_ms) found = i;
    if (found >= 0) {
        const fx_epoch_t *o = &p->pending[other][found];
        if (role == 0) fn(ctx, ep, o);
        else fn(ctx, o, ep);
        drop(p, other, found);
    } else if (p->latest - ep->tow_ms <= p->max_age_ms) {
        int i;
        for (i = 0; i < p->n[role]; i++)                   /* a dict: the same time replaces */
            if (p->pending[role][i].tow_ms == ep->tow_ms) break;
        if (i == p->n[role]) {
            if (p->n[role] == FXP_CAP) drop(p, role, 0);   /* full: the oldest waiting goes */
            i = p->n[role]++;
        }
        p->pending[role][i] = *ep;
    }
    for (int r = 0; r < 2; r++)
        for (int i = p->n[r] - 1; i >= 0; i--)
            if (p->latest - p->pending[r][i].tow_ms > p->max_age_ms) drop(p, r, i);
}
```

`firmware/fusion/fx_epoch.h`:

```c
/* compass.epochs in C: the lock monitor and form_dd (within-system double differences per frequency). */
#ifndef FX_EPOCH_H
#define FX_EPOCH_H

#include "fx_dd.h"
#include "fx_rx.h"

#define FX_LOCK_NONE 0xFFFF

typedef struct {
    uint16_t last[2][FX_NSLOT][FX_NCODE];       /* role, slot, code: the previous lock-time indicator */
} fx_locks_t;

typedef struct {                                /* the slipped set: (sat, code) bits */
    uint16_t code[FX_NSLOT];
} fx_slips_t;

void fx_locks_init(fx_locks_t *l);
/* LockMonitor.update: adds to slips each (sat, code) whose lock-time indicator went down */
void fx_locks_update(fx_locks_t *l, int role, const fx_epoch_t *ep, fx_slips_t *slips);

typedef struct {
    double elev_mask_deg, cn0_mask;
} fx_dd_cfg_t;

void fx_form_dd(const fx_epoch_t *base, const fx_epoch_t *rover, const fx_geom_t *geom, const fx_dd_cfg_t *cfg,
                const fx_slips_t *slips, fxd_t *out);

#endif
```

`firmware/fusion/fx_epoch.c`:

```c
/* compass.epochs in C. */
#include "fx_epoch.h"

#include <string.h>

void fx_locks_init(fx_locks_t *l) { memset(l, 0xFF, sizeof *l); }

void fx_locks_update(fx_locks_t *l, int role, const fx_epoch_t *ep, fx_slips_t *slips) {
    for (int i = 0; i < ep->n; i++) {
        const fx_obs_t *o = &ep->obs[i];
        uint16_t *prev = &l->last[role][o->slot][o->code];
        if (*prev != FX_LOCK_NONE && o->lock < *prev) slips->code[o->slot] |= (uint16_t)(1u << o->code);
        *prev = o->lock;
    }
}

static const fx_obs_t *find(const fx_epoch_t *ep, int slot, int code) {
    for (int i = 0; i < ep->n; i++)
        if (ep->obs[i].slot == slot && ep->obs[i].code == code) return &ep->obs[i];
    return NULL;
}

typedef struct {                                /* a group member: compass's (sat, code, sd, e, el) */
    uint8_t slot, code, g;                      /* g: its (system, frequency) group */
    double sd;
} member_t;

#define MAXG 8                                  /* (system, frequency) groups */

void fx_form_dd(const fx_epoch_t *base, const fx_epoch_t *rover, const fx_geom_t *geom, const fx_dd_cfg_t *cfg,
                const fx_slips_t *slips, fxd_t *out) {
#define LOS(slot) (&geom->los[geom->idx[slot]])
    static member_t mem[FX_MAXOBS];             /* every group's members, each group in insertion order */
    char gsys[MAXG];
    double gf[MAXG];
    int gn[MAXG], ng = 0, nm = 0;
    out->tow_ms = base->tow_ms;
    out->n = 0;
    /* sorted(base & rover & geom): the slot order is the name order */
    for (int slot = 0; slot < FX_NSLOT; slot++) {
        int w = slot / 64, bit = slot % 64;
        if (!(base->sats[w] >> bit & 1) || !(rover->sats[w] >> bit & 1) ||
            geom->idx[slot] == FX_NOLOS)
            continue;
        if (LOS(slot)->el_deg < cfg->elev_mask_deg) continue;
        double chosen_f[FX_NCODE];
        int nch = 0;
        for (int code = 0; code < FX_NCODE; code++) {
            const fx_obs_t *a = find(base, slot, code), *b = find(rover, slot, code);
            if (!a || !b || !a->has_cp || !b->has_cp || a->half || b->half) continue;
            if ((a->cnr < b->cnr ? a->cnr : b->cnr) / 16.0 < cfg->cn0_mask) continue;
            char band = fx_code_name[code][0];
            double f = band == '5' ? FX_L5_HZ : band == '2' ? 1561.098e6 : 1575.42e6;
            int dup = 0;
            for (int i = 0; i < nch; i++) dup |= chosen_f[i] == f;
            if (dup) continue;
            chosen_f[nch++] = f;
            char sys = fx_slot_sys(slot);
            int g;
            for (g = 0; g < ng; g++)
                if (gsys[g] == sys && gf[g] == f) break;
            if (g == ng) {
                if (ng == MAXG) continue;
                gsys[g] = sys, gf[g] = f, gn[g] = 0, ng++;
            }
            if (nm < FX_MAXOBS) {
                mem[nm++] = (member_t){(uint8_t)slot, (uint8_t)code, (uint8_t)g, b->cp - a->cp};
                gn[g]++;
            }
        }
    }
    for (int g = 0; g < ng; g++) {
        if (gn[g] < 2) continue;
        int any_clean = 0, ref = -1;
        for (int i = 0; i < nm; i++)
            if (mem[i].g == g) any_clean |= !(slips->code[mem[i].slot] >> mem[i].code & 1);
        for (int i = 0; i < nm; i++) {                    /* max elevation, the first of equals */
            const member_t *m = &mem[i];
            if (m->g != g || (any_clean && (slips->code[m->slot] >> m->code & 1))) continue;
            if (ref < 0 || LOS(m->slot)->el_deg > LOS(mem[ref].slot)->el_deg) ref = i;
        }
        const member_t *r = &mem[ref];
        int r_slip = slips->code[r->slot] >> r->code & 1;
        for (int i = 0; i < nm; i++) {
            const member_t *m = &mem[i];
            if (m->g != g || m->slot == r->slot || out->n == FXS_MAXDD) continue;
            int k = out->n++;
            out->sat[k] = (fx_sat_t){gsys[g], (uint8_t)fx_slot_prn(m->slot)};
            out->ref[k] = (fx_sat_t){gsys[g], (uint8_t)fx_slot_prn(r->slot)};
            out->freq[k] = gf[g];
            out->lam[k] = FX_C / gf[g];
            for (int j = 0; j < 3; j++) out->u[k][j] = -(LOS(m->slot)->u[j] - LOS(r->slot)->u[j]);
            out->phi[k] = m->sd - r->sd;
            out->el[k] = LOS(m->slot)->el_deg;
            out->slip[k] = (uint8_t)((slips->code[m->slot] >> m->code & 1) | r_slip);
        }
    }
}
#undef LOS
```

`firmware/fusion/fx_compass.h`:

```c
/* The unaided heading pipeline in C, from the receivers' raw bytes: compass.io.live's loop (decoders, pairing)
 * around compass.solver.Solver.step (lock monitor, position, geometry, form_dd, the state machine). */
#ifndef FX_COMPASS_H
#define FX_COMPASS_H

#include "fx_epoch.h"
#include "fx_solver.h"

typedef struct fx_compass fx_compass_t;
/* every Solution, with the epoch's double differences (dd NULL for "no-position") */
typedef void (*fx_solution_fn)(void *ctx, const fx_compass_t *c, const fxd_t *dd, const fx_solution_t *sol);

struct fx_compass {
    fx_rx_t rx[2];                       /* base, rover */
    fx_pair_t pair;
    fx_store_t store;
    fx_locks_t locks;
    fx_dd_cfg_t dd_cfg;
    int has_llh;
    double llh[3];
    fx_geom_t geom;
    fxd_t dd;
    fx_solution_t sol;
    fx_solver_t solver;
    fx_solution_fn on_solution;
    void *ctx;
};

void fx_compass_init(fx_compass_t *c, const fx_cfg_t *cfg, fx_solution_fn fn, void *ctx);
/* role 0 = base, 1 = rover */
void fx_compass_feed(fx_compass_t *c, int role, const uint8_t *data, int n);
/* Solver.step for one pair of epochs (fx_compass_feed calls it) */
void fx_compass_step(fx_compass_t *c, const fx_epoch_t *base, const fx_epoch_t *rover);

#endif
```

`firmware/fusion/fx_compass.c`:

```c
/* The unaided pipeline from raw bytes. */
#include "fx_compass.h"

#include <string.h>

void fx_compass_init(fx_compass_t *c, const fx_cfg_t *cfg, fx_solution_fn fn, void *ctx) {
    memset(c, 0, sizeof *c);
    fx_store_init(&c->store);
    fx_rx_init(&c->rx[0], &c->store);
    fx_rx_init(&c->rx[1], &c->store);
    fx_pair_init(&c->pair);
    fx_locks_init(&c->locks);
    c->dd_cfg = (fx_dd_cfg_t){10.0, 33.0};       /* Config.elev_mask_deg, cn0_mask */
    fx_solver_init(&c->solver, cfg);
    c->on_solution = fn;
    c->ctx = ctx;
}

void fx_compass_step(fx_compass_t *c, const fx_epoch_t *base, const fx_epoch_t *rover) {
    fx_slips_t slips;
    memset(&slips, 0, sizeof slips);
    fx_locks_update(&c->locks, 0, base, &slips);
    fx_locks_update(&c->locks, 1, rover, &slips);
    const fx_epoch_t *src = base->has_llh ? base : rover->has_llh ? rover : NULL;
    if (src) {
        memcpy(c->llh, src->llh, sizeof c->llh);
        c->has_llh = 1;
    }
    const fxd_t *dd = NULL;
    if (c->has_llh) {
        uint64_t want[3];
        for (int w = 0; w < 3; w++) want[w] = base->sats[w] & rover->sats[w];
        fx_geometry(&c->store, want, base->tow_ms, c->llh, &c->geom);
        fx_form_dd(base, rover, &c->geom, &c->dd_cfg, &slips, &c->dd);
        dd = &c->dd;
    }
    fx_solver_step(&c->solver, base->tow_ms, dd, &c->sol);
    if (c->on_solution) c->on_solution(c->ctx, c, dd, &c->sol);
}

static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    fx_compass_step((fx_compass_t *)ctx, base, rover);
}

typedef struct {
    fx_compass_t *c;
    int role;
} feed_ctx_t;

static void got_epoch(void *ctx, const fx_epoch_t *ep) {
    feed_ctx_t *f = ctx;
    fx_pair_add(&f->c->pair, f->role, ep, paired, f->c);
}

void fx_compass_feed(fx_compass_t *c, int role, const uint8_t *data, int n) {
    feed_ctx_t f = {c, role};
    fx_rx_feed(&c->rx[role], data, n, got_epoch, &f);
}
```

`scripts/test_firmware.sh` (added after the `test_solver` build line, and run last):

```bash
cc "${CFLAGS[@]}" -I"$F" -DVECTORS="\"$ROOT/tests/vectors\"" "$F/fx_search.c" "$F/fx_lsq.c" "$F/fx_track.c" \
   "$F/fx_solver.c" "$F/fx_rtcm.c" "$F/fx_orbit.c" "$F/fx_rx.c" "$F/fx_epoch.c" "$F/fx_compass.c" \
   "$ROOT/firmware/tests/test_rx.c" -lm -o "$OUT/test_rx"
```

and at the end:

```bash
"$OUT/test_rx"
```


---

### Task 2: Exact on the recorded datasets

**Files:**
- Modify: `tests/test_fx_solver.py` (`test_c_pipeline_from_raw_streams`)

- [ ] **Step 1: Add the test** (below).
- [ ] **Step 2: Run** `.venv/bin/python -m pytest tests/test_fx_solver.py -v -s -p no:asyncio`. Expected: 4 passed;
  the raw-stream test prints `727 epochs ... 0 epochs differ ... 0 Solutions differ` and `7194 epochs ... 0 epochs
  differ ... 0 Solutions differ`, and with the C's own search the share within the truth as in phase 2.
- [ ] **Step 3: Commit** ("Tests: the C pipeline from raw bytes against the Python on the recorded datasets").

`tests/test_fx_solver.py` (added):

```python
@pytest.mark.parametrize("name", ["2026-12-09_static-north_12min", "2026-12-11_snowbank-imu_2h"])
def test_c_pipeline_from_raw_streams(c_solver, name):
    """fx_compass from the raw RTCM bytes against compass's live path (ReceiverDecoder, Pairer, Solver.step):
    every epoch's double differences and Solution, with the Python's rankings replayed; then the C's own search
    scored against the truth."""
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"stream_{name}.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_solver_vectors.py"), "--dataset", str(ds), "--stream",
                    "--out", str(vec)], check=True)
    for args in ([str(vec)], ["--c-search", str(vec)]):
        r = subprocess.run([str(c_solver.parent / "test_rx"), *args], capture_output=True, text=True)
        print(r.stdout)
        assert r.returncode == 0, r.stdout + r.stderr
```


---

### Task 3: The pipeline on the Pico

**Files:**
- Create: `firmware/apps/search_bench/stream_case.h` (generated: `tools/make_solver_vectors.py --bench-stream-header`)
- Modify: `firmware/apps/search_bench/main.c` (`run_stream`), `firmware/CMakeLists.txt` (the pipeline's sources in
  `fx_fusion`; the synthetic streams embedded as byte arrays)

- [ ] **Step 1:** `.venv/bin/python tools/make_solver_vectors.py --bench-stream-header firmware/apps/search_bench/stream_case.h`
- [ ] **Step 2:** Add `run_stream()` (below) and the CMake lines (below); `scripts/build_firmware.sh`: no
  warnings. `arm-none-eabi-nm -S --size-sort build/firmware/search_bench.elf`: `comp` (pipeline + solver) about
  56 KB.
- [ ] **Step 3:** `scripts/flash_firmware.sh build/firmware/search_bench.uf2`, read the port: `stream: 40 epochs,
  states as Python 40 of 40`, heading diff below 1e-6; then `scripts/flash_firmware.sh` (the relay) back.
- [ ] **Step 4: Commit** ("Firmware: the pipeline from raw bytes on the Pico in search_bench").

`firmware/CMakeLists.txt` (the `fx_fusion` sources and the embedded streams):

```cmake
add_library(fx_fusion INTERFACE)
target_sources(fx_fusion INTERFACE ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_search.c ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_lsq.c
  ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_track.c ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_solver.c
  ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_rtcm.c ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_orbit.c
  ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_rx.c ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_epoch.c
  ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_compass.c)
target_include_directories(fx_fusion INTERFACE ${CMAKE_CURRENT_LIST_DIR}/fusion)
target_compile_definitions(fx_fusion INTERFACE FX_ON_PICO=1)

# The synthetic receiver pair (tests/vectors/stream_synth, tools/make_rtcm_synth.py) as byte arrays in flash.
set(SYNTH ${CMAKE_CURRENT_LIST_DIR}/../tests/vectors/stream_synth)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${SYNTH}/base.rtcm3 ${SYNTH}/rover.rtcm3)
set(stream_c "/* generated by firmware/CMakeLists.txt from tests/vectors/stream_synth */\n")
foreach(role base rover)
  file(READ ${SYNTH}/${role}.rtcm3 hex HEX)
  string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," bytes "${hex}")
  string(APPEND stream_c "const unsigned char stream_${role}[] = {${bytes}};\n")
endforeach()
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/stream_bytes.c "${stream_c}")

add_executable(search_bench apps/search_bench/main.c ${CMAKE_CURRENT_BINARY_DIR}/stream_bytes.c)
target_link_libraries(search_bench fx_fusion pico_stdlib)
pico_enable_stdio_usb(search_bench 1)
pico_enable_stdio_uart(search_bench 0)
pico_add_extra_outputs(search_bench)
```

`firmware/apps/search_bench/main.c`:

```c
/* Times fx_search on the Pico (the current epoch alone and a stack of five), the C solver over a synthetic 15-epoch
 * scenario (search, fix, track), and the whole pipeline from raw bytes (fx_compass) over the synthetic receiver
 * pair in tests/vectors/stream_synth (40 epochs), printed over USB serial every 2 s.
 * Flash build/firmware/search_bench.uf2 (scripts/flash_firmware.sh); read its USB serial port. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "pico/stdlib.h"

#include "bench_case.h"
#include "fx_compass.h"
#include "fx_search.h"
#include "fx_solver.h"
#include "solver_case.h"
#include "stream_case.h"

static fxs_cfg_t cfg;

static void run(const char *what, int n, int expected) {
    const fxs_epoch_t *stack[FXS_MAXSTACK];
    for (int i = 0; i < n; i++) stack[i] = &bench_epochs[BENCH_N - n + i];
    fxs_result_t r;
    uint32_t lo = UINT32_MAX, hi = 0;
    for (int k = 0; k < 5; k++) {
        uint64_t t0 = time_us_64();
        fxs_search(&cfg, stack, n, NULL, &r);
        uint32_t dt = (uint32_t)(time_us_64() - t0);
        if (dt < lo) lo = dt;
        if (dt > hi) hi = dt;
    }
    printf("%s: %lu..%lu us, status %d, cell %d (expected %d), ratio %.2f\n", what, (unsigned long)lo,
           (unsigned long)hi, (int)r.status, r.best, expected, r.ratio);
}

static fx_solver_t solver;

/* The scenario through a fresh solver: each step's time, state and heading against the Python's. */
static void run_solver(void) {
    fx_cfg_t c;
    fx_cfg_default(&c);
    fx_solver_init(&solver, &c);
    uint32_t worst[3] = {0, 0, 0}, total[3] = {0, 0, 0}, count[3] = {0, 0, 0};
    double max_dh = 0.0;
    int same = 0;
    for (int k = 0; k < SOLVER_BENCH_N; k++) {
        fx_solution_t sol;
        int before = solver.state;
        uint64_t t0 = time_us_64();
        fx_solver_step(&solver, solver_bench_dd[k].tow_ms, &solver_bench_dd[k], &sol);
        uint32_t dt = (uint32_t)(time_us_64() - t0);
        if (dt > worst[before]) worst[before] = dt;
        total[before] += dt;
        count[before]++;
        const char *names[3] = {"SEARCH", "TRACK", "HOLD"};
        same += !strcmp(names[sol.state], solver_bench_state[k]);
        if (sol.has_fix && !isnan(solver_bench_heading[k])) {
            double d = fabs(fmod(sol.heading_deg - solver_bench_heading[k] + 540.0, 360.0) - 180.0);
            if (d > max_dh) max_dh = d;
        }
    }
    printf("solver: %d epochs, states as Python %d, max heading diff %.6f deg\n", SOLVER_BENCH_N, same, max_dh);
    printf("  step from SEARCH: mean %lu us, worst %lu us (%lu steps); from TRACK: mean %lu us, worst %lu us "
           "(%lu steps)\n", (unsigned long)(count[0] ? total[0] / count[0] : 0), (unsigned long)worst[0],
           (unsigned long)count[0], (unsigned long)(count[1] ? total[1] / count[1] : 0), (unsigned long)worst[1],
           (unsigned long)count[1]);
}

/* -- the pipeline from raw bytes -------------------------------------------------------------------------- */
static fx_compass_t comp;
static struct {
    int k, same;
    double max_dh;
    uint32_t step_us, step_max[3], step_sum[3], step_n[3], geom_us;
} sr;

static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    (void)ctx;
    int before = comp.solver.state;
    uint64_t t0 = time_us_64();
    fx_compass_step(&comp, base, rover);
    uint32_t dt = (uint32_t)(time_us_64() - t0);
    sr.step_us += dt;
    if (dt > sr.step_max[before]) sr.step_max[before] = dt;
    sr.step_sum[before] += dt;
    sr.step_n[before]++;
    if (sr.k < STREAM_EPOCHS) {
        const char *names[3] = {"SEARCH", "TRACK", "HOLD"};
        sr.same += !strcmp(names[comp.sol.state], stream_state[sr.k]);
        if (comp.sol.has_fix && !isnan(stream_heading[sr.k])) {
            double d = fabs(fmod(comp.sol.heading_deg - stream_heading[sr.k] + 540.0, 360.0) - 180.0);
            if (d > sr.max_dh) sr.max_dh = d;
        }
    }
    sr.k++;
    if (comp.has_llh) {                                /* geometry alone, again: */
        uint64_t g0 = time_us_64();
        uint64_t want[3];
        for (int w = 0; w < 3; w++) want[w] = base->sats[w] & rover->sats[w];
        fx_geometry(&comp.store, want, base->tow_ms, comp.llh, &comp.geom);
        sr.geom_us += (uint32_t)(time_us_64() - g0);
    }
}

static void got_epoch(void *ctx, const fx_epoch_t *ep) { fx_pair_add(&comp.pair, (int)(intptr_t)ctx, ep, paired, NULL); }

static void run_stream(void) {
    fx_cfg_t c;
    fx_cfg_default(&c);
    fx_compass_init(&comp, &c, NULL, NULL);
    memset(&sr, 0, sizeof sr);
    uint32_t total = 0;
    for (int i = 0; i < STREAM_FEEDS; i++) {
        int role = stream_feed[i][0];
        const unsigned char *bytes = role ? stream_rover : stream_base;
        uint64_t t0 = time_us_64();
        fx_rx_feed(&comp.rx[role], bytes + stream_feed[i][1], (int)(stream_feed[i][2] - stream_feed[i][1]),
                   got_epoch, (void *)(intptr_t)role);
        total += (uint32_t)(time_us_64() - t0);
    }
    uint32_t decode = total - sr.step_us - sr.geom_us;   /* bytes -> epochs, pairing */
    printf("stream: %d epochs, states as Python %d of %d, max heading diff %.6f deg\n", sr.k, sr.same, STREAM_EPOCHS,
           sr.max_dh);
    printf("  per epoch: decode %lu us, geometry %lu us; step (locks, geometry, double differences, solver) from "
           "SEARCH mean %lu worst %lu us, from TRACK mean %lu worst %lu us\n",
           (unsigned long)(decode / (sr.k ? sr.k : 1)), (unsigned long)(sr.geom_us / (sr.k ? sr.k : 1)),
           (unsigned long)(sr.step_n[0] ? sr.step_sum[0] / sr.step_n[0] : 0), (unsigned long)sr.step_max[0],
           (unsigned long)(sr.step_n[1] ? sr.step_sum[1] / sr.step_n[1] : 0), (unsigned long)sr.step_max[1]);
}

int main(void) {
    stdio_init_all();
    fxs_init(&cfg, 0.893, 6, 10.0);
    for (;;) {
        sleep_ms(2000);
        printf("fx_search bench: %lu Hz, %d rows per epoch\n", (unsigned long)clock_get_hz(clk_sys),
               bench_epochs[BENCH_N - 1].n);
        run("1 epoch", 1, BENCH_BEST1);
        run("5 epochs", BENCH_N, BENCH_BEST5);
        run_solver();
        run_stream();
    }
}
```


---

### Task 4: Record the results

- [ ] Spec "Phase 3 results", README (the new tests), commit ("Pico pipeline: measured (phase 3)").
