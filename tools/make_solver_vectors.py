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
