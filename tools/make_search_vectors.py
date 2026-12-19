#!/usr/bin/env python3
"""Test vectors for the C search (firmware/fusion/fx_search.c): the double differences each search sees and the
Python's ranking (compass.search.rank). Default: synthetic cases into tests/vectors/search_cases.csv
(deterministic; commit it). --dataset replays a recording and captures every search the solver makes; that sky
gives away the recording location, so the output must be under build/ (never committed). --bench-header writes
the synthetic stack the Pico benchmark (firmware/apps/search_bench) runs."""
import argparse, math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import synth  # noqa: E402
from compass import io, search, solver  # noqa: E402
from compass.fusion import aid  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.epochs import form_dd  # noqa: E402
from compass.orbits import EphStore  # noqa: E402

CFG = Config()
GRID = search.Grid(CFG)
OK, COUNT, WINDOW = 0, 1, 2


TIE = 1.05        # an epoch's ratio within 5% of the limit is a coin toss (to float rounding as much as to F bits)
TIE_CELL = 1.01   # ... and so are stacked cells within 1% of the stack's minimum


def fragile(surfs, window) -> bool:
    """Whether the stacking decision in rank() (search.stack_agrees) hangs on a near-tie: taking another stacked
    cell within TIE_CELL of the best, or moving the limit by TIE either way, decides it the other way."""
    if len(surfs) < 2:
        return False
    m = search.window_mask(GRID, window) if window is not None else np.ones(len(GRID.B), bool)
    ss = [np.where(m, s, np.inf) for s in surfs]
    mean = np.mean(ss, axis=0)
    cands = np.flatnonzero(mean <= TIE_CELL * mean.min())[:50]
    lim = CFG.stack_agree_ratio ** 2
    mins = [max(float(s.min()), 1e-12) for s in ss]
    decisions = {all(float(s[c]) <= lm * mn for s, mn in zip(ss, mins)) for c in cands for lm in (lim / TIE, lim * TIE)}
    return len(decisions) > 1


class _Rotation:
    """Stands in for the filter behind compass.fusion.aid.StackAid: relative_world returns a given (M, u1)."""
    state = "off"

    def __init__(self, M, u1):
        self.M, self.u1 = np.asarray(M, float), np.asarray(u1, float)

    def abs_time(self, tow_ms):
        return tow_ms / 1000.0

    def relative_world(self, t0, t1):
        return self.M, self.u1


def rotated_grid(M, u1):
    """The grid's candidates turned as StackAid.rotate turns them for an older epoch."""
    a = aid.StackAid(_Rotation(M, u1))
    a.ready = lambda: True
    return a.rotate(0, 0, GRID.B)


def expected(dds, window, rots=None):
    """(status, ia, it, ratio, fragile) as compass.search.rank decides; rots[k]: (M, u1) or None per epoch."""
    if len(dds[-1]) < CFG.min_dd:
        return COUNT, -1, -1, 0.0, 0
    rots = rots or [None] * len(dds)
    surfs = [search.surface(d, GRID) if r is None else search.surface_b(d, rotated_grid(*r))
             for d, r in zip(dds, rots)]
    r = search.rank(surfs, CFG, GRID, window)
    if r is None:
        return WINDOW, -1, -1, 0.0, 0
    return OK, r.i1[0], r.i1[1], r.ratio, int(fragile(surfs, window))


class Writer:
    def __init__(self, f):
        self.f, self.ids, self.keep = f, {}, []   # keep: written DDSets stay alive, so id() is never reused

    def epoch(self, dd) -> int:
        k = self.ids.get(id(dd))
        if k is not None:
            return k
        k = self.ids[id(dd)] = len(self.ids)
        self.keep.append(dd)
        self.f.write(f"epoch,{k},{len(dd)}\n")
        g = dd.u / dd.lam[:, None]
        for i in range(len(dd)):
            self.f.write("row,%.9g,%.9g,%.9g,%.17g\n" % (*g[i], dd.phi[i] - math.floor(dd.phi[i])))
        return k

    def case(self, dds, window=None, rots=None):
        ids = [self.epoch(d) for d in dds]
        for k, r in enumerate(rots or []):
            if r is not None:
                self.f.write("rot,%d," % k + ",".join("%.17g" % x for x in (*np.ravel(r[0]), *r[1])) + "\n")
        status, ia, it, ratio, frag = expected(dds, window, rots)
        w = (1, *window) if window is not None else (0, 0.0, 0.0, 0.0, 0.0)
        self.f.write("case,%d,%d,%d,%.17g,%d,%d,%.17g,%.17g,%.17g,%.17g,%d,%s\n"
                     % (status, ia, it, ratio, frag, *w, len(ids), ",".join(map(str, ids))))


def synth_stack(az, tilt, noise, seed, n=1, n_per_sys=6, az_step=0.0, systems="GEC"):
    sk = {k: v for k, v in synth.sky(n_per_sys, seed).items() if k[0] in systems}
    out = []
    for k in range(n):
        b = CFG.baseline_m * synth.unit(az + k * az_step, tilt)
        eb, er, g = synth.epochs(b, sk, 1000 * (k + 1), noise, seed + k)
        out.append(form_dd(eb, er, g, CFG))
    return out


def _rz(a_deg):
    """Rotation about NED down by a_deg (an azimuth turn)."""
    c, s = math.cos(math.radians(a_deg)), math.sin(math.radians(a_deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rx(a_deg):
    c, s = math.cos(math.radians(a_deg)), math.sin(math.radians(a_deg))
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotated_stack(az, tilt, turn, heel, noise, seed, n=5, n_per_sys=5, heading_err=0.0):
    """A boat turning `turn` deg and rolling by up to `heel` deg per epoch: n epochs whose true baselines are
    W_k b_now (NED), with the rotations (W_k, u1) the gyro would give; u1 is the filter's baseline now, off by
    heading_err in azimuth (the rotation must not depend on it)."""
    sk = synth.sky(n_per_sys, seed)
    b_now = synth.unit(az, tilt)
    ned = np.array([b_now[1], b_now[0], -b_now[2]])
    u1 = _rz(heading_err) @ ned
    dds, rots = [], []
    for k in range(n):
        back = n - 1 - k
        W = _rz(-turn * back) @ _rx(heel * math.sin(1.3 * back))
        bk = W @ ned
        b_enu = CFG.baseline_m * np.array([bk[1], bk[0], -bk[2]])
        eb, er, g = synth.epochs(b_enu, sk, 1000 * (k + 1), noise, seed + k)
        dds.append(form_dd(eb, er, g, CFG))
        rots.append(None if back == 0 else (W, u1))
    return dds, rots


def synthetic(w):
    for az, tilt in [(352.7, -6.0), (180.0, 0.0), (91.3, 20.0), (1.25, 44.0), (237.4, -38.0)]:
        for noise in (0.0, 0.03, 0.08):
            w.case(synth_stack(az, tilt, noise, seed=int(az)))
    for seed in range(6):                                          # stacks of 5, fewer satellites
        w.case(synth_stack(40.0 * seed + 7.0, 5.0, 0.08, seed, n=5, n_per_sys=4))
    w.case(synth_stack(10.0, 0.0, 0.03, 3, n=5, az_step=15.0))       # turning: spread > 10 deg, last epoch only
    dd = synth_stack(123.4, 3.0, 0.05, 7)
    w.case(dd, (123.4, 3.0, 3.0, 6.0))                               # window around the truth
    w.case(dd, (213.4, 3.0, 3.0, 6.0))                               # window elsewhere: its own best
    w.case(dd, (1.25, 0.0, 0.5, 6.0))                                # no grid azimuth inside: WINDOW
    w.case(synth_stack(50.0, 0.0, 0.0, 1, n_per_sys=3, systems="G"))  # 4 rows: COUNT
    # gyro-rotated stacks: turning and rolling between epochs, the filter's heading right or 8 deg off
    for k, (az, tilt, turn, heel, err) in enumerate([(10.0, 0.0, 15.0, 0.0, 0.0), (200.0, 5.0, -8.0, 6.0, 0.0),
                                                     (77.0, -10.0, 4.0, 10.0, 8.0), (300.0, 20.0, 12.0, 3.0, -8.0)]):
        dds, rots = rotated_stack(az, tilt, turn, heel, 0.06, 20 + k, heading_err=err)
        w.case(dds, None, rots)
    dds, rots = rotated_stack(140.0, 2.0, 6.0, 4.0, 0.06, 30)
    w.case(dds, (140.0, 2.0, 3.0, 6.0), rots)                         # rotated and windowed


def dataset(w, path, max_epochs=None):
    orig = solver.search

    def capture(stack, cfg, grid, window=None):
        w.case([d for d, _ in stack], window)
        return orig(stack, cfg, grid, window)

    solver.search = capture
    try:
        store = EphStore()
        s = solver.Solver(CFG, store)
        for k, (b, r) in enumerate(io.replay(path, store)):
            if max_epochs is not None and k >= max_epochs:
                break
            s.step(b, r)
    finally:
        solver.search = orig


def bench_header(path):
    dds = synth_stack(352.7, -6.0, 0.03, 5, n=5)
    out = ["/* Generated by tools/make_search_vectors.py --bench-header: a synthetic stack (no real location). */",
           "#pragma once", '#include "fx_search.h"', f"#define BENCH_N {len(dds)}"]
    for n in (1, len(dds)):
        st, ia, it, _, _ = expected(dds[-n:], None)
        assert st == OK
        out.append(f"#define BENCH_BEST{n} {ia * len(GRID.tilt) + it}")
    out.append("static const fxs_epoch_t bench_epochs[BENCH_N] = {")
    for dd in dds:
        g = dd.u / dd.lam[:, None]
        rows = ", ".join("{%.9gf, %.9gf, %.9gf}" % tuple(x) for x in g)
        phis = ", ".join("%.17g" % (p - math.floor(p)) for p in dd.phi)
        out.append(f"    {{.n = {len(dd)}, .g = {{{rows}}}, .phi = {{{phis}}}}},")
    out.append("};")
    pathlib.Path(path).write_text("\n".join(out) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dataset", type=pathlib.Path, help="replay this dataset directory")
    ap.add_argument("--out", type=pathlib.Path, help="output file (with --dataset: under build/)")
    ap.add_argument("--max-epochs", type=int)
    ap.add_argument("--bench-header", type=pathlib.Path, help="write the Pico benchmark's stack here instead")
    a = ap.parse_args()
    if a.bench_header:
        bench_header(a.bench_header)
        return
    out = (a.out or ROOT / "tests/vectors/search_cases.csv").resolve()
    if a.dataset and (ROOT / "build").resolve() not in out.parents:
        ap.error("--dataset vectors reveal the recording location: --out must be under build/")
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w") as f:
        f.write("# generated by tools/make_search_vectors.py\n")
        w = Writer(f)
        if a.dataset:
            dataset(w, a.dataset, a.max_epochs)
        else:
            synthetic(w)


if __name__ == "__main__":
    main()
