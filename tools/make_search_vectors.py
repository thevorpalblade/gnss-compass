#!/usr/bin/env python3
"""Test vectors for the C search (firmware/fusion/fx_search.c): the double differences each search sees and the
Python's ranking (compass.search.rank). Default: synthetic cases into tests/vectors/search_cases.csv
(deterministic; commit it). --dataset replays a recording and captures every search the solver makes; that sky
gives away the recording location, so the output must be under build/ (never committed). --bench-header writes
the synthetic stack the Pico benchmark (firmware/apps/search_bench) runs."""
import argparse, itertools, math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import synth  # noqa: E402
from compass import geo, io, search, solver  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.epochs import form_dd  # noqa: E402
from compass.orbits import EphStore  # noqa: E402

CFG = Config()
GRID = search.Grid(CFG)
OK, COUNT, WINDOW = 0, 1, 2


TIE = 1.05     # per-epoch minima within 5% of each other are a coin toss (to float rounding as much as to F bits)


def fragile(surfs, window) -> bool:
    """Whether the stack-spread decision in rank() hangs on a near-tie: some choice of each epoch's best azimuth,
    among azimuths whose best cell is within TIE of that epoch's minimum, decides it the other way."""
    if len(surfs) < 2:
        return False
    m = search.window_mask(GRID, window) if window is not None else np.ones(len(GRID.B), bool)
    opts = []
    for s in surfs:
        per_az = np.where(m, s, np.inf).reshape(GRID.shape).min(axis=1)
        opts.append(GRID.az[per_az <= TIE * per_az.min()])
    spreads = {geo.circ_spread(c) > CFG.stack_spread_deg for c in itertools.islice(itertools.product(*opts), 20000)}
    return len(spreads) > 1


def expected(dds, window):
    """(status, ia, it, ratio, fragile) as compass.search.rank decides."""
    if len(dds[-1]) < CFG.min_dd:
        return COUNT, -1, -1, 0.0, 0
    surfs = [search.surface(d, GRID) for d in dds]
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

    def case(self, dds, window=None):
        ids = [self.epoch(d) for d in dds]
        status, ia, it, ratio, frag = expected(dds, window)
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
