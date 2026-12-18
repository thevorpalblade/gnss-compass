#!/usr/bin/env python3
"""Test vectors for the C solver (firmware/fusion/fx_lsq.c, fx_track.c, fx_solver.c).

Default: synthetic vectors into tests/vectors/ (deterministic; commit them): lsq_cases.csv (compass.lsq),
solver_cases.csv (compass.solver scenarios: search, fix, track, slips, reference change, hold, timeout) and
stream_synth.csv with its raw streams in stream_synth/ (tools/make_rtcm_synth.py, fed as --stream does). With
--dataset, a recording is replayed through compass.solver.Solver and every epoch is captured; that sky gives away
the recording location, so the output must be under build/ (never committed).

solver file, one record per line ('#' lines are comments):
  scenario,<name>                       a fresh solver with the default Config
  aided                                 the scenario's epochs are given an aid (its answers follow as pred/rot)
  unaided                               after an epoch line in an aided scenario: this epoch had none (Fusion.aid
                                        is None until the filter starts)
  cfg,<field>,<value>                   a Config override (before the scenario's first epoch)
  epoch,<tow_ms>,<n>                    n = -1: no receiver position (step gets no double differences)
  row,<sat>,<ref>,<freq>,<lam>,<uE>,<uN>,<uU>,<phi>,<el>,<slip>
  pred,<bE>,<bN>,<bU>,<az>,<tilt>,<sig az>,<sig tilt>,<usable>   aided epochs: what the aid predicted (pred,none
                                        for None); the solver asks once per epoch with a position
  rot,<from ms>,<to ms>,<M 9 values>,<u1 3 values>   every rotation the aid applied, in order (rot,<from>,<to>,none
                                        when not ready); M and u1 as StackAid.rotate uses them (NED)
  rank,<n epochs>,<status>,<ia>,<it>,<ratio>,<windowed>,<n rotated>   the Python ranking of each search the epoch
                                        made, in order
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
from compass import io, search as search_mod, solver as solver_mod  # noqa: E402
from compass.fusion import aid as aid_mod  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.lsq import solve_baseline  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.receiver import ReceiverDecoder  # noqa: E402


def f17(x):
    return "none" if x is None else "%.17g" % x


class RecAid:
    """Wraps a compass.fusion.aid.StackAid: records what predict() returns and the rotation behind every rotate()."""

    def __init__(self, inner, events):
        self.a, self.ev = inner, events

    def predict(self, tow_ms):
        p = self.a.predict(tow_ms)
        self.ev.append(("pred", p))
        return p

    def rotate(self, tow_from_ms, tow_to_ms, B_enu):
        r = None
        if self.a.ready():
            f = self.a.f
            r = f.relative_world(f.abs_time(tow_from_ms), f.abs_time(tow_to_ms))
        self.ev.append(("rot", tow_from_ms, tow_to_ms, r))
        return self.a.rotate(tow_from_ms, tow_to_ms, B_enu)


def rank_of(stack, window):
    """(status, ia, it, ratio) as compass.search.search ranks the surfaces it is given (rotated ones included)."""
    if len(stack[-1][0]) < msv.CFG.min_dd:
        return msv.COUNT, -1, -1, 0.0
    r = search_mod.rank([s for _, s in stack], msv.CFG, msv.GRID, window)
    if r is None:
        return msv.WINDOW, -1, -1, 0.0
    return msv.OK, r.i1[0], r.i1[1], r.ratio


class Capture:
    """Wraps the solver's form_dd, search and surface_b to record each epoch's double differences, the aid's
    answers and the rankings."""

    def __init__(self, f):
        self.f, self.dd, self.ranks, self.events, self.rotated = f, None, [], [], []
        self.aided = False
        self.orig = solver_mod.form_dd, solver_mod.search, solver_mod.surface_b

    def __enter__(self):
        orig_form, orig_search, orig_surface_b = self.orig

        def form(*a, **k):
            self.dd = orig_form(*a, **k)
            return self.dd

        def surface_b(*a, **k):
            s = orig_surface_b(*a, **k)
            self.rotated.append(s)
            return s

        def search(stack, cfg, grid, window=None):
            n_rot = sum(any(s is x for x in self.rotated) for _, s in stack)
            self.ranks.append((len(stack), *rank_of(stack, window), int(window is not None), n_rot))
            return orig_search(stack, cfg, grid, window)

        solver_mod.form_dd, solver_mod.search, solver_mod.surface_b = form, search, surface_b
        return self

    def __exit__(self, *exc):
        solver_mod.form_dd, solver_mod.search, solver_mod.surface_b = self.orig

    def step(self, s, base, rover, geom=None, aid=None):
        self.dd, self.ranks, self.events, self.rotated = None, [], [], []
        sol = s.step(base, rover, geom, aid=None if aid is None else RecAid(aid, self.events))
        w, dd = self.f.write, self.dd
        w(f"epoch,{base.tow_ms},{-1 if dd is None else len(dd)}\n")
        if aid is None and self.aided:
            w("unaided\n")
        for k in range(0 if dd is None else len(dd)):
            w("row,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d\n" % (dd.sat[k], dd.ref[k], f17(dd.freq[k]), f17(dd.lam[k]),
                                                      *(f17(x) for x in dd.u[k]), f17(dd.phi[k]), f17(dd.el[k]),
                                                      int(dd.slip[k])))
        for ev in self.events:
            if ev[0] == "pred":
                p = ev[1]
                w("pred,none\n" if p is None else "pred,%s,%d\n" % (",".join(f17(x) for x in (
                    *p.b_enu, p.az_deg, p.tilt_deg, p.sig_az_deg, p.sig_tilt_deg)), int(p.usable)))
            else:
                _, t0, t1, r = ev
                w(f"rot,{t0},{t1},none\n" if r is None else
                  f"rot,{t0},{t1}," + ",".join(f17(x) for x in (*np.ravel(r[0]), *r[1])) + "\n")
        for n, status, ia, it, ratio, win, n_rot in self.ranks:
            w(f"rank,{n},{status},{ia},{it},{f17(ratio)},{win},{n_rot}\n")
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


# -- aided scenarios: the aid stands on the true motion -----------------------------------------------------------
def _rz(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


class TruthFilter:
    """Stands in for compass.fusion.filter.AttitudeFilter behind StackAid: the boat yaws yaw(t) and pitches pitch(t)
    (deg) about a baseline along body x; the filter's heading is off by err deg with sigma sig deg, and the gyro bias
    is known (ready) or not."""
    state = "heading"

    def __init__(self, yaw, pitch):
        self.yaw, self.pitch = yaw, pitch
        self.err, self.sig, self.is_ready, self.t = 0.0, 0.5, True, 0.0

    def R(self, t):
        return _rz(self.yaw(t)) @ _ry(self.pitch(t))

    def abs_time(self, tow_ms):
        return tow_ms / 1000.0

    def predict_baseline(self, t):
        return _rz(self.err) @ self.R(t)[:, 0], math.radians(self.sig), math.radians(self.sig)

    def relative_world(self, t0, t1):
        return self.R(t0) @ self.R(t1).T, _rz(self.err) @ self.R(t1)[:, 0]

    def bias_sigma(self):
        return np.full(3, 0.0 if self.is_ready else 1.0)


def aided_scenario(cap, name, n, yaw, pitch, noise, seed, n_per_sys=6, per_step=None, extra=None, **cfg):
    cap.f.write(f"scenario,{name}\naided\n")
    for k, v in cfg.items():
        cap.f.write(f"cfg,{k},{v}\n")
    filt = TruthFilter(yaw, pitch)
    aid = aid_mod.StackAid(filt)
    s = solver_mod.Solver(Config(**cfg))
    sk = synth.sky(n_per_sys, seed)
    for k in range(n):
        t = k + 1.0
        filt.t = aid.confirmed_t = t
        if per_step:
            per_step(k, filt)
        ned = filt.R(t)[:, 0]
        b = 0.893 * np.array([ned[1], ned[0], -ned[2]])
        base, rover, geom = synth.epochs(b, sk, 1000 * (k + 1), noise(k) if callable(noise) else noise, seed + k,
                                         extra_cycles=extra(k) if extra else None)
        cap.step(s, base, rover, geom, aid=aid)


def aided_cases(cap):
    def setter(**kw):
        def f(k, filt):
            for key, v in kw.items():
                setattr(filt, key, v(k) if callable(v) else v)
        return f

    # 12 deg/s with pitching: rotated stacking and agreement, aided window fixes, confirmation, many slips
    aided_scenario(cap, "aided-turning", 14, lambda t: 30.0 + 12.0 * t, lambda t: 6.0 * math.sin(t), 0.07, 40,
                   n_per_sys=4)
    # too noisy for the full-sphere search until k = 14: aided epochs, then an unaided fix
    aided_scenario(cap, "aided-window", 22, lambda t: 140.0, lambda t: 2.0, lambda k: 0.11 if k < 14 else 0.02, 41,
                   n_per_sys=4)
    # a usable prediction 25 deg off: a weak unaided fix far from it is refused ("gyro")
    aided_scenario(cap, "aided-gyro-refusal", 14, lambda t: 250.0, lambda t: -3.0, 0.085, 42, n_per_sys=4,
                   per_step=setter(err=25.0))
    # a strong unaided fix 30 deg from the prediction: fixed with "aid-disagree", then "aid-mismatch" while tracking
    aided_scenario(cap, "aided-disagree", 6, lambda t: 60.0, lambda t: 0.0, 0.01, 43, per_step=setter(err=30.0))
    # tracking with the prediction: an unflagged one-cycle slip from k = 10, a 40 deg wrong prediction from k = 18
    gv = sorted(s for s in synth.sky(6, 44) if s[0] == "G")[2]
    aided_scenario(cap, "aided-track", 22, lambda t: 200.0 + 2.0 * t, lambda t: 4.0 * math.sin(0.7 * t), 0.01, 44,
                   per_step=setter(err=lambda k: 40.0 if k >= 18 else 0.0),
                   extra=lambda k: {(gv, "1C"): 1} if k >= 10 else None)
    # the gyro bias not known until k = 6: no rotations (rot,none), stacked as unaided
    aided_scenario(cap, "aided-not-ready", 12, lambda t: 300.0 + 4.0 * t, lambda t: 0.0, 0.06, 45, n_per_sys=4,
                   per_step=setter(is_ready=lambda k: k >= 6))
    # an aided fix the unaided search never confirms: dropped after aid_confirm_s
    aided_scenario(cap, "aided-confirm-timeout", 34, lambda t: 300.0 + 4.0 * t, lambda t: 0.0, 0.09, 45,
                   n_per_sys=4, aid_confirm_s=3)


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
        aided_cases(cap)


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


LATE_S = 0.3    # the IMU runs this far ahead of each epoch, as fixes reach the filter late (make_fusion_vectors.py)


def dataset(f, path, max_epochs=None, aided=False):
    """aided: the recording's IMU drives compass.fusion.Fusion, whose aid the solver gets (needs imu.bin)."""
    store = EphStore()
    cap = Capture(f)
    t0 = None
    fu = samples = None
    if aided:
        from compass.fusion.fusion import Fusion
        from compass.fusion.imu_stream import ImuStream
        meta = json.loads((pathlib.Path(path) / "meta.json").read_text())
        samples = ImuStream().feed((pathlib.Path(path) / "imu.bin").read_bytes())
        fu = Fusion(meta["rover_side"], meta.get("heading_offset_deg", 0.0))
        week0 = math.floor(samples[0].t / 604800.0) * 604800.0
        cap.aided = True
    i = 0
    with cap:
        f.write("scenario,dataset\n" + ("aided\n" if aided else ""))
        s = solver_mod.Solver(Config(), store)
        for k, (b, r) in enumerate(io.replay(path, store)):
            if max_epochs is not None and k >= max_epochs:
                break
            t0 = b.tow_ms if t0 is None else t0
            if not aided:
                cap.step(s, b, r)
                continue
            while i < len(samples) and samples[i].t <= week0 + b.tow_ms / 1000.0 + LATE_S:
                fu.filter.step(samples[i])
                i += 1
            fu.on_solution(cap.step(s, b, r, aid=fu.aid))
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
    ap.add_argument("--aided", action="store_true", help="with --dataset: the solver gets the gyro aid (imu.bin)")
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
            if a.stream:
                stream(f, a.dataset, a.max_epochs)
            else:
                dataset(f, a.dataset, a.max_epochs, a.aided)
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
