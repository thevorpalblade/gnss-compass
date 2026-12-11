"""Gyro-aided search (phase 4): the predicted window, double-difference screening, the per-epoch slip check,
confirmation by the unaided search, and the guards against a wrong prediction."""
import math
from dataclasses import replace

import numpy as np

from compass import geo
from compass.config import Config
from compass.epochs import form_dd
from compass.fusion import aid as gyro
from compass.fusion.fusion import Fusion
from compass.fusion.rot import baseline_body
from compass.search import Grid, search, surface
from compass.solver import Solution, Solver
from compass.track import Tracker
from tests import fusion_sim as fs, synth

BB = baseline_body("starboard")
YAW0 = 30.0                       # bow heading; the starboard baseline points to 120 deg
B_TRUE = np.array([math.sin(math.radians(120.0)), math.cos(math.radians(120.0)), 0.0])


def headed_fusion(error_deg=0.0, seconds=60):
    """A still boat and a Fusion whose filter took its heading from 4 fixes error_deg off the truth.
    Returns (fusion, times, rotations, IMU samples, index of the first sample after those fixes)."""
    t, R = fs.motion(seconds, yaw0=YAW0)
    S = fs.imu(t, R, noise=math.radians(0.01))
    fu = Fusion("starboard")
    k0, nxt, n = None, 5.0, 0
    for k, smp in enumerate(S):
        fu.filter.step(smp)
        if t[k] >= nxt - 1e-9 and n < 4:
            nxt += 1.0
            n += 1
            fu.on_solution(Solution(fs.tow_ms(t[k]), "TRACK", 0.0, 0.0, 0.2, 0.3,
                                    list(fs.fix(R[k], BB, seed=k, error_deg=error_deg)), 0.0, 10))
            if n == 4:
                k0 = k + 1
                break
    return fu, t, R, S, k0


def prediction(az=120.0, tilt=0.0, sig=0.3, usable=True):
    b = np.array([math.sin(math.radians(az)) * math.cos(math.radians(tilt)),
                  math.cos(math.radians(az)) * math.cos(math.radians(tilt)), math.sin(math.radians(tilt))])
    return gyro.Prediction(b, az, tilt, sig, sig, usable)


def dd_for(sky, extra=None, noise=0.01, seed=0, b=B_TRUE):
    base, rover, geom = synth.epochs(b * 0.893, sky, 100000, noise_cyc=noise, seed=seed, extra_cycles=extra)
    return form_dd(base, rover, geom, Config(), set())


# -- the prediction and the screening ------------------------------------------------------------------
def test_prediction_is_the_filters_baseline_and_expires():
    fu, t, R, S, k0 = headed_fusion()
    p = fu.stack_aid.predict(fs.tow_ms(t[k0 - 1]))
    assert p is not None and p.usable
    assert geo.angdiff(p.az_deg, 120.0) < 1.0 and abs(p.tilt_deg) < 1.0
    assert p.sig_az_deg < 1.0
    fu.stack_aid.confirmed_t -= 61.0                       # last confirmed fix over aid_max_s ago
    assert not fu.stack_aid.predict(fs.tow_ms(t[k0 - 1])).usable
    assert Fusion("starboard").stack_aid.predict(fs.tow_ms(1.0)) is None     # no heading, no prediction


def test_screening_drops_a_half_cycle_and_refuses_a_wrong_prediction():
    sky = synth.sky(6, seed=1)
    dd = dd_for(sky, extra={("G07", "1C"): 0.5})
    kept = gyro.screen_dd(dd, prediction(), Config())
    assert kept is not None and len(kept) < len(dd)
    assert ("G07", 1575.42e6) not in set(zip(kept.sat, kept.freq))      # the slipped L1 row
    assert gyro.screen_dd(dd, prediction(az=150.0), Config()) is None     # half pass by chance: refused


# -- the search window and the per-epoch slip check -------------------------------------------------
def test_window_restricts_the_search():
    cfg, grid = Config(), Grid(Config())
    dd = dd_for(synth.sky(6, seed=1))
    stack = [(dd, surface(dd, grid))]
    inside = search(stack, cfg, grid, gyro.window(prediction(), cfg))
    assert inside.accepted and geo.angdiff(geo.azimuth_deg(inside.fit.b), 120.0) < 1.0
    away = search(stack, cfg, grid, gyro.window(prediction(az=150.0), cfg))
    assert not away.accepted


def tracking(extra, pred):
    sky = synth.sky(6, seed=1)
    cfg = Config()
    tr = Tracker(cfg)
    dd0 = dd_for(sky)
    tr.init(dd0, np.round(dd0.phi - dd0.u @ (B_TRUE * 0.893) / dd0.lam).astype(int))
    tr.b = B_TRUE * 0.893
    return tr.step(dd_for(sky, extra=extra, seed=1), pred)


def test_slip_check_catches_a_half_cycle_slip():
    res = tracking({("G07", "1C"): 0.5}, prediction())
    assert res.ok and "G07" in res.slipped and not res.aid_mismatch


def test_slip_check_ignores_a_wrong_prediction():
    res = tracking(None, prediction(az=150.0))
    assert res.ok and res.aid_mismatch and not res.slipped
