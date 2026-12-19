"""The real false fix (outdoor 12-min set, old settings) against the filter, with a still synthetic IMU:
the recording was made with the antennas standing still."""
import math, pathlib

import numpy as np
import pytest

from compass import geo, io
from compass.config import Config
from compass.fusion.fusion import Fusion
from compass.fusion.imu_stream import Sample
from compass.orbits import EphStore
from compass.solver import Solver

pytestmark = pytest.mark.slow       # half a minute: the 12-minute recording through the solver and filter

OUT12 = pathlib.Path(__file__).resolve().parent.parent / "data/outdoor/2026-12-09_static-north_12min"
G0 = 9.80665
WEEK0 = 2448 * 604800.0


def utc_sod(tow_ms):
    return (tow_ms // 1000 - 18) % 86400


@pytest.mark.skipif(not OUT12.exists(), reason="recordings are not in the public repo")
def test_false_fix_does_not_reach_the_fused_heading():
    cfg = Config(ratio_min=1.3, elev_mask_deg=15, rover_side="starboard")   # docs/findings.md
    store = EphStore()
    pairs = io.replay(OUT12, store)
    sv, fu = Solver(cfg, store), Fusion("starboard")
    rng = np.random.default_rng(1)
    t_imu, seen = None, []
    for base, rover in pairs:
        t_ep = WEEK0 + base.tow_ms / 1000.0
        start = t_ep - 1.0 if t_imu is None else t_imu
        for ts in np.arange(start + 1 / 105.7, t_ep + 0.3, 1 / 105.7):        # IMU 0.3 s ahead
            fu.filter.step(Sample(ts, rng.normal(0, 0.003, 3), np.array([0, 0, -G0]) + rng.normal(0, 0.02, 3)))
            t_imu = ts
        sol = sv.step(base, rover)
        r = fu.on_solution(sol)
        if r is not None:
            seen.append((utc_sod(sol.tow_ms), geo.azimuth_deg(sol.baseline_enu), r.accepted))
        if fu.filter.state == "heading" and utc_sod(base.tow_ms) <= 62400:
            # the true fixes wander 348-352 deg with multipath; the false fix is at 23 deg
            assert geo.angdiff(fu.filter.baseline_azimuth_deg(), 351.0) < 4.0, utc_sod(base.tow_ms)
    false = [s for s in seen if geo.angdiff(s[1], 23.0) < 5.0]
    true = [s for s in seen if geo.angdiff(s[1], 351.0) < 5.0]
    assert len(false) >= 20 and not any(a for *_, a in false)          # 17:19:20 UTC onwards
    assert len(true) >= 80 and all(a for *_, a in true[2:])          # the first two wait for agreement
    assert fu.counts["resets"] == 0


@pytest.mark.skipif(not OUT12.exists(), reason="recordings are not in the public repo")
def test_aided_search_vetoes_the_false_fix():
    """With the gyro aid the false fix at 23 deg is refused before it is ever tracked (the filter already
    has a heading), true fixes are not lost, and nothing false reaches the filter. The simulated gyro's
    seed matters on this marginal recording: with seed 1 the false fix comes before the filter's first
    heading, and no prior can veto it then (docs/findings.md)."""
    cfg = Config(ratio_min=1.3, elev_mask_deg=15, rover_side="starboard")
    store = EphStore()
    sv, fu = Solver(cfg, store), Fusion("starboard")
    rng = np.random.default_rng(3)
    t_imu, true, false, fed_false, vetoed = None, 0, 0, 0, 0
    for base, rover in io.replay(OUT12, store):
        t_ep = WEEK0 + base.tow_ms / 1000.0
        start = t_ep - 1.0 if t_imu is None else t_imu
        for ts in np.arange(start + 1 / 105.7, t_ep + 0.3, 1 / 105.7):
            fu.filter.step(Sample(ts, rng.normal(0, 0.003, 3), np.array([0, 0, -G0]) + rng.normal(0, 0.02, 3)))
            t_imu = ts
        sol = sv.step(base, rover, aid=fu.aid)
        r = fu.on_solution(sol)
        vetoed += "gyro" in sol.flags
        if sol.state == "TRACK" and sol.baseline_enu:
            ok = geo.angdiff(geo.azimuth_deg(sol.baseline_enu), 351.0) < 5.0
            true, false = true + ok, false + (not ok)
            fed_false += (not ok) and r is not None and r.accepted
    assert vetoed >= 1 and false == 0 and fed_false == 0
    assert true >= 86                                   # the unaided solver's count on this set
