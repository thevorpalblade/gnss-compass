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
def test_compass_view_render():
    import compass_view
    from compass.solver import Solution
    sol = Solution(1000, "TRACK", 352.7, -6.1, 0.4, 0.9, [-0.1, 0.88, -0.09], 0.002, 24, ["C", "E", "G"])
    txt = compass_view.render(sol, ["TRACK"] * 5 + ["SEARCH"])
    assert "352.7" in txt and "TRACK" in txt and "24" in txt
    txt2 = compass_view.render(Solution(2000, "SEARCH", flags=["ratio"]), [])
    assert "no heading" in txt2 and "ratio" in txt2
