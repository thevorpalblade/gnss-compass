"""The attitude filter, IMU decoding and fix screening, on the simulated boat (tests/fusion_sim.py)."""
import math

import numpy as np
import pytest

from compass import geo
from compass.config import Config
from compass.fusion.filter import AttitudeFilter
from compass.fusion.rot import baseline_body, euler, ned_to_enu, q_from_euler, qmat
from compass.fusion.screen import WindowCheck, chi2_threshold, fix_problem
from compass.solver import Solution, heading_roll
from tests import fusion_sim as fs

BB = baseline_body("starboard")


def run(seconds, mot, imu_kw=None, fix_until=None, late=0.0, sigma=0.2, error=None):
    """Drive a filter with simulated IMU samples and 1 Hz fixes (from t = 2 s). error(t) -> false-fix
    azimuth error in degrees. Returns (filter, true (roll, pitch, heading) at the end, fix results)."""
    t, R = fs.motion(seconds, **mot)
    f = AttitudeFilter(BB)
    pending, results, nxt = [], [], 2.0
    for k, smp in enumerate(fs.imu(t, R, **(imu_kw or {}))):
        f.step(smp)
        if t[k] >= nxt - 1e-9:
            nxt += 1.0
            if fix_until is None or t[k] <= fix_until:
                e = error(t[k]) if error else 0.0
                pending.append((t[k] + late, fs.tow_ms(t[k]), fs.fix(R[k], BB, sigma, seed=k, error_deg=e)))
        while pending and pending[0][0] <= t[k]:
            _, tow, b = pending.pop(0)
            results.append((t[k], f.update_fix(tow, b, math.radians(sigma), math.radians(sigma))))
    r, p, y = euler(R[-1])
    return f, (math.degrees(r), math.degrees(p), math.degrees(y) % 360.0), results


def test_heading_is_corrected_for_pitch_and_heel():
    f, truth, _ = run(60, dict(yaw0=100.0, heel_deg=20.0, pitch_deg=5.0))
    roll, pitch, heading = f.attitude_deg()
    assert f.state == "heading"
    assert geo.angdiff(heading, truth[2]) < 0.2
    assert abs(roll - truth[0]) < 0.5 and abs(pitch - truth[1]) < 0.5
    R = qmat(q_from_euler(*np.radians([20.0, 5.0, 100.0])))
    naive, _ = heading_roll(ned_to_enu(R @ BB), Config(rover_side="starboard"))
    assert geo.angdiff(naive, 100.0) > 1.5            # what the service publishes today


MOVING = dict(yaw0=10.0, turn_dps=3.0, roll_amp=8.0, pitch_amp=3.0)
BIASED = dict(bias_dps=(0.8, -0.5, 0.6), scale_z=0.01)


def test_learns_gyro_bias_and_coasts():
    f, truth, res = run(240, MOVING, BIASED, fix_until=180)
    assert all(r.accepted for _, r in res)
    assert math.degrees(f.bg[2]) == pytest.approx(0.6, abs=0.05)
    err = geo.angdiff(f.attitude_deg()[2], truth[2])          # after 60 s without fixes
    assert err < 1.0 and err < 3 * f.sigma_heading_deg()


def test_late_fixes_give_the_on_time_answer():
    f1, _, _ = run(120, MOVING, BIASED)
    f2, _, res = run(120, MOVING, BIASED, late=0.6)
    assert all(r.accepted for _, r in res)
    assert geo.angdiff(f1.attitude_deg()[2], f2.attitude_deg()[2]) < 0.05


def test_false_fix_is_rejected_and_ignored():
    f, truth, res = run(60, MOVING, error=lambda t: 30.0 if 40 <= t < 50 else 0.0)
    gated = [r for t, r in res if 40 <= t < 50]
    assert gated and all(not r.accepted and r.reason == "gate" for r in gated)
    assert geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5


def test_reset_heading_takes_the_next_fix():
    f, truth, _ = run(20, MOVING)
    f.reset_heading()
    assert f.state == "tilt"
    t, R = fs.motion(20.5, **MOVING)
    for k in range(len(t)):
        if t[k] > 20.0:
            f.step(fs.imu(t[k - 1:k + 1], R[k - 1:k + 1])[1])
    r = f.update_fix(fs.tow_ms(t[-1]), fs.fix(R[-1], BB, error_deg=40.0), math.radians(0.2), math.radians(0.2))
    assert r.accepted and f.state == "heading"
    assert geo.angdiff(f.attitude_deg()[2], (math.degrees(euler(R[-1])[2]) + 40.0) % 360) < 0.5


def test_fix_too_old_or_without_imu():
    f = AttitudeFilter(BB)
    assert f.update_fix(0, [0.893, 0, 0], 0.01, 0.01).reason == "no-imu"
    f, _, _ = run(20, MOVING)
    assert f.update_fix(fs.tow_ms(5.0), [0.893, 0, 0], 0.01, 0.01).reason == "stale"


def test_chi2_threshold():
    assert chi2_threshold(2, 1e-3) == pytest.approx(13.8155, abs=1e-3)
    assert chi2_threshold(20, 1e-3) == pytest.approx(45.315, rel=0.01)       # table value


def test_window_check_flags_a_run_of_large_innovations():
    w = WindowCheck(n=10, p=1e-4)
    assert not any(w.add(2.0) for _ in range(30))           # chi-square(2) has mean 2
    flags = [w.add(8.0) for _ in range(10)]                # flagged once the sum passes about 52 ...
    assert flags.index(True) == 5 and len(w.nis) == 4       # ... then the window starts again


def test_fix_problem():
    ok = Solution(0, "TRACK", 10.0, 0.0, 0.3, 0.5, [0.0, 0.893, 0.0], 0.01)
    assert fix_problem(ok) is None
    assert fix_problem(Solution(0, "SEARCH")) == "no-fix"
    assert fix_problem(Solution(0, "TRACK", 10.0, 0.0, 5.0, 0.5, [0.0, 0.893, 0.0], 0.01)) == "sigma"
    assert fix_problem(Solution(0, "TRACK", 10.0, 0.0, 0.3, 0.5, [0.0, 0.893, 0.0], 0.08)) == "length"
