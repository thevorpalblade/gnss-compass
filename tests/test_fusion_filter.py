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


def run(seconds, mot, imu_kw=None, fix_until=None, late=0.0, sigma=0.2, error=None, b_fix=BB, gap=None, hook=None):
    """Drive a filter with simulated IMU samples and 1 Hz fixes (from t = 2 s). error(t) -> false-fix
    azimuth error in degrees. b_fix: the true body baseline (a crooked mount). gap: (t0, t1) with no IMU samples.
    hook: (t, fn) calls fn(filter) once at time t. Returns (filter, true (roll, pitch, heading) at the end, results)."""
    t, R = fs.motion(seconds, **mot)
    f = AttitudeFilter(BB)
    pending, results, nxt = [], [], 2.0
    for k, smp in enumerate(fs.imu(t, R, **(imu_kw or {}))):
        if gap and gap[0] <= t[k] < gap[1]:
            continue
        f.step(smp)
        if hook and t[k] >= hook[0]:
            hook[1](f)
            hook = None
        if t[k] >= nxt - 1e-9:
            nxt += 1.0
            if fix_until is None or t[k] <= fix_until:
                e = error(t[k]) if error else 0.0
                pending.append((t[k] + late, fs.tow_ms(t[k]), fs.fix(R[k], b_fix, sigma, seed=k, error_deg=e)))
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
    k = next(i for i, (_, r) in enumerate(res) if r.accepted)
    assert 2 <= k <= 8 and all(r.reason == "acquire" for _, r in res[:k])   # agreeing fixes to start ...
    assert all(r.accepted for _, r in res[k:])                              # ... then every one
    assert math.degrees(f.bg[2]) == pytest.approx(0.6, abs=0.05)
    err = geo.angdiff(f.attitude_deg()[2], truth[2])          # after 60 s without fixes
    assert err < 1.0 and err < 3 * f.sigma_heading_deg()


def test_late_fixes_give_the_on_time_answer():
    f1, _, _ = run(120, MOVING, BIASED)
    f2, _, res = run(120, MOVING, BIASED, late=0.6)
    assert all(r.accepted for _, r in res[8:])
    assert geo.angdiff(f1.attitude_deg()[2], f2.attitude_deg()[2]) < 0.05


def test_late_fixes_keep_the_gravity_updates():
    """A late fix rewinds to its epoch and re-propagates; the gravity updates made meanwhile are applied again
    (they used to be dropped: a fix 0.6 s late left the tilt sigma 0.80 deg instead of 0.55)."""
    def tilt_sigma(f):
        _, Cw, _ = f._world_cov()
        return np.degrees(np.sqrt(np.diag(Cw)[:2]))
    f1, _, _ = run(60, MOVING, BIASED)
    f2, _, _ = run(60, MOVING, BIASED, late=0.6)
    assert tilt_sigma(f2) == pytest.approx(tilt_sigma(f1), rel=1e-3)
    assert abs(f1.attitude_deg()[0] - f2.attitude_deg()[0]) < 0.02


def test_false_fix_is_rejected_and_ignored():
    f, truth, res = run(60, MOVING, error=lambda t: 30.0 if 40 <= t < 50 else 0.0)
    gated = [r for t, r in res if 40 <= t < 50]
    assert gated and all(not r.accepted and r.reason == "gate" for r in gated)
    assert geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5


def test_reset_heading_widens_the_heading_and_recovers_from_a_wrong_turn():
    f, _, _ = run(20, MOVING)
    f.reset_heading()
    assert f.state == "heading" and f.sigma_heading_deg() == pytest.approx(15.0)
    # acquired 25 deg wrong (a consistent false run), then the window check resets at 30 s
    f, truth, res = run(90, MOVING, error=lambda t: 25.0 if t < 30 else 0.0, hook=(30.5, lambda f: f.reset_heading()))
    assert all(r.accepted for t, r in res if t > 32)
    assert geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5


def test_acquisition_needs_agreeing_fixes():
    f, truth, res = run(30, MOVING, error=lambda t: 60.0 if t < 3 else 0.0)   # first fix false
    assert not res[0][1].accepted and res[0][1].reason == "acquire"
    assert f.state == "heading" and geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5
    f, _, res = run(30, MOVING, error=lambda t: 60.0 * (int(t) % 2))         # never three in agreement
    assert f.state == "tilt" and not any(r.accepted for _, r in res)


def test_learns_a_crooked_mount():
    crooked = np.array([0.0, math.cos(math.radians(9.0)), math.sin(math.radians(9.0))])
    f, truth, res = run(180, MOVING, b_fix=crooked)
    assert sum(not r.accepted for _, r in res[5:]) <= 2
    assert math.degrees(f.e) == pytest.approx(9.0, abs=1.0)
    roll, pitch, heading = f.attitude_deg()
    assert geo.angdiff(heading, truth[2]) < 0.5 and abs(roll - truth[0]) < 1.0


def test_short_imu_gap_keeps_the_heading():
    f, truth, _ = run(45, MOVING, BIASED, gap=(40.0, 41.5), fix_until=39.5)   # no fix after the gap
    err = geo.angdiff(f.attitude_deg()[2], truth[2])          # turning 3 deg/s: 4.5 deg went unseen ...
    assert f.state == "heading" and err < 3 * f.sigma_heading_deg()           # ... and sigma says so
    assert math.degrees(f.bg[2]) == pytest.approx(0.6, abs=0.1)                # the learned bias survives
    f, truth, res = run(60, MOVING, BIASED, gap=(40.0, 41.5))
    assert all(r.accepted for t, r in res if t > 42.5)        # fixes after the gap are taken and correct it
    assert geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5
    f, truth, _ = run(60, MOVING, gap=(40.0, 47.0))              # too long: start again ...
    assert f.state == "heading" and geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5   # ... and re-acquire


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
