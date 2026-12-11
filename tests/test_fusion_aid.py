"""Gyro-aided stacking: the solver acquires while turning and heeling, and is unchanged when still."""
import math

import numpy as np

from compass.config import Config
from compass.fusion.aid import StackAid
from compass.fusion.filter import AttitudeFilter, Params
from compass.fusion.rot import baseline_body
from compass.solver import Solver
from tests import fusion_sim as fs, synth

BB = baseline_body("starboard")


def acquire(use_aid, turn_dps, roll_amp, params=Params(), n_sys=3, noise_cyc=0.03):
    """10 s still (so the filter learns the gyro offsets), then 30 s of motion with 1 Hz epochs.
    Returns the solver states as letters and the first TRACK solution with the true heading."""
    t, R = fs.motion(40, yaw0=30.0, turn_dps=turn_dps, roll_amp=roll_amp, pitch_amp=3.0, start_s=10.0)
    f = AttitudeFilter(BB, params)
    aid = StackAid(f)
    sky = synth.sky(n_sys, seed=3)
    sv = Solver(Config(rover_side="starboard"))
    states, first, nxt = "", None, 10.0
    for k, smp in enumerate(fs.imu(t, R, bias_dps=(0.3, -0.2, 0.4), noise=math.radians(0.01))):
        f.step(smp)
        if t[k] >= nxt - 1e-9:
            nxt += 1.0
            base, rover, geom = fs.epochs(R[k], BB, t[k], sky, noise_cyc=noise_cyc, seed=k)
            sol = sv.step(base, rover, geom, aid=aid if use_aid else None)
            states += sol.state[0]
            if sol.state == "TRACK" and first is None:
                first = (sol, math.degrees(math.atan2(R[k][1, 0], R[k][0, 0])) % 360.0)
    return states, first


def test_turning_boat_is_acquired_only_with_the_aid():
    states, _ = acquire(False, 6.0, 10.0)
    assert "T" not in states
    states, (sol, truth) = acquire(True, 6.0, 10.0)
    assert states.index("T") <= 4
    assert abs((sol.heading_deg - truth + 180) % 360 - 180) < 2.0


def test_still_boat_is_unchanged_by_the_aid():
    assert acquire(True, 0.0, 0.0)[0] == acquire(False, 0.0, 0.0)[0]


def test_aid_waits_for_the_gyro_bias():
    f = AttitudeFilter(BB, Params(still_max=0.0))          # never "still": bias stays unknown
    t, R = fs.motion(3, yaw0=30.0)
    for smp in fs.imu(t, R):
        f.step(smp)
    aid = StackAid(f)
    assert f.state == "tilt" and not aid.ready()
    assert aid.rotate(fs.tow_ms(1.0), fs.tow_ms(2.0), np.array([[0.0, 0.893, 0.0]])) is None


def test_rotation_follows_the_turn():
    t, R = fs.motion(12, yaw0=30.0, turn_dps=10.0, start_s=5.0)
    f = AttitudeFilter(BB)
    for smp in fs.imu(t, R, noise=math.radians(0.01)):
        f.step(smp)
    aid = StackAid(f)
    k1, k0 = len(t) - 1, int(np.searchsorted(t, t[-1] - 3.0))
    b1 = fs.ned_to_enu(R[k1] @ BB)
    b0 = aid.rotate(fs.tow_ms(t[k0]), fs.tow_ms(t[k1]), b1[None, :])[0]
    want = fs.ned_to_enu(R[k0] @ BB)
    assert math.degrees(math.acos(min(1.0, float(b0 @ want)))) < 0.3     # 30 deg of turn undone


def test_aid_that_cannot_rotate_yet_stacks_like_the_unaided_solver():
    never_ready = Params(still_max=0.0)                    # gyro bias stays unknown: rotate() gives None
    noisy = dict(noise_cyc=0.05)                           # noisy enough that stacking decides acquisition
    assert acquire(True, 0.0, 0.0, never_ready, **noisy)[0] == acquire(False, 0.0, 0.0, **noisy)[0]
