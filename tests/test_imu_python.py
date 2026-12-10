import math

import numpy as np
import pytest

from compass.imu import ahrs, frames, magcal, sim

A_TRUE = 0.5 * np.array([[1.05, 0.02, 0.0], [0.0, 0.95, 0.01], [0.0, 0.0, 1.0]]) @ np.array(
    [[math.cos(0.05), -math.sin(0.05), 0], [math.sin(0.05), math.cos(0.05), 0], [0, 0, 1]])
B_TRUE = np.array([0.08, -0.05, 0.12])
DIP = 72.0


def test_crc_check_value():
    assert frames.crc16(b"123456789") == 0x29B1


def test_frame_roundtrip_and_resync():
    a = frames.encode(frames.INERTIAL, 1234567890123, 1, 1, -2, 3, 4, -5, 6)
    b = frames.encode(frames.MAGNETIC, 42, 0, 100, -200, 300)
    bad = bytearray(frames.encode(frames.PRESSURE, 7, 0, 4_000_000, 2150))
    bad[-1] ^= 0xFF
    d = frames.Decoder()
    out = d.feed(b"\x00\xa5junk" + a + bytes(bad) + b[:5]) + d.feed(b[5:])
    assert out == [(frames.INERTIAL, (1234567890123, 1, 1, -2, 3, 4, -5, 6)),
                   (frames.MAGNETIC, (42, 0, 100, -200, 300))]


def run(rows_g, rows_a, dt, f=None):
    f = f or ahrs.Mahony()
    for g, a in zip(rows_g, rows_a):
        if f.q is None:
            f.init(a)
        f.update(g, a, dt)
    return f


def test_mahony_static_tilt():
    roll, pitch = math.radians(10), math.radians(-5)
    a = [ahrs.G0 * math.sin(pitch), -ahrs.G0 * math.sin(roll) * math.cos(pitch),
         -ahrs.G0 * math.cos(roll) * math.cos(pitch)]
    f = ahrs.Mahony()
    f.init([0, 0, -ahrs.G0])            # start level, converge to the tilt
    f = run([[0, 0, 0]] * 3120, [a] * 3120, 1 / 104, f)
    r, p, _ = f.euler()
    assert abs(math.degrees(r) - 10) < 0.2 and abs(math.degrees(p) + 5) < 0.2


def test_mahony_turn_rate():
    w = math.radians(10)
    f = run([[0, 0, w]] * 1040, [[0, 0, -ahrs.G0]] * 1040, 1 / 104)
    assert abs(math.degrees(f.rot_rate) - 10) < 0.01
    assert abs(math.degrees(ahrs.wrap(f.euler()[2])) - ahrs.wrap(math.radians(100)) * 180 / math.pi) < 0.5


def test_mahony_heading_with_calibrated_compass():
    s = sim.boat(180, seed=1, A=A_TRUE, b=B_TRUE, dip_deg=DIP)
    cal = {"A": A_TRUE, "b": B_TRUE, "dip": math.radians(DIP)}
    f, err = ahrs.Mahony(), []
    for k in range(len(s["t"])):
        if f.q is None:
            f.init(s["acc"][k])
        r, p, _ = f.euler()
        f.update(s["gyro"][k], s["acc"][k], 1 / 104, magcal.heading(cal, s["mag"][k], p, r))
        if s["t"][k] > 30:
            err.append(abs(math.degrees(ahrs.wrap(f.euler()[2] - s["psi"][k]))))
    assert np.median(err) < 1.0 and max(err) < 3.0


def test_mahony_compass_learns_vertical_gyro_offset():
    """Board still and level, gyro z offset 0.8 deg/s: gravity can't see it, the compass must."""
    s = sim.boat(300, seed=8, turn_dps=0, roll_deg=0, pitch_deg=0, wobble=0, A=A_TRUE, b=B_TRUE,
                 gyro_bias=(0, 0, math.radians(0.8)))
    cal = {"A": np.eye(3) * 0.5, "b": np.zeros(3), "dip": 0.0}   # uncalibrated: heading only needs to be steady
    f, rates = ahrs.Mahony(), []
    for k in range(len(s["t"])):
        if f.q is None:
            f.init(s["acc"][k])
        r, p, _ = f.euler()
        f.update(s["gyro"][k], s["acc"][k], 1 / 104, magcal.heading(cal, s["mag"][k], p, r))
        rates.append(f.rot_rate)
    assert abs(math.degrees(np.mean(rates[-1040:]))) < 0.05      # per-sample rate carries the gyro noise
    assert abs(math.degrees(f.bias[2]) + 0.8) < 0.05


def test_mahony_no_offset_windup_while_slewing_to_compass():
    """Filter starts at yaw 0, compass says 140 deg: swinging round must not wind up the gyro offset."""
    s = sim.boat(60, seed=9, turn_dps=0, roll_deg=0, pitch_deg=0, wobble=0, A=A_TRUE, b=B_TRUE)
    cal = {"A": A_TRUE, "b": B_TRUE, "dip": math.radians(DIP)}
    f, worst = ahrs.Mahony(), 0.0
    for k in range(len(s["t"])):
        m = s["mag"][k]
        if f.q is None:
            f.init(s["acc"][k])
            f.q = ahrs.quat_from_euler(0, 0, magcal.heading(cal, m, 0, 0) - 2.44)   # start 140 deg off
        r, p, _ = f.euler()
        f.update(s["gyro"][k], s["acc"][k], 1 / 104, magcal.heading(cal, m, p, r))
        worst = max(worst, abs(f.bias[2]))
    assert math.degrees(worst) < 0.1
    assert abs(math.degrees(ahrs.wrap(f.euler()[2] - magcal.heading(cal, s["mag"][-1], 0, 0)))) < 1


def truth_samples(s, step=104, att_noise_deg=0.2, seed=2):
    rng = np.random.default_rng(seed)
    n = math.radians(att_noise_deg)
    for k in range(0, len(s["t"]), step):
        yield (s["mag"][k], s["psi"][k] % (2 * math.pi),
               s["pitch"][k] + rng.normal(0, n), s["roll"][k] + rng.normal(0, n))


def test_magcal_heading_accuracy_small_tilt():
    s = sim.boat(600, seed=3, A=A_TRUE, b=B_TRUE, dip_deg=DIP)
    bins = magcal.Bins()
    for m, psi, p, r in truth_samples(s):
        bins.add(m, psi, p, r)
    assert bins.filled() == 12
    cal = magcal.fit(bins)
    assert cal is not None and magcal.rms_deg(cal, bins.samples()) < 1.2
    fresh = sim.boat(300, seed=4, A=A_TRUE, b=B_TRUE, dip_deg=DIP)
    assert magcal.rms_deg(cal, list(truth_samples(fresh, att_noise_deg=0))) < 1.2


def test_magcal_recovers_parameters_with_heel():
    s = sim.boat(600, seed=5, roll_deg=25, pitch_deg=10, A=A_TRUE, b=B_TRUE, dip_deg=DIP)
    bins = magcal.Bins()
    for m, psi, p, r in truth_samples(s, att_noise_deg=0.05):
        bins.add(m, psi, p, r)
    cal = magcal.fit(bins)
    assert np.abs(cal["b"] - B_TRUE).max() < 0.01
    assert abs(math.degrees(cal["dip"]) - DIP) < 1.0


def test_magcal_needs_eight_bins():
    s = sim.boat(160, seed=6, A=A_TRUE, b=B_TRUE, dip_deg=DIP)   # 1.5 deg/s: 240 deg of heading
    bins = magcal.Bins()
    for m, psi, p, r in truth_samples(s):
        if psi < math.radians(180):
            bins.add(m, psi, p, r)
    assert bins.filled() == 6 and magcal.fit(bins) is None


def test_swing_horizontal_hard_iron():
    a = np.diag([0.5 * 1.1, 0.5 * 0.9, 0.5])
    b = np.array([0.1, -0.07, 0.0])
    s = sim.boat(260, seed=7, roll_deg=0, pitch_deg=0, turn_dps=1.5, A=a, b=b, dip_deg=DIP)
    sw = magcal.Swing()
    for k in range(0, len(s["t"]), 10):
        sw.add(s["mag"][k], math.radians(1.5) * 10 / 104)
    assert sw.done()
    cal = sw.fit()
    assert np.abs(cal["b"][:2] - b[:2]).max() < 0.005
    errs = [math.degrees(ahrs.wrap(magcal.heading(cal, s["mag"][k], 0, 0) - s["psi"][k]))
            for k in range(0, len(s["t"]), 104)]
    assert np.sqrt(np.mean(np.square(errs))) < 1.5
