"""Simulated boat for the fusion tests: true attitude, IMU samples, GNSS fixes and receiver epochs."""
import math

import numpy as np

from compass.fusion.imu_stream import Sample
from compass.fusion.rot import ned_to_enu, q_from_euler, qexp, qmat
from tests import synth

G0 = 9.80665
WEEK_S = 604800.0
T0 = 2448 * WEEK_S + 345600.0        # GPS seconds: some week, Thursday 00:00 of it
RATE = 105.7                          # the LSM6DSO's real output rate on the relay


def motion(seconds, rate=RATE, yaw0=100.0, turn_dps=0.0, heel_deg=0.0, roll_amp=0.0, roll_period=6.0,
           pitch_deg=0.0, pitch_amp=0.0, pitch_period=4.5, start_s=0.0):
    """Times (s from T0) and body -> NED rotation matrices. Turning and waves begin at start_s."""
    t = np.arange(0.0, seconds, 1.0 / rate)
    tm = np.maximum(t - start_s, 0.0)
    yaw = math.radians(yaw0) + math.radians(turn_dps) * tm
    roll = math.radians(heel_deg) + math.radians(roll_amp) * np.sin(2 * math.pi * tm / roll_period)
    pitch = math.radians(pitch_deg) + math.radians(pitch_amp) * np.sin(2 * math.pi * tm / pitch_period)
    R = np.array([qmat(q_from_euler(r, p, y)) for r, p, y in zip(roll, pitch, yaw)])
    return t, R


def imu(t, R, bias_dps=(0.0, 0.0, 0.0), scale_z=0.0, noise=math.radians(0.05), acc_noise=0.02,
        acc_world=None, seed=0):
    """Inertial samples. Gyro: true rate + bias, z rate scaled by 1/(1 - scale_z), white noise
    `noise` rad/s/sqrt(Hz). acc_world(t) -> (n, 3) kinematic acceleration in NED, if given."""
    rng = np.random.default_rng(seed)
    dt = t[1] - t[0]
    A = np.einsum("nji,njk->nik", R[:-1], R[1:])                 # R_k^T R_k+1
    w = np.stack([A[:, 2, 1] - A[:, 1, 2], A[:, 0, 2] - A[:, 2, 0], A[:, 1, 0] - A[:, 0, 1]], 1) / (2 * dt)
    w = np.vstack([w[:1], w])
    w[:, 2] /= 1.0 - scale_z
    gyro = w + np.radians(bias_dps) + rng.normal(0.0, noise * math.sqrt(1.0 / dt), w.shape)
    aw = np.zeros((len(t), 3)) if acc_world is None else np.asarray(acc_world(t))
    f_world = aw - np.array([0.0, 0.0, G0])
    acc = np.einsum("nji,nj->ni", R, f_world) + rng.normal(0.0, acc_noise, (len(t), 3))
    return [Sample(T0 + t[k], gyro[k], acc[k]) for k in range(len(t))]


def tow_ms(t_rel) -> int:
    return int(round(((T0 + t_rel) % WEEK_S) * 1000))


def fix(R, b_body, sigma_deg=0.2, seed=0, length=0.893, error_deg=0.0):
    """Baseline ENU vector for attitude R, with a random rotation of sigma_deg per axis plus a fixed
    azimuth error (a false fix)."""
    rng = np.random.default_rng(seed)
    u = R @ b_body
    u = qmat(qexp(np.radians(rng.normal(0.0, sigma_deg, 3)))) @ u
    u = qmat(q_from_euler(0.0, 0.0, math.radians(error_deg))) @ u
    return ned_to_enu(u) * length


def epochs(R, b_body, t_rel, sky, noise_cyc=0.01, seed=0, length=0.893):
    """Receiver epochs (base, rover, geom) for the true attitude R at time t_rel."""
    b_enu = ned_to_enu(R @ b_body) * length
    return synth.epochs(b_enu, sky, tow_ms(t_rel), noise_cyc=noise_cyc, seed=seed)
