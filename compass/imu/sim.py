"""Simulated boat for testing the IMU algorithms: heading turns, roll and pitch waves, sensor noise."""
import math

import numpy as np

from .ahrs import G0, rot_zyx_rows


def boat(seconds, rate=104.0, seed=0, turn_dps=1.5, roll_deg=5.0, pitch_deg=2.0,
         A=None, b=None, dip_deg=72.0, noise=True, gyro_bias=(0.0, 0.0, 0.0), wobble=0.3):
    rng = np.random.default_rng(seed)
    t = np.arange(0, seconds, 1 / rate)
    psi = math.radians(turn_dps) * t + wobble * np.sin(2 * math.pi * t / 40)
    roll = math.radians(roll_deg) * np.sin(2 * math.pi * t / 6.0)
    pitch = math.radians(pitch_deg) * np.sin(2 * math.pi * t / 4.5 + 1.0)
    dpsi, dth, dphi = (np.gradient(v, t) for v in (psi, pitch, roll))
    gyro = np.stack([dphi - dpsi * np.sin(pitch),
                     dth * np.cos(roll) + dpsi * np.cos(pitch) * np.sin(roll),
                     -dth * np.sin(roll) + dpsi * np.cos(pitch) * np.cos(roll)], axis=1)
    acc = np.stack([G0 * np.sin(pitch), -G0 * np.sin(roll) * np.cos(pitch),
                    -G0 * np.cos(roll) * np.cos(pitch)], axis=1)
    A = np.eye(3) * 0.5 if A is None else np.asarray(A)
    b = np.zeros(3) if b is None else np.asarray(b)
    dip = math.radians(dip_deg)
    mag = np.empty((len(t), 3))
    for k in range(len(t)):
        u, w = rot_zyx_rows(psi[k], pitch[k], roll[k])
        g = math.cos(dip) * np.array(u) + math.sin(dip) * np.array(w)
        mag[k] = A @ g + b
    gyro = gyro + np.asarray(gyro_bias)
    if noise:
        gyro = gyro + rng.normal(0, 0.002, gyro.shape)
        acc = acc + rng.normal(0, 0.05, acc.shape)
        mag = mag + rng.normal(0, 0.002, mag.shape)
    return {"t": t, "gyro": gyro, "acc": acc, "mag": mag, "psi": psi, "pitch": pitch, "roll": roll}
