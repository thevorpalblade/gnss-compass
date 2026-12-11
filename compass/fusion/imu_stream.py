"""Relay raw IMU stream (TCP 2103) -> body-frame (FRD) inertial samples with GPS time."""
import math
from dataclasses import dataclass

import numpy as np

from compass.imu import frames


@dataclass
class Sample:
    t: float            # GPS seconds since the GPS epoch
    gyro: np.ndarray    # rad/s, body FRD
    acc: np.ndarray     # specific force, m/s^2, body FRD (about (0, 0, -g) when level)


def level_matrix(pitch, roll):
    """Ry(pitch) Rx(roll): the relay's level trim (imu_app.c to_boat)."""
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]) @ \
        np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])


class ImuStream:
    """Feed raw bytes; get samples. Samples timed on the Pico clock (no PPS) are dropped and counted,
    and so is everything before the first CONFIG frame (the mounting is unknown until then)."""

    def __init__(self):
        self.dec = frames.Decoder()
        self.M = None                    # chip -> body, scales folded in per sensor
        self.gyro_scale = frames.GYRO_SCALE
        self.acc_scale = frames.ACC_SCALE
        self.temp_c = None
        self.dropped_pico_time = 0
        self.dropped_no_config = 0

    def _config(self, v):
        self.gyro_scale, self.acc_scale = v[0], v[1]
        orient = np.array(v[3:12], float).reshape(3, 3)
        self.M = level_matrix(v[12], v[13]) @ orient

    def feed(self, data: bytes) -> list:
        out = []
        for ftype, v in self.dec.feed(data):
            if ftype == frames.CONFIG:
                self._config(v)
            elif ftype == frames.PRESSURE:
                self.temp_c = v[3] / 100.0
            elif ftype == frames.INERTIAL:
                if v[1] & frames.FLAG_PICO_TIME:
                    self.dropped_pico_time += 1
                elif self.M is None:
                    self.dropped_no_config += 1
                else:
                    g = self.M @ (np.array(v[2:5], float) * self.gyro_scale)
                    a = self.M @ (np.array(v[5:8], float) * self.acc_scale)
                    out.append(Sample(v[0] / 1e6, g, a))
        return out
