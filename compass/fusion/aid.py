"""Gyro aid for the solver's search (phase 3): stacking and agreement while the boat turns and heels."""
import math

import numpy as np

from .rot import enu_to_ned, ned_to_enu


class StackAid:
    """Maps candidate baselines at one epoch to another with the gyro. Uses only gyro rotation and the
    filter's tilt, never its heading: each candidate's own azimuth sets the heading the rotation is
    expressed in, so a wrong filter heading cannot steer the search."""

    def __init__(self, filt, bias_max=math.radians(0.1)):
        self.f = filt
        self.bias_max = bias_max

    def ready(self) -> bool:
        return self.f.state != "off" and float(np.max(self.f.bias_sigma())) <= self.bias_max

    def rotate(self, tow_from_ms, tow_to_ms, B_enu):
        """Candidate baselines (n x 3, ENU) at tow_to -> the same antenna pair at tow_from, or None."""
        if not self.ready():
            return None
        r = self.f.relative_world(self.f.abs_time(tow_from_ms), self.f.abs_time(tow_to_ms))
        if r is None:
            return None
        M, u1 = r
        U = enu_to_ned(np.atleast_2d(B_enu))
        d = np.arctan2(U[:, 1], U[:, 0]) - math.atan2(u1[1], u1[0])
        c, s = np.cos(d), np.sin(d)
        X = np.stack([c * U[:, 0] + s * U[:, 1], -s * U[:, 0] + c * U[:, 1], U[:, 2]], 1)
        Y = X @ M.T
        Z = np.stack([c * Y[:, 0] - s * Y[:, 1], s * Y[:, 0] + c * Y[:, 1], Y[:, 2]], 1)
        return ned_to_enu(Z)
