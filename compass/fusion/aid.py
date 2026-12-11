"""Gyro aid for the solver: stacking and agreement while the boat turns and heels (phase 3), and the
filter's predicted baseline for the aided search window, double-difference screening and the per-epoch
slip check (phase 4)."""
import math
from dataclasses import dataclass

import numpy as np

from compass import geo

from .rot import enu_to_ned, ned_to_enu


@dataclass
class Prediction:
    b_enu: np.ndarray       # unit baseline direction at the epoch, ENU
    az_deg: float
    tilt_deg: float
    sig_az_deg: float
    sig_tilt_deg: float
    usable: bool            # within the aiding limits: may narrow the search and screen observations


def _threshold(cfg, sig_deg, lam):
    """Allowed |phase - predicted| in cycles, per double difference."""
    sp = cfg.baseline_m * math.radians(sig_deg) / lam
    return np.maximum(cfg.res_slip_cyc, cfg.aid_screen_sigmas * np.sqrt(cfg.sigma_phase_cyc ** 2 + sp ** 2))


def screen_dd(dd, pred: Prediction, cfg):
    """Drop double differences whose fractional phase disagrees with the prediction (Gao 2021, MAQC).
    None when fewer than min_dd, or fewer than two thirds, agree: the prediction is not used then (with a
    wrong prediction about half pass by chance, since the floor is half the 0.5-cycle range)."""
    x = dd.phi - dd.u @ (pred.b_enu * cfg.baseline_m) / dd.lam
    keep = np.abs(x - np.round(x)) <= _threshold(cfg, max(pred.sig_az_deg, pred.sig_tilt_deg), dd.lam)
    n = int(keep.sum())
    if n < cfg.min_dd or 3 * n < 2 * len(dd):
        return None
    return dd.subset(np.nonzero(keep)[0])


def off_carried(x, pred: Prediction, cfg, lam):
    """Which carried-integer residuals x (cycles, phase - N - predicted) are slips, or None when over a
    third are off: then the prediction, not the satellites, is wrong."""
    bad = np.abs(x) > _threshold(cfg, max(pred.sig_az_deg, pred.sig_tilt_deg), lam)
    if 3 * int(bad.sum()) > len(x):
        return None
    return bad


def window(pred: Prediction, cfg):
    """(az, tilt, half-width az, half-width tilt), degrees, for compass.search.search."""
    return (pred.az_deg, pred.tilt_deg,
            max(cfg.aid_window_deg, cfg.aid_window_sigmas * pred.sig_az_deg),
            max(cfg.aid_window_tilt_deg, cfg.aid_window_sigmas * pred.sig_tilt_deg))


def outside(b_enu, pred: Prediction, cfg) -> bool:
    az, tl, ha, ht = window(pred, cfg)
    return geo.angdiff(geo.azimuth_deg(b_enu), az) > ha or abs(geo.tilt_deg(b_enu) - tl) > ht


class StackAid:
    """The solver's aid. rotate() maps candidate baselines at one epoch to another with the gyro, using only
    gyro rotation and the filter's tilt, never its heading: each candidate's own azimuth sets the heading
    the rotation is expressed in, so a wrong filter heading cannot steer the stacking. predict() does use
    the heading, and only fixes no prediction produced ("confirmed") reset its clock (aid_max_s)."""

    def __init__(self, filt, bias_max=math.radians(0.1), aid_sigma_deg=1.0, aid_max_s=60.0):
        self.f = filt
        self.bias_max = bias_max
        self.aid_sigma_deg = aid_sigma_deg
        self.aid_max_s = aid_max_s
        self.confirmed_t = None     # GPS s of the newest fix the filter took that no prediction produced

    def predict(self, tow_ms):
        """The filter's baseline at the epoch, or None without a heading. usable is False beyond
        aid_sigma_deg, or aid_max_s after the last confirmed fix."""
        if self.f.state != "heading" or self.f.t is None:
            return None
        t = self.f.abs_time(tow_ms)
        p = self.f.predict_baseline(t)
        if p is None:
            return None
        u, sa, st = p
        b = ned_to_enu(u)
        sa, st = math.degrees(sa), math.degrees(st)
        usable = (sa <= self.aid_sigma_deg and self.confirmed_t is not None
                  and t - self.confirmed_t <= self.aid_max_s)
        return Prediction(b, geo.azimuth_deg(b), geo.tilt_deg(b), sa, st, usable)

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
