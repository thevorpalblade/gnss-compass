"""Broadcast-orbit satellite positions and receiver->satellite geometry.

Light time and Earth rotation during signal travel are ignored: they move the line of
sight by ~1e-5 rad, i.e. ~10 um over a 0.9 m baseline.
"""
import json, math, time
from dataclasses import asdict

import numpy as np

from compass.rtcm import Eph

WGS84_A, WGS84_F = 6378137.0, 1 / 298.257223563
MU = {"G": 3.986005e14, "E": 3.986004418e14, "C": 3.986004418e14}
OMGE = {"G": 7.2921151467e-5, "E": 7.2921151467e-5, "C": 7.292115e-5}
HALF_WEEK = 302400.0
MAX_AGE_S = 4 * 3600


def _wrap(dt):
    return (dt + HALF_WEEK) % (2 * HALF_WEEK) - HALF_WEEK


def _sys_time(sat: str, tow_s: float) -> float:
    return tow_s - 14.0 if sat[0] == "C" else tow_s


def is_bds_geo(sat: str) -> bool:
    return sat[0] == "C" and (int(sat[1:]) <= 5 or int(sat[1:]) >= 59)


def sat_ecef(eph: Eph, tow_s: float) -> np.ndarray:
    s = eph.sat[0]
    A = eph.sqrtA ** 2
    tk = _wrap(_sys_time(eph.sat, tow_s) - eph.toe)
    n = math.sqrt(MU[s] / A ** 3) + eph.dn
    M = eph.M0 + n * tk
    E = M
    for _ in range(30):
        dE = (M - E + eph.e * math.sin(E)) / (1 - eph.e * math.cos(E))
        E += dE
        if abs(dE) < 1e-13:
            break
    v = math.atan2(math.sqrt(1 - eph.e ** 2) * math.sin(E), math.cos(E) - eph.e)
    phi = v + eph.omega
    s2, c2 = math.sin(2 * phi), math.cos(2 * phi)
    u = phi + eph.cus * s2 + eph.cuc * c2
    r = A * (1 - eph.e * math.cos(E)) + eph.crs * s2 + eph.crc * c2
    i = eph.i0 + eph.idot * tk + eph.cis * s2 + eph.cic * c2
    x, y = r * math.cos(u), r * math.sin(u)
    W = eph.omega0 + (eph.omegadot - OMGE[s]) * tk - OMGE[s] * eph.toe
    return np.array([x * math.cos(W) - y * math.cos(i) * math.sin(W),
                     x * math.sin(W) + y * math.cos(i) * math.cos(W),
                     y * math.sin(i)])


def llh_to_ecef(lat_deg: float, lon_deg: float, h_m: float) -> np.ndarray:
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    e2 = WGS84_F * (2 - WGS84_F)
    N = WGS84_A / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return np.array([(N + h_m) * math.cos(la) * math.cos(lo),
                     (N + h_m) * math.cos(la) * math.sin(lo),
                     (N * (1 - e2) + h_m) * math.sin(la)])


def enu_matrix(lat_deg: float, lon_deg: float) -> np.ndarray:
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    return np.array([[-math.sin(lo), math.cos(lo), 0.0],
                     [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
                     [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])


class EphStore:
    def __init__(self):
        self.eph: dict[str, dict[tuple, Eph]] = {}

    def add(self, e: Eph) -> None:
        self.eph.setdefault(e.sat, {})[(int(e.toe), e.iode)] = e

    def get(self, sat: str, tow_s: float) -> Eph | None:
        best, bd = None, None
        for e in self.eph.get(sat, {}).values():
            d = abs(_wrap(_sys_time(sat, tow_s) - e.toe))
            if d <= MAX_AGE_S and (bd is None or d < bd):
                best, bd = e, d
        return best

    def save(self, path, now: float | None = None) -> None:
        data = {"saved_unix": time.time() if now is None else now,
                "eph": [asdict(e) for d in self.eph.values() for e in d.values()]}
        with open(path, "w") as f:
            json.dump(data, f)

    @classmethod
    def load(cls, path, now: float | None = None, max_age_s: float = MAX_AGE_S) -> "EphStore":
        s = cls()
        try:
            with open(path) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return s
        if (time.time() if now is None else now) - data.get("saved_unix", 0) > max_age_s:
            return s
        for d in data.get("eph", []):
            s.add(Eph(**d))
        return s


def geometry(store: EphStore, sats, tow_ms: int, llh) -> dict:
    rx = llh_to_ecef(*llh)
    R = enu_matrix(llh[0], llh[1])
    t = tow_ms / 1000.0
    out = {}
    for s in sats:
        if s[0] not in "GEC" or is_bds_geo(s):
            continue
        e = store.get(s, t)
        if e is None or (s[0] == "G" and e.health):
            continue
        d = sat_ecef(e, t) - rx
        u = R @ (d / np.linalg.norm(d))
        out[s] = (u, math.degrees(math.asin(max(-1.0, min(1.0, u[2])))))
    return out
