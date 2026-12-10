"""Synthetic two-receiver epochs with a known baseline (ENU, rover - base)."""
import math, zlib

import numpy as np

from compass.receiver import ReceiverEpoch
from compass.rtcm import C, SigObs

CODES = {"G": [("1C", 1575.42e6), ("5Q", 1176.45e6)],
         "E": [("1C", 1575.42e6), ("5Q", 1176.45e6)],
         "C": [("2I", 1561.098e6), ("5P", 1176.45e6)]}
LLH = (59.33, 18.07, 30.0)


def unit(az, el):
    a, e = math.radians(az), math.radians(el)
    return np.array([math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), math.sin(e)])


def sky(n_per_sys=6, seed=0):
    rng = np.random.default_rng(seed)
    return {f"{s}{k + 6:02d}": (float(rng.uniform(0, 360)), float(rng.uniform(20, 85)))
            for s in "GEC" for k in range(n_per_sys)}


def _h(*parts):
    return zlib.crc32("/".join(parts).encode())


def epochs(b, sky_, tow_ms, noise_cyc=0.0, seed=0, cn0=45.0, lock=10, extra_cycles=None):
    rng = np.random.default_rng(seed)
    b = np.asarray(b, float)
    base, rover, geom = {}, {}, {}
    for sat, (az, el) in sky_.items():
        e = unit(az, el)
        geom[sat] = (e, el)
        rho = 2.2e7 + _h(sat) % 100000
        for code, f in CODES[sat[0]]:
            lam = C / f
            nb, nr = _h(sat, code, "b") % 997, _h(sat, code, "r") % 991
            xr = (extra_cycles or {}).get((sat, code), 0)
            cpb = rho / lam + nb + 3.3 / lam + rng.normal(0, noise_cyc)
            cpr = (rho - e @ b) / lam + nr + xr + 7.1 / lam + rng.normal(0, noise_cyc)
            base.setdefault(sat, []).append(SigObs(code, f, rho, cpb, cn0, lock, False))
            rover.setdefault(sat, []).append(SigObs(code, f, rho, cpr, cn0, lock, False))
    return ReceiverEpoch(tow_ms, base, LLH), ReceiverEpoch(tow_ms, rover, LLH), geom
