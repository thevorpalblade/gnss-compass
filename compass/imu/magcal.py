"""Compass calibration. Reference for firmware/apps/gnss_relay/magcal.c.

Model: m = A g + b, with g = R(psi, pitch, roll)^T (cos dip, 0, sin dip) = cos(dip) u + sin(dip) w.
For a fixed dip the fit is linear (rows [g, 1], ridge towards a prior). The dip is found by golden
section on the objective, using running sums so each evaluation is O(1)."""
import math

import numpy as np

from .ahrs import rot_zyx_rows

NBINS, PER_BIN, MIN_PER_BIN, MIN_BINS = 12, 32, 4, 8
GOLDEN_ITERS = 60
DIP_MAX = math.radians(89.0)
RIDGE_REL = 1e-4
PRIOR_SCALE = 0.5   # gauss: typical Earth field, for the default prior


class Bins:
    def __init__(self):
        self.b = [[] for _ in range(NBINS)]

    def add(self, m, psi, pitch, roll):
        k = int((psi % (2 * math.pi)) / (2 * math.pi / NBINS)) % NBINS
        self.b[k].append((tuple(float(v) for v in m), float(psi), float(pitch), float(roll)))
        if len(self.b[k]) > PER_BIN:
            self.b[k].pop(0)

    def filled(self):
        return sum(len(x) >= MIN_PER_BIN for x in self.b)

    def samples(self):
        return [s for x in self.b for s in x]


def _sums(samples):
    S = {k: np.zeros((3, 3)) for k in ("uu", "ww", "uw", "um", "wm")}
    S.update(u=np.zeros(3), w=np.zeros(3), m=np.zeros(3), mm=0.0, n=0)
    for m, psi, pitch, roll in samples:
        u, w = (np.array(v) for v in rot_zyx_rows(psi, pitch, roll))
        m = np.array(m)
        S["uu"] += np.outer(u, u); S["ww"] += np.outer(w, w); S["uw"] += np.outer(u, w)
        S["um"] += np.outer(u, m); S["wm"] += np.outer(w, m)
        S["u"] += u; S["w"] += w; S["m"] += m; S["mm"] += float(m @ m); S["n"] += 1
    return S


def _prior_x(prior):
    X0 = np.zeros((4, 3))
    if prior is None:
        X0[:3, :] = PRIOR_SCALE * np.eye(3)
    else:
        X0[:3, :] = np.asarray(prior["A"]).T
        X0[3, :] = prior["b"]
    return X0


def _solve(S, X0, dip):
    c, s = math.cos(dip), math.sin(dip)
    lam = RIDGE_REL * S["n"]
    N = np.zeros((4, 4))
    N[:3, :3] = c * c * S["uu"] + s * s * S["ww"] + c * s * (S["uw"] + S["uw"].T)
    N[:3, 3] = N[3, :3] = c * S["u"] + s * S["w"]
    N[3, 3] = S["n"]
    N += lam * np.eye(4)
    rhs = np.zeros((4, 3))
    rhs[:3, :] = c * S["um"] + s * S["wm"]
    rhs[3, :] = S["m"]
    rhs += lam * X0
    X = np.linalg.solve(N, rhs)
    J = S["mm"] + lam * float((X0 * X0).sum()) - float((X * rhs).sum())
    return X, J


def fit(bins, prior=None):
    if bins.filled() < MIN_BINS:
        return None
    S, X0 = _sums(bins.samples()), _prior_x(prior)
    lo, hi, g = 0.0, DIP_MAX, (math.sqrt(5) - 1) / 2
    for _ in range(GOLDEN_ITERS):
        a, b = hi - g * (hi - lo), lo + g * (hi - lo)
        if _solve(S, X0, a)[1] < _solve(S, X0, b)[1]:
            hi = b
        else:
            lo = a
    dip = (lo + hi) / 2
    X = _solve(S, X0, dip)[0]
    return {"A": X[:3, :].T.copy(), "b": X[3, :].copy(), "dip": dip}


def heading(cal, m, pitch, roll):
    h = np.linalg.solve(np.asarray(cal["A"]), np.asarray(m, dtype=float) - np.asarray(cal["b"]))
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    u0, u1, u2 = h[0], cr * h[1] - sr * h[2], sr * h[1] + cr * h[2]
    l0, l1 = cp * u0 + sp * u2, u1
    return math.atan2(-l1, l0)


def rms_deg(cal, samples):
    e = [math.remainder(heading(cal, m, p, r) - psi, 2 * math.pi) for m, psi, p, r in samples]
    return math.degrees(math.sqrt(sum(x * x for x in e) / len(e)))


class Swing:
    """Fallback: horizontal hard and soft iron from one full turn (a x^2 + b y^2 + d x + e y = 1)."""

    def __init__(self):
        self.N = np.zeros((4, 4))
        self.r = np.zeros(4)
        self.angle = 0.0
        self.n = 0

    def add(self, m, dangle):
        x, y = float(m[0]), float(m[1])
        d = np.array([x * x, y * y, x, y])
        self.N += np.outer(d, d)
        self.r += d
        self.angle += abs(dangle)
        self.n += 1

    def done(self):
        return self.angle >= 2 * math.pi * 1.05 and self.n >= 100

    def fit(self):
        a, b, d, e = np.linalg.solve(self.N, self.r)
        if a <= 0 or b <= 0:
            return None
        cx, cy = -d / (2 * a), -e / (2 * b)
        K = 1 + a * cx * cx + b * cy * cy
        sx, sy = math.sqrt(K / a), math.sqrt(K / b)     # ellipse semi-axes in gauss
        A = np.diag([sx, sy, (sx + sy) / 2])
        return {"A": A, "b": np.array([cx, cy, 0.0]), "dip": 0.0}
