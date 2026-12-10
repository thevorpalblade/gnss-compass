"""Weighted least squares for the baseline with fixed integers and a length pseudo-observation."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Fit:
    b: np.ndarray
    cov: np.ndarray
    res: np.ndarray        # phase residuals, cycles
    free_len: float        # |b| of the unconstrained solution


def solve_baseline(u, lam, y, L, sigma_phase, sigma_len, b0=None, iters=8) -> Fit:
    A = np.asarray(u) / np.asarray(lam)[:, None]
    y = np.asarray(y, float)
    b_free = np.linalg.lstsq(A, y, rcond=None)[0]
    b = np.array(b0, float) if b0 is not None else b_free.copy()
    if not np.all(np.isfinite(b)) or np.linalg.norm(b) < 1e-6:
        b = np.array([0.0, L, 0.0])
    for _ in range(iters):
        nb = np.linalg.norm(b)
        H = np.vstack([A / sigma_phase, (b / nb)[None, :] / sigma_len])
        r = np.concatenate([(y - A @ b) / sigma_phase, [(L - nb) / sigma_len]])
        db = np.linalg.lstsq(H, r, rcond=None)[0]
        b = b + db
        if np.linalg.norm(db) < 1e-8:
            break
    nb = np.linalg.norm(b)
    H = np.vstack([A / sigma_phase, (b / nb)[None, :] / sigma_len])
    return Fit(b, np.linalg.inv(H.T @ H), y - A @ b, float(np.linalg.norm(b_free)))
