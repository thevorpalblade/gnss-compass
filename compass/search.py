"""Code-free sphere search (Li, Cui, Zhao, Lu 2018, Sensors 18:2114).

Li's weight |e_j - e_i| cancels against the 1/|e_j - e_i| in the distance to the circle
plane, so the score is the plain fractional residual in cycles.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from compass.lsq import Fit, solve_baseline
from compass.validate import check


class Grid:
    def __init__(self, cfg):
        self.az = np.arange(0.0, 360.0, cfg.grid_step_deg)
        self.tilt = np.arange(-cfg.max_tilt_deg, cfg.max_tilt_deg + 1e-9, cfg.grid_step_deg)
        A, T = np.meshgrid(np.radians(self.az), np.radians(self.tilt), indexing="ij")
        self.shape = A.shape
        self.B = cfg.baseline_m * np.stack(
            [np.cos(T) * np.sin(A), np.cos(T) * np.cos(A), np.sin(T)], -1).reshape(-1, 3)


def surface(dd, grid) -> np.ndarray:
    return surface_b(dd, grid.B)


def surface_b(dd, B) -> np.ndarray:
    """Mean squared fractional residual for each candidate baseline in B (n x 3, ENU)."""
    if len(dd) == 0:
        return np.zeros(len(B))
    x = dd.phi[None, :] - B @ (dd.u / dd.lam[:, None]).T
    rem = x - np.round(x)
    return np.mean(rem ** 2, axis=1)


def minima(s2d) -> np.ndarray:
    pad = np.pad(s2d, ((0, 0), (1, 1)), constant_values=np.inf)
    n_t = s2d.shape[1]
    is_min = np.ones(s2d.shape, bool)
    for da in (-1, 0, 1):
        for dt in (-1, 0, 1):
            if da == 0 and dt == 0:
                continue
            nb = np.roll(pad, da, axis=0)[:, 1 + dt:1 + dt + n_t]
            is_min &= s2d <= nb
    idx = np.argwhere(is_min)
    return idx[np.argsort(s2d[is_min], kind="stable")]


@dataclass
class SearchResult:
    accepted: bool
    fit: Fit | None = None
    N: np.ndarray | None = None
    ratio: float = 0.0
    n_dd: int = 0
    systems: list = field(default_factory=list)
    reasons: list = field(default_factory=list)


def _angle(a, b):
    c = float(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def window_mask(grid, window) -> np.ndarray:
    """Candidates within (az, tilt, half-width az, half-width tilt), degrees."""
    az, tl, ha, ht = window
    da = np.abs((grid.az - az + 180.0) % 360.0 - 180.0) <= ha
    return np.outer(da, np.abs(grid.tilt - tl) <= ht).ravel()


@dataclass
class Rank:
    i1: tuple               # (azimuth index, tilt index) of the best candidate
    s1: float               # its rms fractional residual, cycles
    s2: float | None        # the best local minimum more than 2 grid steps from it, or None
    ratio: float            # s2 / s1 (inf without s2)


def stack_agrees(surfs, cfg) -> bool:
    """Whether the epochs agree enough to be stacked; else the current one is used alone (turning smears the stack).
    Every epoch is asked about the stack's best cell: is it within stack_agree_ratio (rms) of the epoch's own
    minimum? An epoch whose own best is a near-tie between two far cells agrees, where comparing the epochs' best
    azimuths flipped on its noise; an epoch with a clearly better cell elsewhere does not."""
    c = int(np.argmin(np.mean(surfs, axis=0)))
    lim = cfg.stack_agree_ratio ** 2                 # the surfaces are mean squares; the ratio is of rms
    return all(float(s[c]) <= lim * max(float(np.min(s)), 1e-12) for s in surfs)


def rank(surfs, cfg, grid, window=None) -> Rank | None:
    """The stacked surface's best candidate and its ratio; None when the window leaves no candidate.
    firmware/fusion/fx_search.c implements the same ranking."""
    if window is not None:
        m = window_mask(grid, window)
        surfs = [np.where(m, s, np.inf) for s in surfs]
    if len(surfs) > 1 and not stack_agrees(surfs, cfg):
        surfs = surfs[-1:]
    s = np.sqrt(np.mean(surfs, axis=0)).reshape(grid.shape)
    mins = minima(s)
    mins = mins[np.isfinite(s[mins[:, 0], mins[:, 1]])]
    if len(mins) == 0:
        return None
    i1 = (int(mins[0][0]), int(mins[0][1]))
    b1 = grid.B[np.ravel_multi_index(i1, grid.shape)]
    s1, s2 = float(s[i1]), None
    for m in mins[1:]:
        bm = grid.B[np.ravel_multi_index(tuple(m), grid.shape)]
        if _angle(b1, bm) > 2 * cfg.grid_step_deg + 1e-6:     # margin: exactly 2 steps is not far
            s2 = float(s[tuple(m)])
            break
    return Rank(i1, s1, s2, float("inf") if s2 is None else s2 / max(s1, 1e-9))


def search(stack, cfg, grid, window=None) -> SearchResult:
    """window: optional (az, tilt, half-width az, half-width tilt) in degrees; only candidates inside it
    are considered, and the ratio test is among them."""
    dd = stack[-1][0]
    systems = sorted(set(dd.sys))
    if len(dd) < cfg.min_dd:
        return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["count"])
    r = rank([s for _, s in stack], cfg, grid, window)
    if r is None:
        return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["window"])
    ratio = r.ratio
    b, fit, N = grid.B[np.ravel_multi_index(r.i1, grid.shape)], None, None
    for _ in range(2):
        N = np.round(dd.phi - dd.u @ b / dd.lam)
        fit = solve_baseline(dd.u, dd.lam, dd.phi - N, cfg.baseline_m, cfg.sigma_phase_cyc,
                             cfg.sigma_len_m, b0=b)
        b = fit.b
    reasons = check(fit, systems, cfg, cfg.min_dd)
    if ratio < cfg.ratio_min:
        reasons.append("ratio")
    return SearchResult(not reasons, fit, N.astype(int), ratio, len(dd), systems, reasons)
