"""Screening of GNSS fixes before they reach the filter, and a windowed consistency check.

Gates after Zhu et al. 2019 (Table IV: heading sigma, baseline length); the per-fix chi-square gate lives in
the filter. The windowed check after Yoder & Humphreys 2022 (section IV-D): a run of accepted fixes whose
normalised innovations are jointly too large means the filter has taken a wrong turn, so its heading is reset."""
from collections import deque
from statistics import NormalDist


def chi2_threshold(dof: int, p: float) -> float:
    """Upper p-quantile of chi-square with dof degrees of freedom (Wilson-Hilferty; exact for 2 dof)."""
    if dof == 2:
        import math
        return -2.0 * math.log(p)
    z = NormalDist().inv_cdf(1.0 - p)
    a = 2.0 / (9.0 * dof)
    return dof * (1.0 - a + z * a ** 0.5) ** 3


def fix_problem(sol, max_sigma_deg=4.0, max_len_err_m=0.06):
    """Why a solver Solution may not be used as a filter measurement, or None if it may."""
    if sol.state != "TRACK" or sol.baseline_enu is None or sol.sigma_heading_deg is None:
        return "no-fix"
    if sol.sigma_heading_deg > max_sigma_deg or (sol.sigma_roll_deg or 0.0) > max_sigma_deg:
        return "sigma"
    if sol.length_err_m is not None and abs(sol.length_err_m) > max_len_err_m:
        return "length"
    return None


class WindowCheck:
    """Sum of the last n accepted fixes' NIS (2 dof each) against chi-square(2n) at probability p."""

    def __init__(self, n=10, p=1e-4):
        self.n = n
        self.limit = chi2_threshold(2 * n, p)
        self.nis: deque = deque(maxlen=n)

    def add(self, nis: float) -> bool:
        """Record an accepted fix; True when the window is full and inconsistent (then it clears)."""
        self.nis.append(nis)
        if len(self.nis) == self.n and sum(self.nis) > self.limit:
            self.nis.clear()
            return True
        return False

    def clear(self):
        self.nis.clear()
