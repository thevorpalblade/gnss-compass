"""TRACK mode: per-epoch fixed-integer baseline, slip detection and repair by rounding."""
from dataclasses import dataclass, field

import numpy as np

from compass.fusion.aid import off_carried
from compass.lsq import Fit, solve_baseline
from compass.rtcm import L5_HZ
from compass.validate import check


@dataclass
class TrackResult:
    ok: bool
    fit: Fit | None = None
    n_used: int = 0
    systems: list = field(default_factory=list)
    slipped: list = field(default_factory=list)
    refixed: list = field(default_factory=list)
    reason: str = ""
    aid_mismatch: bool = False      # most carried integers disagreed with the prediction: it was ignored


class Tracker:
    def __init__(self, cfg):
        self.cfg = cfg
        self.M: dict[tuple, int] = {}
        self.gf: dict[tuple, float] = {}
        self.b = None

    def reset(self):
        self.M.clear()
        self.gf.clear()
        self.b = None

    def init(self, dd, N):
        self.reset()
        for k in range(len(dd)):
            g = (dd.sys[k], float(dd.freq[k]))
            self.M[(g, dd.ref[k])] = 0
            self.M[(g, dd.sat[k])] = int(N[k])

    # -- helpers ---------------------------------------------------------
    def _g(self, dd, k):
        return (dd.sys[k], float(dd.freq[k]))

    def _known(self, dd, k):
        g = self._g(dd, k)
        return (g, dd.sat[k]) in self.M and (g, dd.ref[k]) in self.M

    def _N(self, dd, k):
        g = self._g(dd, k)
        return self.M[(g, dd.sat[k])] - self.M[(g, dd.ref[k])]

    def _drop(self, dd, k, slipped):
        if self.M.pop((self._g(dd, k), dd.sat[k]), None) is not None:
            slipped.append(dd.sat[k])

    def _gf_check(self, dd, slipped):
        new = {}
        for k in range(len(dd)):
            if dd.freq[k] == L5_HZ:
                continue
            for j in range(len(dd)):
                if (dd.freq[j] == L5_HZ and dd.sys[j] == dd.sys[k] and dd.sat[j] == dd.sat[k]
                        and dd.ref[j] == dd.ref[k]):
                    key = (dd.sys[k], dd.sat[k], dd.ref[k])
                    gf = dd.lam[k] * dd.phi[k] - dd.lam[j] * dd.phi[j]
                    prev = self.gf.get(key)
                    if prev is not None and abs(gf - prev) > self.cfg.gf_jump_m:
                        self._drop(dd, k, slipped)
                        self._drop(dd, j, slipped)
                    new[key] = gf
        self.gf = new

    def _rebase(self, dd):
        for g in sorted({self._g(dd, k) for k in range(len(dd))}):
            rows = [k for k in range(len(dd)) if self._g(dd, k) == g]
            if (g, dd.ref[rows[0]]) in self.M:
                continue
            cand = [k for k in rows if (g, dd.sat[k]) in self.M]
            if cand:
                best = max(cand, key=lambda k: dd.el[k])
                dd = dd.rereference(g[0], dd.freq[best], dd.sat[best])
        return dd

    def _solve(self, dd, rows):
        N = np.array([self._N(dd, k) for k in rows])
        c = self.cfg
        return solve_baseline(dd.u[rows], dd.lam[rows], dd.phi[rows] - N, c.baseline_m,
                              c.sigma_phase_cyc, c.sigma_len_m, b0=self.b)

    # -- main --------------------------------------------------------------
    def _pred_check(self, dd, pred, slipped) -> bool:
        """Per-epoch slip check against the gyro's predicted baseline (covers GLONASS and half cycles).
        Returns True when the prediction disagreed with most integers and was ignored."""
        rows = [k for k in range(len(dd)) if self._known(dd, k)]
        if not rows:
            return False
        b = pred.b_enu * self.cfg.baseline_m
        x = np.array([dd.phi[k] - self._N(dd, k) - dd.u[k] @ b / dd.lam[k] for k in rows])
        bad = off_carried(x, pred, self.cfg, dd.lam[rows])
        if bad is None:
            return True
        for k, is_bad in zip(rows, bad):
            if is_bad:
                self._drop(dd, k, slipped)
        return False

    def step(self, dd, pred=None) -> TrackResult:
        """pred: optional usable compass.fusion.aid.Prediction for the per-epoch slip check."""
        c = self.cfg
        slipped: list = []
        for k in np.nonzero(dd.slip)[0]:
            self._drop(dd, int(k), slipped)
        self._gf_check(dd, slipped)
        dd = self._rebase(dd)
        mismatch = self._pred_check(dd, pred, slipped) if pred is not None else False
        rows = [k for k in range(len(dd)) if self._known(dd, k)]
        fit = None
        while len(rows) >= c.hold_min_sats:
            fit = self._solve(dd, rows)
            w = int(np.argmax(np.abs(fit.res)))
            if abs(fit.res[w]) <= c.res_slip_cyc:
                break
            self._drop(dd, rows.pop(w), slipped)
            fit = None
        if fit is None:
            return TrackResult(False, n_used=len(rows), slipped=slipped, reason="few", aid_mismatch=mismatch)
        refixed = []
        for k in range(len(dd)):
            g = self._g(dd, k)
            if k in rows or (g, dd.ref[k]) not in self.M:
                continue
            x = dd.phi[k] - dd.u[k] @ fit.b / dd.lam[k]
            nk = round(x)
            if abs(x - nk) <= c.refix_res_max_cyc:
                self.M[(g, dd.sat[k])] = self.M[(g, dd.ref[k])] + int(nk)
                rows.append(k)
                refixed.append(dd.sat[k])
        if refixed:
            fit = self._solve(dd, rows)
        self.b = fit.b
        systems = sorted({dd.sys[k] for k in rows})
        fails = check(fit, systems, c, c.hold_min_sats)
        return TrackResult(not fails, fit, len(rows), systems, slipped, refixed, ",".join(fails), mismatch)
