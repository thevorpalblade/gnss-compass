"""SEARCH / TRACK / HOLD state machine producing Solution records."""
import math
from collections import deque
from dataclasses import asdict, dataclass, field

import numpy as np

from compass import geo
from compass.config import Config
from compass.epochs import LockMonitor, form_dd
from compass.fusion import aid as gyro
from compass.orbits import EphStore, geometry
from compass.rtcm import WEEK_MS
from compass.search import Grid, search, surface, surface_b
from compass.track import Tracker


@dataclass
class Solution:
    tow_ms: int
    state: str
    heading_deg: float | None = None
    roll_deg: float | None = None
    sigma_heading_deg: float | None = None
    sigma_roll_deg: float | None = None
    baseline_enu: list | None = None
    length_err_m: float | None = None
    n_dd: int = 0
    systems: list = field(default_factory=list)
    ratio: float | None = None
    flags: list = field(default_factory=list)

    def as_dict(self):
        return asdict(self)


def heading_roll(b, cfg) -> tuple:
    a, t = geo.azimuth_deg(b), geo.tilt_deg(b)
    if cfg.rover_side is None:
        return a, t
    if cfg.rover_side == "starboard":
        return (a - 90.0 - cfg.heading_offset_deg) % 360.0, -t
    return (a + 90.0 - cfg.heading_offset_deg) % 360.0, t


def _sigmas(b, cov):
    E, N, U = b
    H2 = E * E + N * N
    H = math.sqrt(H2)
    ja = np.array([N, -E, 0.0]) / H2
    jt = np.array([-E * U, -N * U, H2]) / (H * (H2 + U * U))
    return (math.degrees(math.sqrt(max(ja @ cov @ ja, 0.0))),
            math.degrees(math.sqrt(max(jt @ cov @ jt, 0.0))))


class Solver:
    def __init__(self, cfg: Config = Config(), store: EphStore | None = None):
        self.cfg = cfg
        self.store = store if store is not None else EphStore()
        self.grid = Grid(cfg)
        self.locks = LockMonitor()
        self.tracker = Tracker(cfg)
        self.llh = None
        self._to_search()

    def _to_search(self):
        self.state = "SEARCH"
        self.tracker.reset()
        self.stack = deque(maxlen=self.cfg.stack_k)
        self.agree: list = []
        self.fail = 0
        self.hold_since = None
        self.n_track = 0
        self.unconfirmed_since = None   # tow_ms an aided fix began; None once the unaided search agrees

    def reset(self):
        """Forget integers and lock history, e.g. after a gap in the data."""
        self.locks = LockMonitor()
        self._to_search()

    def _out(self, t, state, fit, n_dd, systems, ratio=None, flags=()):
        h, r = heading_roll(fit.b, self.cfg)
        sh, sr = _sigmas(fit.b, fit.cov)
        return Solution(t, state, h, r, sh, sr, [float(x) for x in fit.b],
                        float(fit.free_len - self.cfg.baseline_m), n_dd, list(systems), ratio, list(flags))

    def step(self, base, rover, geom=None, aid=None) -> Solution:
        """aid: optional compass.fusion.aid.StackAid; None keeps the unaided behaviour exactly."""
        t = base.tow_ms
        slipped = self.locks.update("base", base) | self.locks.update("rover", rover)
        if geom is None:
            self.llh = base.pos_llh or rover.pos_llh or self.llh
            if self.llh is None:
                return Solution(t, self.state, flags=["no-position"])
            geom = geometry(self.store, set(base.sats) & set(rover.sats), t, self.llh)
        dd = form_dd(base, rover, geom, self.cfg, slipped)
        pred = aid.predict(t) if aid is not None and hasattr(aid, "predict") else None
        if self.state in ("TRACK", "HOLD"):
            return self._track(dd, t, aid, pred)
        return self._search(dd, t, aid, pred)

    def _stacked(self, dd, t, aid):
        """The stack, with older epochs' surfaces re-evaluated on gyro-rotated candidates."""
        stack = list(self.stack)
        if aid is None or len(stack) < 2:
            return stack
        out = []
        for d, s in stack:
            if d is dd:
                out.append((d, s))
                continue
            B = aid.rotate(d.tow_ms, t, self.grid.B)
            out.append((d, s) if B is None else (d, surface_b(d, B)))   # no rotation yet: as unaided
        return out

    def _agreeing(self, t, aid) -> bool:
        c = self.cfg
        if aid is not None:
            b_now = self.agree[-1][1]
            az = [geo.azimuth_deg(b_now)]
            for tk, bk, _ in self.agree[:-1]:
                m = aid.rotate(tk, t, b_now[None, :])
                if m is None:
                    break
                # the current fix carried back to tk, compared with the fix found at tk
                az.append((geo.azimuth_deg(b_now) + geo.azimuth_deg(bk) - geo.azimuth_deg(m[0])) % 360.0)
            else:
                return geo.circ_spread(az) <= c.agree_deg
        return geo.circ_spread([geo.azimuth_deg(b) for _, b, _ in self.agree]) <= c.agree_deg

    def _search(self, dd, t, aid=None, pred=None):
        """The unaided (full-sphere) search first; with a prediction, a weak unaided solution the gyro
        disagrees with is refused, and with a usable prediction the windowed search is tried next."""
        c = self.cfg
        if len(dd) == 0:
            self.agree.clear()
            return Solution(t, "SEARCH", flags=["no-dd"])
        self.stack.append((dd, surface(dd, self.grid)))
        stacked = self._stacked(dd, t, aid)
        sr = search(stacked, c, self.grid)
        aided = False
        if (pred is not None and pred.usable and sr.accepted and sr.ratio < c.xcheck_ratio
                and gyro.outside(sr.fit.b, pred, c)):
            sr.accepted = False
            sr.reasons.append("gyro")
        if pred is not None and pred.usable and not sr.accepted:
            dds = gyro.screen_dd(dd, pred, c)
            if dds is not None:
                win = search(stacked[:-1] + [(dds, surface(dds, self.grid))], c, self.grid,
                             gyro.window(pred, c))
                if win.accepted and not gyro.outside(win.fit.b, pred, c):   # the fit can leave the window
                    sr, dd, aided = win, dds, True
        if not sr.accepted:
            self.agree.clear()
            return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems,
                            ratio=sr.ratio, flags=list(sr.reasons))
        self.agree = (self.agree + [(t, sr.fit.b, aided)])[-c.agree_n:]
        if len(self.agree) == c.agree_n and self._agreeing(t, aid):
            self.tracker.init(dd, sr.N)
            self.tracker.b = sr.fit.b
            self.state, self.n_track = "TRACK", 0
            flags = ["fixed"]
            if any(a for *_, a in self.agree):
                self.unconfirmed_since = t
                flags.append("unconfirmed")
            elif pred is not None and sr.ratio >= c.xcheck_ratio and gyro.outside(sr.fit.b, pred, c):
                flags.append("aid-disagree")      # a strong unaided fix the filter's heading disagrees with
            return self._out(t, "TRACK", sr.fit, sr.n_dd, sr.systems, sr.ratio, flags)
        return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems, ratio=sr.ratio,
                        flags=["agreeing"] + (["aided"] if aided else []))

    def _confirm(self, dd, t, aid, fit):
        """An aided track: the unaided search confirms it, contradicts it, or times out. Returns the flag."""
        c = self.cfg
        self.stack.append((dd, surface(dd, self.grid)))
        sr = search(self._stacked(dd, t, aid), c, self.grid)
        if sr.accepted:
            if geo.angdiff(geo.azimuth_deg(sr.fit.b), geo.azimuth_deg(fit.b)) <= c.agree_deg:
                self.unconfirmed_since = None
                return "confirmed"
            return "confirm-disagree"
        if (t - self.unconfirmed_since) % WEEK_MS > c.aid_confirm_s * 1000:
            return "unconfirmed-timeout"
        return "unconfirmed"

    def _track(self, dd, t, aid=None, pred=None):
        c = self.cfg
        tr = self.tracker.step(dd, pred if pred is not None and pred.usable else None)
        if tr.ok:
            self.state, self.fail, self.hold_since = "TRACK", 0, None
            self.n_track += 1
            extra = ["aid-mismatch"] if tr.aid_mismatch else []
            if self.unconfirmed_since is not None:
                how = self._confirm(dd, t, aid, tr.fit)
                if how in ("confirm-disagree", "unconfirmed-timeout"):
                    self._to_search()
                    return Solution(t, "SEARCH", flags=[how])
                extra.append(how)
            elif self.n_track % c.xcheck_every == 0:
                sr = search([(dd, surface(dd, self.grid))], c, self.grid)
                if (sr.accepted and sr.ratio >= c.xcheck_ratio and
                        geo.angdiff(geo.azimuth_deg(sr.fit.b), geo.azimuth_deg(tr.fit.b)) > c.xcheck_deg):
                    self._to_search()
                    return Solution(t, "SEARCH", flags=["xcheck-disagree"])
            flags = (["refixed:" + ",".join(tr.refixed)] if tr.refixed else []) + \
                    (["slipped:" + ",".join(tr.slipped)] if tr.slipped else [])
            return self._out(t, "TRACK", tr.fit, tr.n_used, tr.systems, flags=flags + extra)
        if tr.reason == "few":
            self.state = "HOLD"
            if self.hold_since is None:
                self.hold_since = t
            if (t - self.hold_since) % WEEK_MS > c.hold_timeout_s * 1000:
                self._to_search()
                return Solution(t, "SEARCH", flags=["hold-timeout"])
            return Solution(t, "HOLD", n_dd=tr.n_used, flags=["few"])
        self.fail += 1
        if self.fail >= 2:
            self._to_search()
            return Solution(t, "SEARCH", flags=["track-failed", tr.reason])
        return Solution(t, "TRACK", n_dd=tr.n_used, flags=["invalid", tr.reason])
