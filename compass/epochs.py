"""Lock monitoring and within-system double differences per frequency."""
from dataclasses import dataclass, field, replace

import numpy as np

from compass.rtcm import C

# one signal per (system, frequency); first match wins
PREFER = ["1C", "1X", "2I", "1P", "5Q", "5X", "5I", "5P", "5D"]


class LockMonitor:
    def __init__(self):
        self.last: dict[tuple, int] = {}

    def update(self, role: str, ep) -> set:
        out = set()
        for sat, obs in ep.sats.items():
            for o in obs:
                key = (role, sat, o.code)
                prev = self.last.get(key)
                if prev is not None and o.lock < prev:
                    out.add((sat, o.code))
                self.last[key] = o.lock
        return out


@dataclass
class DDSet:
    tow_ms: int
    sat: list = field(default_factory=list)
    ref: list = field(default_factory=list)
    sys: list = field(default_factory=list)
    freq: np.ndarray = field(default_factory=lambda: np.zeros(0))
    lam: np.ndarray = field(default_factory=lambda: np.zeros(0))
    u: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))
    phi: np.ndarray = field(default_factory=lambda: np.zeros(0))
    el: np.ndarray = field(default_factory=lambda: np.zeros(0))
    slip: np.ndarray = field(default_factory=lambda: np.zeros(0, bool))

    def __len__(self):
        return len(self.sat)

    def subset(self, idx) -> "DDSet":
        idx = list(idx)
        return DDSet(self.tow_ms, [self.sat[i] for i in idx], [self.ref[i] for i in idx],
                     [self.sys[i] for i in idx], self.freq[idx], self.lam[idx], self.u[idx],
                     self.phi[idx], self.el[idx], self.slip[idx])

    def rereference(self, sys: str, freq: float, new_ref: str) -> "DDSet":
        """Express the (sys, freq) group relative to new_ref (one of its row satellites)."""
        grp = [k for k in range(len(self)) if self.sys[k] == sys and self.freq[k] == freq]
        kn = next(k for k in grp if self.sat[k] == new_ref)
        old = self.ref[kn]
        out = replace(self, sat=list(self.sat), ref=list(self.ref), u=self.u.copy(),
                      phi=self.phi.copy(), slip=self.slip.copy(), el=self.el.copy())
        u_n, phi_n = self.u[kn].copy(), self.phi[kn]
        for k in grp:
            out.ref[k] = new_ref
            if k == kn:   # this row becomes (old_ref - new_ref); its el is left as is
                out.sat[k], out.u[k], out.phi[k] = old, -u_n, -phi_n
            else:
                out.u[k] = self.u[k] - u_n
                out.phi[k] = self.phi[k] - phi_n
        return out


def form_dd(base, rover, geom: dict, cfg, slipped=frozenset()) -> "DDSet":
    groups: dict[tuple, list] = {}
    for sat in sorted(set(base.sats) & set(rover.sats) & set(geom)):
        e, el = geom[sat]
        if el < cfg.elev_mask_deg:
            continue
        ob = {o.code: o for o in base.sats[sat]}
        orv = {o.code: o for o in rover.sats[sat]}
        chosen: dict[float, tuple] = {}
        for code in PREFER:
            a, b = ob.get(code), orv.get(code)
            if not a or not b or a.cp_cyc is None or b.cp_cyc is None or a.half or b.half:
                continue
            if min(a.cn0, b.cn0) < cfg.cn0_mask or a.freq_hz in chosen:
                continue
            chosen[a.freq_hz] = (code, b.cp_cyc - a.cp_cyc)
        for f, (code, sd) in chosen.items():
            groups.setdefault((sat[0], f), []).append((sat, code, sd, e, el))
    rows = []
    for (sysc, f), g in groups.items():
        if len(g) < 2:
            continue
        clean = [x for x in g if (x[0], x[1]) not in slipped] or g
        ref = max(clean, key=lambda x: x[4])
        for sat, code, sd, e, el in g:
            if sat == ref[0]:
                continue
            rows.append((sat, ref[0], sysc, f, C / f, -(e - ref[3]), sd - ref[2], el,
                         (sat, code) in slipped or (ref[0], ref[1]) in slipped))
    if not rows:
        return DDSet(base.tow_ms)
    cols = list(zip(*rows))
    return DDSet(base.tow_ms, list(cols[0]), list(cols[1]), list(cols[2]), np.array(cols[3]),
                 np.array(cols[4]), np.array(cols[5]), np.array(cols[6]), np.array(cols[7]),
                 np.array(cols[8], bool))
