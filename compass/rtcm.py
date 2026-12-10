"""RTCM3 MSM7 and broadcast-ephemeris decoding for the LC29H(AA) streams."""
from dataclasses import dataclass, field

C = 299792458.0
RANGE_MS = C * 1e-3
WEEK_MS = 604800 * 1000
L5_HZ = 1176.45e6

SYS = {1077: "G", 1097: "E", 1117: "J", 1127: "C"}
FREQ = {
    ("G", "1"): 1575.42e6, ("G", "2"): 1227.60e6, ("G", "5"): L5_HZ,
    ("J", "1"): 1575.42e6, ("J", "2"): 1227.60e6, ("J", "5"): L5_HZ,
    ("E", "1"): 1575.42e6, ("E", "5"): L5_HZ, ("E", "7"): 1207.14e6, ("E", "8"): 1191.795e6,
    ("E", "6"): 1278.75e6,
    ("C", "2"): 1561.098e6, ("C", "1"): 1575.42e6, ("C", "5"): L5_HZ, ("C", "7"): 1207.14e6,
    ("C", "6"): 1268.52e6, ("C", "8"): 1191.795e6,
}
# MSM signal-mask index (1-based, MSB first) -> RINEX code (as RTKLIB rtcm3.c msm_sig_*)
SIG = {
    "G": {2: "1C", 3: "1P", 4: "1W", 8: "2C", 9: "2P", 10: "2W", 15: "2S", 16: "2L", 17: "2X",
          22: "5I", 23: "5Q", 24: "5X", 30: "1S", 31: "1L", 32: "1X"},
    "J": {2: "1C", 15: "2S", 16: "2L", 17: "2X", 22: "5I", 23: "5Q", 24: "5X", 30: "1S", 31: "1L",
          32: "1X"},
    "E": {2: "1C", 3: "1A", 4: "1B", 5: "1X", 6: "1Z", 8: "6C", 9: "6A", 10: "6B", 11: "6X", 12: "6Z",
          14: "7I", 15: "7Q", 16: "7X", 18: "8I", 19: "8Q", 20: "8X", 22: "5I", 23: "5Q", 24: "5X"},
    "C": {2: "2I", 3: "2Q", 4: "2X", 8: "6I", 9: "6Q", 10: "6X", 14: "7I", 15: "7Q", 16: "7X",
          22: "5D", 23: "5P", 24: "5X", 25: "7D", 30: "1D", 31: "1P", 32: "1X"},
}


class Bits:
    """MSB-first bit reader over an RTCM3 payload."""

    def __init__(self, payload: bytes):
        self.v = int.from_bytes(payload, "big")
        self.n = len(payload) * 8
        self.pos = 0

    def u(self, k: int) -> int:
        self.pos += k
        return (self.v >> (self.n - self.pos)) & ((1 << k) - 1)

    def s(self, k: int) -> int:
        x = self.u(k)
        return x - (1 << k) if x >> (k - 1) else x


@dataclass
class SigObs:
    code: str            # RINEX code, e.g. "1C"
    freq_hz: float
    pr_m: float | None   # pseudorange (diagnostics only)
    cp_cyc: float | None  # carrier phase, cycles (same sign as range)
    cn0: float           # dB-Hz
    lock: int            # MSM7 extended lock-time indicator (0..1023); a decrease = slip
    half: bool           # half-cycle ambiguity unresolved


@dataclass
class MsmMsg:
    sys: str
    tow_ms: int          # GPS time of week, ms (BeiDou converted)
    multi: bool          # more MSM messages follow for this epoch
    sats: dict = field(default_factory=dict)   # "G05" -> [SigObs]


def decode_msm7(frame: bytes) -> MsmMsg | None:
    b = Bits(frame[3:-3])
    mt = b.u(12)
    sys = SYS.get(mt)
    if sys is None:
        return None
    b.u(12)                                   # reference station id
    tow = b.u(30)
    tow_ms = (tow + 14000) % WEEK_MS if sys == "C" else tow
    multi = bool(b.u(1))
    b.u(3); b.u(7); b.u(2); b.u(2); b.u(1); b.u(3)   # IODS, reserved, clk steer, ext clk, smooth, interval
    satmask, sigmask = b.u(64), b.u(32)
    sats = [i + 1 for i in range(64) if satmask >> (63 - i) & 1]
    sigs = [i + 1 for i in range(32) if sigmask >> (31 - i) & 1]
    ncell = len(sats) * len(sigs)
    if ncell > 64:
        return None
    cellmask = b.u(ncell) if ncell else 0
    pairs = [(s, g) for s in sats for g in sigs]
    cells = [pairs[k] for k in range(ncell) if cellmask >> (ncell - 1 - k) & 1]
    ns, nc = len(sats), len(cells)
    rint = [b.u(8) for _ in range(ns)]
    [b.u(4) for _ in range(ns)]               # extended satellite info
    rmod = [b.u(10) for _ in range(ns)]
    [b.s(14) for _ in range(ns)]              # rough phase-range rate
    fpr = [b.s(20) for _ in range(nc)]
    fcp = [b.s(24) for _ in range(nc)]
    lock = [b.u(10) for _ in range(nc)]
    half = [b.u(1) for _ in range(nc)]
    cnr = [b.u(10) for _ in range(nc)]
    [b.s(15) for _ in range(nc)]              # fine phase-range rate
    rough = {s: (None if rint[k] == 255 else rint[k] + rmod[k] / 1024.0) for k, s in enumerate(sats)}
    out: dict[str, list[SigObs]] = {}
    for k, (s, g) in enumerate(cells):
        code = SIG[sys].get(g)
        if code is None or rough[s] is None:
            continue
        f = FREQ.get((sys, code[0]))
        if f is None:
            continue
        pr = None if fpr[k] == -(1 << 19) else (rough[s] + fpr[k] * 2.0 ** -29) * RANGE_MS
        cp = None if fcp[k] == -(1 << 23) else (rough[s] + fcp[k] * 2.0 ** -31) * RANGE_MS * f / C
        out.setdefault(f"{sys}{s:02d}", []).append(
            SigObs(code, f, pr, cp, cnr[k] / 16.0, lock[k], bool(half[k])))
    return MsmMsg(sys, tow_ms, multi, out)
