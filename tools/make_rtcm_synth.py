#!/usr/bin/env python3
"""A synthetic receiver pair as raw byte streams: base.rtcm3 and rover.rtcm3 (RTCM3 MSM7 + broadcast
ephemerides + NMEA GGA/RMC, as the LC29H(AA) sends them) and meta.json, for a made-up sky over a made-up place
(open Atlantic; no recording involved), so the C pipeline from raw bytes can be tested and benchmarked with
files that may be committed.

The orbits are random but plausible Keplerian elements, encoded with the same field specs compass.rtcm decodes;
ranges come from the decoded ephemerides (compass.orbits.sat_ecef), as the solver will compute them. Events
along the way exercise the paths of the pipeline: no position for the first epochs, a GPS satellite flagged
unhealthy, a BeiDou GEO (never used), a new ephemeris (new toe and IODE) part way, and a loss of lock (the
lock-time indicator drops) on one rover signal.

    tools/make_rtcm_synth.py [--out tests/vectors/stream_synth] [--epochs 40]
"""
import argparse, json, math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tools"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import gnsslog  # noqa: E402
from compass import rtcm  # noqa: E402
from compass.orbits import enu_matrix, llh_to_ecef, sat_ecef  # noqa: E402

LLH = (12.5, -30.0, 15.0)              # open Atlantic: clearly not a recording site
GEOID = 25.0                           # GGA geoid separation; ellipsoidal height = altitude + this
BASELINE_ENU = 0.893 * np.array([math.sin(math.radians(352.7)) * math.cos(math.radians(-4.0)),
                                 math.cos(math.radians(352.7)) * math.cos(math.radians(-4.0)),
                                 math.sin(math.radians(-4.0))])
T0 = 200000                            # GPS seconds of week of the first epoch
WEEK = 2400
SIGS = {"G": [("1C", 2), ("5Q", 23)], "E": [("1C", 2), ("5Q", 23)], "C": [("2I", 2), ("5P", 23)]}
MT = {"G": 1077, "E": 1097, "C": 1127}
EPH = {"G": (1019, rtcm._GPS1019), "E": (1046, rtcm._GAL1046), "C": (1042, rtcm._BDS1042)}
SQRTA = {"G": 5153.7, "E": 5440.6, "C": 5282.6}
TOE_STEP = {"G": 16, "E": 60, "C": 8}


class BitWriter:
    def __init__(self):
        self.v, self.n = 0, 0

    def put(self, bits, x):
        x = int(x)
        if x < 0:
            x += 1 << bits
        assert 0 <= x < (1 << bits), (bits, x)
        self.v = self.v << bits | x
        self.n += bits

    def payload(self):
        pad = -self.n % 8
        return (self.v << pad).to_bytes((self.n + pad) // 8, "big")


def frame(payload: bytes) -> bytes:
    head = bytes([0xD3, len(payload) >> 8 & 3, len(payload) & 0xFF]) + payload
    return head + gnsslog.crc24q(head).to_bytes(3, "big")


def encode_eph(sys, el):
    """el: field name -> value (scaled units); returns the frame and the Eph it decodes to."""
    mt, spec = EPH[sys]
    w = BitWriter()
    w.put(12, mt)
    for name, bits, signed, scale in spec:
        x = 0 if name is None else round(el[name] / scale)
        x = max(0, min(x, (1 << bits) - 1)) if not signed else max(-(1 << (bits - 1)), min(x, (1 << (bits - 1)) - 1))
        w.put(bits, x)
    fr = frame(w.payload())
    eph = rtcm.decode_eph(fr)
    assert eph is not None
    return fr, eph


def elements(rng, sys, prn, toe, iode):
    return {"prn": prn, "week": WEEK % (1 << (13 if sys == "C" else 12 if sys == "E" else 10)), "iode": iode,
            "idot": rng.normal(0, 1e-10), "toc": toe, "af2": 0.0, "af1": 0.0, "af0": 0.0,
            "crs": rng.normal(0, 50), "dn": 4.5e-9, "M0": rng.uniform(-math.pi, math.pi),
            "cuc": rng.normal(0, 2e-6), "e": rng.uniform(0.001, 0.02), "cus": rng.normal(0, 2e-6),
            "sqrtA": SQRTA[sys], "toe": toe, "cic": rng.normal(0, 1e-7),
            "omega0": rng.uniform(-math.pi, math.pi), "cis": rng.normal(0, 1e-7), "i0": rng.uniform(0.94, 0.98),
            "crc": rng.normal(200, 50), "omega": rng.uniform(-math.pi, math.pi), "omegadot": -8e-9,
            "health": 0}


def sky(rng):
    """Per system 6 satellites above 15 deg at T0, plus a GPS one flagged unhealthy; and a BeiDou GEO (prn 3)."""
    rx = llh_to_ecef(*LLH)
    R = enu_matrix(LLH[0], LLH[1])
    sats = {}
    for sys in "GEC":
        prn, want = 6, 7 if sys == "G" else 6
        while sum(s[0] == sys for s in sats) < want:
            prn += 1
            toe = (T0 - (14 if sys == "C" else 0)) // TOE_STEP[sys] * TOE_STEP[sys]
            for _ in range(200):                       # elements that put it in view
                el = elements(rng, sys, prn, toe, prn % 32)
                fr, eph = encode_eph(sys, el)
                d = sat_ecef(eph, T0) - rx
                up = (R @ (d / np.linalg.norm(d)))[2]
                if up > math.sin(math.radians(15)):
                    break
            else:
                continue
            if sys == "G" and sum(s[0] == "G" for s in sats) == 6:
                el["health"] = 1
                fr, eph = encode_eph(sys, el)
            sats[f"{sys}{prn:02d}"] = {"el": el, "frames": [fr], "ephs": [eph]}
    geo = elements(rng, "C", 3, (T0 - 14) // 8 * 8, 1)
    fr, eph = encode_eph("C", geo)
    sats["C03"] = {"el": geo, "frames": [fr], "ephs": [eph]}
    return sats


def msm7(sys, tow_ms, multi, cells):
    """cells: [(prn, sig id, phase-range ms, lock, cnr)]; one per (prn, signal) present."""
    prns = sorted({c[0] for c in cells})
    sigs = sorted({c[1] for c in cells})
    have = {(c[0], c[1]): c for c in cells}
    w = BitWriter()
    w.put(12, MT[sys])
    w.put(12, 0)
    w.put(30, ((tow_ms - 14000) % rtcm.WEEK_MS) if sys == "C" else tow_ms)
    w.put(1, multi)
    w.put(3 + 7 + 2 + 2 + 1 + 3, 0)
    w.put(64, sum(1 << (64 - p) for p in prns))
    w.put(32, sum(1 << (32 - g) for g in sigs))
    mask = [(p, g) in have for p in prns for g in sigs]
    w.put(len(mask), sum(1 << (len(mask) - 1 - k) for k, m in enumerate(mask) if m))
    rough = {}
    for p in prns:
        phr = min(have[(p, g)][2] for g in sigs if (p, g) in have)
        rough[p] = math.floor(phr * 1024) / 1024
    for p in prns:
        w.put(8, int(rough[p]))
    for p in prns:
        w.put(4, 0)
    for p in prns:
        w.put(10, round((rough[p] - int(rough[p])) * 1024))
    for p in prns:
        w.put(14, 0)
    order = [have[(p, g)] for p in prns for g in sigs if (p, g) in have]
    for c in order:
        w.put(20, 0)                                   # fine pseudorange
    for c in order:
        w.put(24, round((c[2] - rough[c[0]]) * 2 ** 31))
    for c in order:
        w.put(10, c[3])
    for c in order:
        w.put(1, 0)
    for c in order:
        w.put(10, c[4])
    for c in order:
        w.put(15, 0)
    return frame(w.payload())


def nmea(tow_s, with_fix):
    hh, mm, ss = int(tow_s // 3600) % 24, int(tow_s // 60) % 60, tow_s % 60
    t = f"{hh:02d}{mm:02d}{ss:05.2f}"
    lat, lon = abs(LLH[0]), abs(LLH[1])
    la = f"{int(lat):02d}{(lat - int(lat)) * 60:010.7f}"
    lo = f"{int(lon):03d}{(lon - int(lon)) * 60:010.7f}"
    ns, ew = "N" if LLH[0] >= 0 else "S", "E" if LLH[1] >= 0 else "W"
    q = 1 if with_fix else 0
    gga = gnsslog.nmea(f"GNGGA,{t},{la},{ns},{lo},{ew},{q},12,0.8,{LLH[2] - GEOID:.3f},M,{GEOID:.3f},M,,")
    rmc = gnsslog.nmea(f"GNRMC,{t},A,{la},{ns},{lo},{ew},0.0,0.0,150426,,,A,V")
    return gga + rmc


def make(out: pathlib.Path, n_epochs: int, seed: int = 5):
    rng = np.random.default_rng(seed)
    sats = sky(rng)
    rx = {"base": llh_to_ecef(*LLH)}
    rx["rover"] = rx["base"] + enu_matrix(LLH[0], LLH[1]).T @ BASELINE_ENU
    amb = {(s, code, role): int(rng.integers(-500, 500)) for s in sats for code, _ in SIGS[s[0]]
           for role in rx}
    clock = {"base": 1234.5, "rover": -876.25}       # receiver clock terms, metres (cancel in double differences)
    renew = sorted(s for s in sats if s[0] == "E")[1]
    slip = (sorted(s for s in sats if s[0] == "G")[2], "1C")
    streams = {r: bytearray() for r in rx}
    for k in range(n_epochs):
        tow_s = T0 + k
        if k == n_epochs // 2:                       # a new ephemeris (next toe, new IODE): nearest from here on
            el = dict(sats[renew]["el"], toe=sats[renew]["el"]["toe"] + 60, iode=sats[renew]["el"]["iode"] + 1)
            fr, eph = encode_eph("E", el)
            sats[renew]["frames"].append(fr)
            sats[renew]["ephs"].append(eph)
        for role in rx:
            s = streams[role]
            s += nmea(tow_s - 1, with_fix=k >= 2)    # the position arrives from the third epoch
            if k % 10 == 0 or k == n_epochs // 2:
                for sat in sorted(sats):
                    s += sats[sat]["frames"][-1]
            for i, sys in enumerate("GEC"):
                cells = []
                for sat in sorted(x for x in sats if x[0] == sys):
                    eph = sats[sat]["ephs"][-1]
                    rho = np.linalg.norm(sat_ecef(eph, tow_s) - rx[role])
                    for code, sig in SIGS[sys]:
                        f = rtcm.FREQ[(sys, code[0])]
                        lam = rtcm.C / f
                        cyc = (rho + clock[role]) / lam + amb[(sat, code, role)] + rng.normal(0, 0.004)
                        lock = 100 + k
                        if role == "rover" and (sat, code) == slip and k >= 25:
                            lock = k - 25                # the receiver lost lock at k = 25: indicator restarts
                            cyc += 17
                        cells.append((int(sat[1:]), sig, cyc * lam / rtcm.RANGE_MS, min(lock, 1023), 45 * 16))
                s += msm7(sys, tow_s * 1000, int(i < 2), cells)
    out.mkdir(parents=True, exist_ok=True)
    for role, s in streams.items():
        (out / f"{role}.rtcm3").write_bytes(bytes(s))
    az = math.degrees(math.atan2(BASELINE_ENU[0], BASELINE_ENU[1])) % 360
    (out / "meta.json").write_text(json.dumps({
        "description": "synthetic receiver pair (tools/make_rtcm_synth.py): made-up orbits over a made-up place",
        "truth": {"heading_deg": round(az, 3), "heading_tol_deg": 1.0}}, indent=1) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=pathlib.Path, default=ROOT / "tests/vectors/stream_synth")
    ap.add_argument("--epochs", type=int, default=40)
    a = ap.parse_args()
    make(a.out, a.epochs)


if __name__ == "__main__":
    main()
