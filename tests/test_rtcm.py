import pathlib, subprocess, sys

import pytest

import gnsslog
from compass import geo, rtcm

ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-09_static-north_2min"
needs_rtklib = pytest.mark.skipif(
    not (ROOT / "third_party/RTKLIB/app/consapp/convbin/gcc/convbin").exists(),
    reason="run scripts/build_rtklib.sh")


def test_bits_unsigned_and_signed():
    b = rtcm.Bits(bytes([0b10110000, 0xFF]))
    assert b.u(1) == 1
    assert b.s(3) == 3           # bits 011
    assert b.u(4) == 0           # bits 0000
    assert b.u(8) == 0xFF
    b = rtcm.Bits(bytes([0b11100000]))
    assert b.s(3) == -1          # bits 111
    assert b.u(5) == 0


def test_geo_helpers():
    assert geo.azimuth_deg([0.0, 1.0, 0.0]) == pytest.approx(0.0)
    assert geo.azimuth_deg([1.0, 0.0, 0.0]) == pytest.approx(90.0)
    assert geo.azimuth_deg([-1.0, -1.0, 0.0]) == pytest.approx(225.0)
    assert geo.tilt_deg([0.0, 1.0, 1.0]) == pytest.approx(45.0)
    assert geo.angdiff(350, 10) == pytest.approx(20)
    assert geo.circ_spread([359, 1, 2]) == pytest.approx(3)
    assert geo.circ_median([358, 359, 1, 2, 3]) == pytest.approx(1, abs=1e-9)


def test_decode_msm7_structure_on_real_data():
    raw = (DS / "base.rtcm3").read_bytes()
    msgs = [rtcm.decode_msm7(fr) for _, mt, fr in gnsslog.iter_frames(raw) if mt in (1077, 1097, 1117, 1127)]
    msgs = [m for m in msgs if m]
    assert {m.sys for m in msgs} >= {"G", "E", "C"}
    g = next(m for m in msgs if m.sys == "G" and m.sats)
    codes = {o.code for obs in g.sats.values() for o in obs}
    assert codes <= {"1C", "5Q"} and "1C" in codes
    c = next(m for m in msgs if m.sys == "C" and m.sats)
    assert {o.code for obs in c.sats.values() for o in obs} <= {"2I", "5P"}
    # each epoch: QZSS message closes it
    assert any(m.sys == "J" and not m.multi for m in msgs)
    # BeiDou time already shifted to GPS time: every BeiDou epoch has a GPS epoch at the same time
    gps_t = {m.tow_ms for m in msgs if m.sys == "G"}
    bds_t = [m.tow_ms for m in msgs if m.sys == "C"]
    assert sum(t in gps_t for t in bds_t) >= 0.95 * len(bds_t)
    o = g.sats[next(iter(g.sats))][0]
    assert 2.0e7 < o.pr_m < 2.6e7 and 10 < o.cn0 < 60 and 0 <= o.lock < 1024


def read_rinex_phase(fn):
    """{sec_of_day: {sat: {code: cycles}}} for all L* observables in a RINEX 3 obs file."""
    types, out, hdr, t, cur = {}, {}, True, None, None
    for l in open(fn):
        if hdr:
            if "SYS / # / OBS TYPES" in l:
                if l[0] != " ":
                    cur = l[0]
                    types[cur] = []
                types[cur] += l[7:58].split()
            hdr = "END OF HEADER" not in l
            continue
        if l.startswith(">"):
            f = l[1:].split()
            t = int(f[3]) * 3600 + int(f[4]) * 60 + round(float(f[5]))
            out[t] = {}
            continue
        sat = l[:3].replace(" ", "0")
        for k, ty in enumerate(types.get(l[0], [])):
            s = l[3 + 16 * k:3 + 16 * k + 14].strip()
            if ty.startswith("L") and s:
                out[t].setdefault(sat, {})[ty[1:]] = float(s)
    return out


@needs_rtklib
def test_msm7_phase_matches_rtklib(tmp_path):
    subprocess.run([sys.executable, str(ROOT / "tools/prepare.py"), str(DS), str(tmp_path)],
                   check=True, capture_output=True)
    ref = read_rinex_phase(tmp_path / "base.obs")
    raw = (tmp_path / "base.rtcm3").read_bytes()
    n = 0
    for _, mt, fr in gnsslog.iter_frames(raw):
        m = rtcm.decode_msm7(fr) if mt in (1077, 1097, 1127) else None
        if not m:
            continue
        t = (m.tow_ms // 1000) % 86400
        for sat, obs in m.sats.items():
            for o in obs:
                r = ref.get(t, {}).get(sat, {}).get(o.code)
                if r is None or o.cp_cyc is None:
                    continue
                d = o.cp_cyc - r
                assert abs(d - round(d)) < 0.002, (t, sat, o.code, o.cp_cyc, r)
                n += 1
    assert n > 1000
def test_decode_eph_plausible():
    raw = (DS / "base.rtcm3").read_bytes()
    ephs = [rtcm.decode_eph(fr) for _, mt, fr in gnsslog.iter_frames(raw) if mt in rtcm.EPH_TYPES]
    ephs = [e for e in ephs if e]
    by = {s: [e for e in ephs if e.sat[0] == s] for s in "GEC"}
    assert all(by[s] for s in "GEC"), {s: len(v) for s, v in by.items()}
    for e in by["G"]:
        assert 5150 < e.sqrtA < 5160 and 0 <= e.e < 0.05
        assert 0.85 < e.i0 < 1.05                     # ~55 deg
        assert 0 <= e.toe < 604800 and e.toe % 16 == 0
    for e in by["E"]:
        assert 5435 < e.sqrtA < 5445 and 0.9 < e.i0 < 1.05   # ~56 deg
    for e in by["C"]:
        assert 5280 < e.sqrtA < 6500                  # MEO ~5282, IGSO ~6493
