import math, pathlib, subprocess, sys

import numpy as np
import pytest

import afm
from compass import geo, orbits
from compass.receiver import ReceiverDecoder

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT2 = ROOT / "data/outdoor/2026-12-09_static-north_2min"


def test_llh_ecef_enu():
    x = orbits.llh_to_ecef(0.0, 0.0, 0.0)
    assert x == pytest.approx([6378137.0, 0.0, 0.0])
    R = orbits.enu_matrix(0.0, 0.0)
    assert R @ np.array([0, 0, 1.0]) == pytest.approx([0, 1, 0])   # +Z is north at lat 0
    assert R @ np.array([1.0, 0, 0]) == pytest.approx([0, 0, 1])   # +X is up at (0,0)


needs_rtklib = pytest.mark.skipif(
    not (ROOT / "third_party/RTKLIB/app/consapp/rnx2rtkp/gcc/rnx2rtkp").exists(),
    reason="run scripts/build_rtklib.sh")


@needs_rtklib
def test_geometry_matches_rtklib(tmp_path):
    """Our line of sight vs RTKLIB's single-point az/el (0.1 deg resolution)."""
    subprocess.run([sys.executable, str(ROOT / "tools/prepare.py"), str(OUT2), str(tmp_path)],
                   check=True, capture_output=True)
    subprocess.run([str(ROOT / "third_party/RTKLIB/app/consapp/rnx2rtkp/gcc/rnx2rtkp"), "-p", "0",
                    "-y", "2", "-sys", "G,E,C", "-o", str(tmp_path / "sp.pos"),
                    str(tmp_path / "base.obs"), str(tmp_path / "base.nav")],
                   check=True, capture_output=True)
    ref = {}
    for l in open(tmp_path / "sp.pos.stat"):
        if l.startswith("$SAT"):
            f = l.split(",")
            ref[(round(float(f[2]) * 1000), f[3])] = (float(f[5]), float(f[6]))
    store = orbits.EphStore()
    eps = ReceiverDecoder(eph_sink=store.add).feed((tmp_path / "base.rtcm3").read_bytes())
    n = 0
    for ep in eps:
        for sat, (u, el) in orbits.geometry(store, set(ep.sats), ep.tow_ms, ep.pos_llh).items():
            r = ref.get((ep.tow_ms, sat))
            if not r or r[1] < 5:
                continue
            sep = math.degrees(math.acos(min(1.0, float(u @ afm.los(*r)))))
            assert sep < 0.15, (sat, ep.tow_ms, sep)
            n += 1
    assert n > 1000


def test_store_prefers_nearest_toe_and_cache_roundtrip(tmp_path):
    raw = (OUT2 / "base.rtcm3").read_bytes()
    store = orbits.EphStore()
    ReceiverDecoder(eph_sink=store.add).feed(raw)
    sat = next(s for s in store.eph if s[0] == "G")
    e = store.get(sat, next(iter(store.eph[sat].values())).toe + 60)
    assert e is not None
    assert store.get(sat, (e.toe + 7 * 3600) % 604800) is None          # > 4 h from any toe
    p = tmp_path / "eph.json"
    store.save(p, now=1000.0)
    again = orbits.EphStore.load(p, now=1000.0 + 3600)
    assert again.get(sat, e.toe + 60) == e
    stale = orbits.EphStore.load(p, now=1000.0 + 5 * 3600)
    assert stale.get(sat, e.toe + 60) is None
    assert orbits.EphStore.load(tmp_path / "missing.json").eph == {}
