"""Acceptance tests from the design spec, on every dataset in data/."""
import json, pathlib, time

import pytest

import solve
from compass import geo
from compass.config import Config

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data"
DATASETS = sorted(p.parent for p in DATA.rglob("meta.json") if (p.parent / "rover.rtcm3").exists()
                  and "segments" not in (json.loads(p.read_text()).get("truth") or {}))   # one fixed heading
OUT12 = DATA / "outdoor/2026-12-09_static-north_12min"


def utc_sod(tow_ms):
    return (tow_ms // 1000 - 18) % 86400


@pytest.mark.parametrize("ds", [pytest.param(d, marks=pytest.mark.slow) if d.name == "2026-12-10_big-window_56min" else d
                                for d in DATASETS], ids=lambda p: p.name)
def test_no_false_fixes(ds):
    meta = json.loads((ds / "meta.json").read_text())
    sols = solve.run_dataset(ds, Config())
    s = solve.summarise(sols, meta)
    assert s["false_fixes"] == 0, s


def test_outdoor_good_segment_tracks_near_reference():
    sols = solve.run_dataset(OUT12, Config())
    lo, hi = 17 * 3600 + 15 * 60 + 52, 17 * 3600 + 20 * 60 + 59
    seg = [x for x in sols if lo <= utc_sod(x.tow_ms) <= hi]
    hd = [x.heading_deg for x in seg if x.heading_deg is not None]
    assert any(x.state == "TRACK" for x in seg)
    assert hd and geo.angdiff(geo.circ_median(hd), 352.7) < 3.0


@pytest.mark.slow
def test_replay_speed():
    ds = DATA / "indoor-hard/2026-12-10_big-window_56min"
    t0 = time.perf_counter()
    solve.run_dataset(ds, Config())
    assert time.perf_counter() - t0 < 60
