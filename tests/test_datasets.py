"""Regression tests on the recorded datasets in data/.

Needs RTKLIB's convbin (scripts/build_rtklib.sh). Run: python3 -m pytest -q
"""
import json, pathlib, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import afm  # noqa: E402
import gnsslog  # noqa: E402

DATA = ROOT / "data"
OUTDOOR_12 = DATA / "outdoor/2026-12-09_static-north_12min"
INDOOR_WIN = DATA / "indoor-hard/2026-12-09_windows_7min-truncated"
COLD_START = DATA / "indoor-hard/2026-12-09_window_rover-cold-start_10min"
SINGLE = DATA / "single/2026-12-09_first-msm7_1min/receiver1.rtcm3"

needs_rtklib = pytest.mark.skipif(
    not (ROOT / "third_party/RTKLIB/app/consapp/convbin/gcc/convbin").exists(),
    reason="run scripts/build_rtklib.sh")


def angdiff(a, b):
    return abs((a - b + 180) % 360 - 180)


def test_every_dataset_has_meta_and_logs():
    for meta in DATA.rglob("meta.json"):
        m = json.loads(meta.read_text())
        assert "date" in m
        for name in m.get("files", {}):
            assert (meta.parent / name).stat().st_size > 10_000, f"{meta.parent}/{name}"


def test_nmea_checksum_matches_receiver_ack_format():
    assert gnsslog.nmea("PAIR432,1") == b"$PAIR432,1*22\r\n"
    assert gnsslog.nmea("PQTMVERNO") == b"$PQTMVERNO*58\r\n"


def test_single_receiver_sample_decodes_msm7():
    types = {}
    for _, mt, _ in gnsslog.iter_frames(SINGLE.read_bytes()):
        types[mt] = types.get(mt, 0) + 1
    assert types.get(1077, 0) >= 60          # GPS MSM7 at 1 Hz for ~1 min
    assert {1019, 1087, 1097, 1127} <= set(types)


@needs_rtklib
def test_prepare_trims_cold_start_bogus_tow(tmp_path):
    out = subprocess.run([sys.executable, str(ROOT / "tools/prepare.py"), str(COLD_START), str(tmp_path)],
                         check=True, capture_output=True, text=True).stdout
    rover_line = next(l for l in out.splitlines() if l.startswith("rover"))
    assert int(rover_line.split()[2]) > 0          # something was trimmed
    for role in ("base", "rover"):                 # and both land on the right day, not a week early
        first = next(l for l in open(tmp_path / f"{role}.obs") if "TIME OF FIRST OBS" in l)
        assert first.split()[:3] == ["2026", "12", "09"], first


@pytest.mark.slow
@needs_rtklib
def test_afm_outdoor_heading_matches_truth():
    wins = afm.solve(OUTDOOR_12, window=30, max_epochs=300)   # the good first 5 minutes
    s = afm.summary(wins)
    assert s is not None and s["n"] >= 5
    assert angdiff(s["heading"], 352.7) < 3.0                 # confirmed: rod pointed ~north
    assert s["sd"] < 4.0


@needs_rtklib
def test_afm_indoor_reports_no_trusted_heading_or_only_consistent_ones():
    wins = afm.solve(INDOOR_WIN, window=30)
    trusted = [w for w in wins if w["trusted"]]
    # Indoors the method must mostly decline; any trusted windows must at least agree.
    assert len(trusted) <= len(wins) // 3
    if len(trusted) >= 2:
        assert afm.summary(wins)["sd"] < 5.0
