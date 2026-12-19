"""tools/compare_pico.py on a fake capture: the snow-bank recording with an sk.log made of the host replay's own
headings, each arriving 50 ms after its time. Every heading must match, with no difference."""
import json, math, os, pathlib, subprocess, sys

import pytest


pytestmark = pytest.mark.slow       # minutes after a change to the Python (vectors are cached in build/)
ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-11_snowbank-imu_2h"
GPS_UNIX_S, LEAP_S = 315964800, 18


def run(cap, *extra):
    return subprocess.run([sys.executable, str(ROOT / "tools/compare_pico.py"), str(cap), "--max-epochs", "300",
                           *extra], capture_output=True, text=True, timeout=1200)


def test_compare_pico_matches_a_relay_that_agrees():
    if not DS.is_dir():
        pytest.skip("recordings are not in the public repo")
    cap = ROOT / "build/fx-vectors/fake_capture"       # under build/: it holds the recording's sky
    cap.mkdir(parents=True, exist_ok=True)
    for f in ("base.rtcm3", "rover.rtcm3", "imu.bin", "meta.json"):
        if not (cap / f).exists():
            os.symlink(DS / f, cap / f)
    (cap / "sk.log").write_text("")
    r = run(cap)                                        # the host replay alone: its dump is the fake relay
    dump = ROOT / "build/fx-vectors/pico_fake_capture.dump"
    lines = []
    for ln in dump.read_text().splitlines():
        kind, t, h, _ = ln.split(",")
        msg = {"updates": [{"$source": "gnss-relay.compass",
                            "values": [{"path": "navigation.headingTrue", "value": math.radians(float(h))}]}]}
        lines.append(f"{int(t) / 1e6 + 0.05 + GPS_UNIX_S - LEAP_S:.3f} {json.dumps(msg)}\n")
    assert len(lines) > 100, r.stdout + r.stderr
    (cap / "sk.log").write_text("".join(lines))
    r = run(cap)
    assert r.returncode == 0, r.stdout + r.stderr
    print(r.stdout)
    assert f"matched {len(lines)}, unmatched 0" in r.stdout
    assert "median 0.000  p95 0.000  max 0.000" in r.stdout
