"""The C filter and fusion (firmware/fusion/fx_filter.c, fx_fusion.c) against compass.fusion.Fusion
(tools/make_fusion_vectors.py, firmware/tests/test_fusion.c).

Not bit-exact by design: the C clones the attitude at each epoch instead of rewinding, keeps the covariance lazily
and preintegrates the rotations (docs/superpowers/specs/2026-12-17-pico-fusion-design.md, phase 4). Every decision
is the same; headings agree to hundredths of a degree. The heading sigma right after a late acquisition is the one
transient: the Python takes the heading at the fix's epoch and replays the samples since (the unknown gyro bias
grows the yaw variance meanwhile), the C sets it on the clones and the current state alike, up to 20% lower for
that epoch. While the heading is unknown the C applies the gravity update one scalar at a time, which leaves the gyro
bias sigma a little higher (0.1006 against just under 0.1 deg/s), so the aid's readiness (bias sigma <= 0.1 deg/s)
can flip for one epoch: its 4 rotations. The limits below hold the differences seen when this was written with
some margin."""
import pathlib, re, shutil, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT = ROOT / "build/fx-vectors"
SNOWBANK = ROOT / "data/outdoor/2026-12-11_snowbank-imu_2h"


@pytest.fixture(scope="module")
def c_fusion():
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return ROOT / "build/firmware-tests/test_fusion"


def compare(binary, vectors) -> dict:
    r = subprocess.run([str(binary), str(vectors)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
    out: dict = {}
    for line in r.stdout.splitlines():
        m = re.match(r"(SCENARIO|HEADING) (\S+) (.*)", line)
        if m:
            d = out.setdefault(m.group(2), {})
            for kv in m.group(3).split():
                k, v = kv.split("=")
                d[("h_" if m.group(1) == "HEADING" else "") + k] = float(v)
    return out


def test_c_fusion_follows_python_on_synthetic_scenarios(c_fusion):
    vec = OUT / "fusion_synth.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_fusion_vectors.py"), "--out", str(vec)], check=True)
    res = compare(c_fusion, vec)
    assert len(res) == 13
    for name, s in res.items():
        assert s["used_diff"] == 0 and s["reason_diff"] == 0 and s["acc_diff"] == 0, name
        assert s["state_diff"] == 0 and s["fused_diff"] == 0 and s["counts_diff"] == 0, name
        assert s["pred_ok_diff"] == 0 and s["usable_diff"] == 0 and s["rot_ok_diff"] <= 4, name   # one epoch
        assert s["h_p50"] < 0.05 and s["h_p95"] < 0.12 and s["h_final"] < 0.05, name          # degrees
        assert s["max_sig_rel"] < 0.25 and s["max_rot"] < 1e-3 and s["max_u1_deg"] < 0.25, name


def test_c_fusion_follows_python_on_the_snowbank_recording(c_fusion):
    if not SNOWBANK.is_dir():
        pytest.skip("recordings are not in the public repo")
    vec = OUT / "fusion_snowbank.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_fusion_vectors.py"), "--dataset", str(SNOWBANK),
                    "--out", str(vec)], check=True)
    s = compare(c_fusion, vec)[SNOWBANK.name]
    assert s["used_diff"] == 0
    assert s["h_p50"] < 0.05 and s["h_p95"] < 0.2
