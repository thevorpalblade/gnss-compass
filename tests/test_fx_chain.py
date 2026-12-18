"""The whole heading chain in C against the recording's truth (tools/make_chain_vectors.py,
firmware/tests/test_chain.c): raw receiver bytes and the IMU in, the C's own search, aided solver and filter, its
fixes and published heading scored as the Python's live path is scored on the same input. The vectors hold the
recording's sky, so they are written under build/ and never committed."""
import pathlib, shutil, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-11_snowbank-imu_2h"


def test_c_chain_is_not_worse_than_python_on_the_snowbank_recording():
    if not DS.is_dir():
        pytest.skip("recordings are not in the public repo")
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    vec = ROOT / "build/fx-vectors/chain_snowbank.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_chain_vectors.py"), "--dataset", str(DS), "--out",
                    str(vec)], check=True)
    r = subprocess.run([str(ROOT / "build/firmware-tests/test_chain"), str(vec)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
