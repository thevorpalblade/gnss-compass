"""The whole heading chain in C against the recording's truth (tools/make_chain_vectors.py,
firmware/tests/test_chain.c): raw receiver bytes and the IMU in, the C's own search, aided solver and filter, its
fixes and published heading scored as the Python's live path is scored on the same input. The vectors hold the
recording's sky, so they are written under build/ and never committed."""
import pathlib, re, subprocess

import pytest
import vcache


pytestmark = pytest.mark.slow       # minutes after a change to the Python (vectors are cached in build/)
ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-11_snowbank-imu_2h"


def test_c_chain_is_not_worse_than_python_on_the_snowbank_recording(fw_tests):
    if not DS.is_dir():
        pytest.skip("recordings are not in the public repo")
    vec = ROOT / "build/fx-vectors/chain_snowbank.csv"
    vcache.run_cached(vec, [ROOT / "tools/make_chain_vectors.py", "--dataset", DS, "--out", vec],
                      vcache.dataset_files(DS), also=[vec.with_name(vec.name + ".imu")])
    r = subprocess.run([str(fw_tests / "test_chain"), str(vec)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
    speeds = int(re.search(r"(\d+) speeds", r.stdout).group(1))     # the base's RMC speed reached the filter
    assert speeds > 1000, r.stdout
