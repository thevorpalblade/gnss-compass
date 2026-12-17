"""The C search (firmware/fusion/fx_search.c) against the Python on recorded datasets in data/. The vectors hold
the recording location's sky, so they are written under build/ and never committed."""
import pathlib, shutil, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data/outdoor"
OUT = ROOT / "build/fx-vectors"


@pytest.fixture(scope="module")
def c_search():
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return ROOT / "build/firmware-tests/test_search"


@pytest.mark.parametrize("name,max_epochs", [("2026-12-09_static-north_12min", None),
                                             ("2026-12-11_snowbank-imu_2h", 1800)])
def test_c_search_matches_python_on_dataset(c_search, name, max_epochs):
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"{name}.csv"
    cmd = [sys.executable, str(ROOT / "tools/make_search_vectors.py"), "--dataset", str(ds), "--out", str(vec)]
    if max_epochs:
        cmd += ["--max-epochs", str(max_epochs)]
    subprocess.run(cmd, check=True)
    r = subprocess.run([str(c_search), str(vec)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
