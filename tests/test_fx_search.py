"""The C search (firmware/fusion/fx_search.c) against the Python on recorded datasets in data/. The vectors hold
the recording location's sky, so they are written under build/ and never committed."""
import pathlib, subprocess

import pytest
import vcache


pytestmark = pytest.mark.slow       # minutes after a change to the Python (vectors are cached in build/)
ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data/outdoor"
OUT = ROOT / "build/fx-vectors"


@pytest.fixture(scope="module")
def c_search(fw_tests):
    return fw_tests / "test_search"


@pytest.mark.parametrize("name,max_epochs", [("2026-12-09_static-north_12min", None),
                                             ("2026-12-11_snowbank-imu_2h", 1800)])
def test_c_search_matches_python_on_dataset(c_search, name, max_epochs):
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"{name}.csv"
    cmd = [ROOT / "tools/make_search_vectors.py", "--dataset", ds, "--out", vec]
    if max_epochs:
        cmd += ["--max-epochs", max_epochs]
    vcache.run_cached(vec, cmd, vcache.dataset_files(ds))
    r = subprocess.run([str(c_search), str(vec)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
