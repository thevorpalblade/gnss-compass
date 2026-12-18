"""The C solver (firmware/fusion/fx_solver.c and what it uses, aided and unaided) and the C pipeline from raw bytes
(fx_compass.c) against the Python on recorded datasets in data/.
Exact with the Python's search rankings replayed; with the C's own search, both are scored against the dataset's
truth. The vectors hold the recording location's sky, so they are written under build/ and never committed."""
import pathlib, shutil, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data/outdoor"
OUT = ROOT / "build/fx-vectors"


@pytest.fixture(scope="module")
def c_solver():
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return ROOT / "build/firmware-tests/test_solver"


@pytest.mark.parametrize("name", ["2026-12-09_static-north_12min", "2026-12-11_snowbank-imu_2h"])
def test_c_solver_matches_python_on_dataset(c_solver, name):
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"solver_{name}.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_solver_vectors.py"), "--dataset", str(ds), "--out",
                    str(vec)], check=True)
    for args in ([str(vec)], ["--c-search", str(vec)]):
        r = subprocess.run([str(c_solver), *args], capture_output=True, text=True)
        print(r.stdout)
        assert r.returncode == 0, r.stdout + r.stderr


@pytest.mark.parametrize("name", ["2026-12-09_static-north_12min", "2026-12-11_snowbank-imu_2h"])
def test_c_pipeline_from_raw_streams(c_solver, name):
    """fx_compass from the raw RTCM bytes against compass's live path (ReceiverDecoder, Pairer, Solver.step):
    every epoch's double differences and Solution, with the Python's rankings replayed; then the C's own search
    scored against the truth."""
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"stream_{name}.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_solver_vectors.py"), "--dataset", str(ds), "--stream",
                    "--out", str(vec)], check=True)
    for args in ([str(vec)], ["--c-search", str(vec)]):
        r = subprocess.run([str(c_solver.parent / "test_rx"), *args], capture_output=True, text=True)
        print(r.stdout)
        assert r.returncode == 0, r.stdout + r.stderr


def test_c_solver_aided_matches_python_on_the_snowbank_recording(c_solver):
    """The aided solver: the recording's IMU drives the Python Fusion, whose predictions and rotations are recorded
    and replayed into the C with the rankings; every Solution must match, and the C must ask the aid for exactly
    what the Python did."""
    ds = DATA / "2026-12-11_snowbank-imu_2h"
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / "solver_snowbank_aided.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_solver_vectors.py"), "--dataset", str(ds), "--aided",
                    "--out", str(vec)], check=True)
    r = subprocess.run([str(c_solver), str(vec)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
    assert " aided)" in r.stdout and "(0 aided)" not in r.stdout
