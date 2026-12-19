"""Cached, lock-guarded steps shared by the C-against-Python tests and tools/compare_pico.py.

The reference files the Python generators write (tools/make_*_vectors.py) take minutes on the long recordings and
rarely change; the host C tests (scripts/test_firmware.sh) only change with the firmware sources. Both are redone
only when an input changed, and under a file lock, so that parallel test workers (pytest-xdist) neither repeat nor
clobber each other's work. Everything lives under build/.
"""
import contextlib, fcntl, hashlib, pathlib, subprocess, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"
BIG = 1 << 20          # inputs larger than this (recordings) are keyed by size and mtime, not read


@contextlib.contextmanager
def locked(name: str):
    BUILD.mkdir(exist_ok=True)
    with open(BUILD / f".{name}.lock", "w") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def digest(paths, extra: str = "") -> str:
    h = hashlib.sha256(extra.encode())
    for p in sorted(pathlib.Path(p) for p in paths):
        h.update(str(p).encode())
        if not p.exists():
            h.update(b"<missing>")
            continue
        st = p.stat()
        if st.st_size > BIG:
            h.update(f"{st.st_size}:{st.st_mtime_ns}".encode())
        else:
            h.update(p.read_bytes())
    return h.hexdigest()


def python_sources():
    """What the generators run: the package, the tools and the synthetic scenarios."""
    return [*ROOT.glob("compass/**/*.py"), *ROOT.glob("tools/*.py"), ROOT / "tests/synth.py", ROOT / "tests/fusion_sim.py"]


def run_cached(out: pathlib.Path, cmd: list, inputs=(), also=()) -> pathlib.Path:
    """Run cmd (a Python script and its arguments) to write out, unless out is there from the same command, the same
    Python sources and the same input files. A .key file next to out records what made it. also: other files the
    command writes, which must be there too."""
    out = pathlib.Path(out)
    key = digest([*python_sources(), *inputs], " ".join(str(c) for c in cmd))
    keyfile = out.with_name(out.name + ".key")
    with locked("vec-" + out.name):
        if out.exists() and all(pathlib.Path(a).exists() for a in also) and keyfile.exists() \
                and keyfile.read_text() == key:
            return out
        keyfile.unlink(missing_ok=True)
        subprocess.run([sys.executable, *map(str, cmd)], check=True)
        keyfile.write_text(key)
    return out


def dataset_files(d: pathlib.Path):
    """The files of a recording a generator reads (not, e.g., a capture's sk.log)."""
    return [d / f for f in ("base.rtcm3", "rover.rtcm3", "imu.bin", "meta.json")]


def firmware_sources():
    return [*ROOT.glob("firmware/**/*.c"), *ROOT.glob("firmware/**/*.h"), ROOT / "scripts/test_firmware.sh",
            *(p for p in ROOT.glob("tests/vectors/**/*") if p.is_file())]


def firmware_tests() -> pathlib.Path:
    """scripts/test_firmware.sh (build the host C tests and run them all), once per change of their sources.
    Returns build/firmware-tests. Raises if the tests fail."""
    out = BUILD / "firmware-tests"
    stamp = out / ".passed"
    key = digest(firmware_sources())
    with locked("firmware-tests"):
        if stamp.exists() and stamp.read_text() == key:
            return out
        stamp.unlink(missing_ok=True)
        r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
        if r.returncode != 0 or "0 failures" not in r.stdout:
            raise RuntimeError("scripts/test_firmware.sh failed:\n" + r.stdout + r.stderr)
        stamp.write_text(key)
    return out
