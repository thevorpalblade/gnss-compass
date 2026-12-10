import pathlib, shutil, subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent


@pytest.mark.skipif(shutil.which("cc") is None, reason="no host C compiler")
def test_firmware_core_logic():
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "0 failures" in r.stdout
