import pathlib, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tools", ROOT / "tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))


import shutil  # noqa: E402

import pytest  # noqa: E402

DATA = ROOT / "data"


@pytest.fixture(scope="session")
def fw_tests():
    """build/firmware-tests, built and passed (scripts/test_firmware.sh once per change of the firmware sources)."""
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    import vcache
    return vcache.firmware_tests()


def pytest_addoption(parser):
    parser.addoption("--runslow", action="store_true",
                     help="also run the tests marked slow (the C against the Python on the long recordings)")


def pytest_collection_modifyitems(config, items):
    """Tests marked slow run only with --runslow. The recorded datasets are kept out of the public repo (they
    contain the recording location): without data/, skip every test whose module reads it."""
    if not config.getoption("--runslow"):
        slow = pytest.mark.skip(reason="slow: run with --runslow")
        for item in items:
            if "slow" in item.keywords:
                item.add_marker(slow)
    if DATA.is_dir():
        return
    skip = pytest.mark.skip(reason="data/ not present (datasets are not in the public repo)")
    for item in items:
        src = pathlib.Path(item.fspath).read_text()
        if "data/" in src or '"data"' in src:
            item.add_marker(skip)
