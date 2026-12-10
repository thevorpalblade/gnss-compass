import pathlib, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tools", ROOT / "tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))


import pytest  # noqa: E402

DATA = ROOT / "data"


def pytest_collection_modifyitems(config, items):
    """The recorded datasets are kept out of the public repo (they contain the recording location).
    Without data/, skip every test whose module reads it."""
    if DATA.is_dir():
        return
    skip = pytest.mark.skip(reason="data/ not present (datasets are not in the public repo)")
    for item in items:
        src = pathlib.Path(item.fspath).read_text()
        if "data/" in src or '"data"' in src:
            item.add_marker(skip)
