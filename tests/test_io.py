import pathlib

from compass import io, orbits
from compass.receiver import ReceiverEpoch

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT2 = ROOT / "data/outdoor/2026-12-09_static-north_2min"


def test_replay_pairs_by_time():
    store = orbits.EphStore()
    pairs = io.replay(OUT2, store)
    assert len(pairs) > 60
    assert all(b.tow_ms == r.tow_ms for b, r in pairs)
    assert [b.tow_ms for b, _ in pairs] == sorted(b.tow_ms for b, _ in pairs)
    assert store.eph


def test_pairer_matches_and_expires():
    p = io.Pairer(max_age_ms=3000)
    assert p.add("base", ReceiverEpoch(1000)) == []
    assert p.add("base", ReceiverEpoch(2000)) == []
    got = p.add("rover", ReceiverEpoch(2000))
    assert [(b.tow_ms, r.tow_ms) for b, r in got] == [(2000, 2000)]
    p.add("base", ReceiverEpoch(9000))          # 1000 is now too old and is dropped
    assert p.add("rover", ReceiverEpoch(1000)) == []
