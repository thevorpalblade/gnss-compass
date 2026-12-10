import pathlib, statistics

from compass.receiver import ReceiverDecoder

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT2 = ROOT / "data/outdoor/2026-12-09_static-north_2min"
COLD = ROOT / "data/indoor-hard/2026-12-09_window_rover-cold-start_10min"


def test_epochs_complete_and_one_per_second():
    eps = ReceiverDecoder().feed((OUT2 / "base.rtcm3").read_bytes())
    assert len(eps) > 60
    tows = [e.tow_ms for e in eps]
    assert all(b > a for a, b in zip(tows, tows[1:]))
    steps = [b - a for a, b in zip(tows, tows[1:])]
    assert statistics.median(steps) == 1000
    e = eps[len(eps) // 2]
    assert {s[0] for s in e.sats} >= {"G", "E", "C"}
    assert e.pos_llh is not None and 50 < e.pos_llh[0] < 70


def test_chunked_feed_equals_whole_feed():
    raw = (OUT2 / "rover.rtcm3").read_bytes()
    whole = ReceiverDecoder().feed(raw)
    d, chunked = ReceiverDecoder(), []
    for i in range(0, len(raw), 777):
        chunked += d.feed(raw[i:i + 777])
    assert [e.tow_ms for e in chunked] == [e.tow_ms for e in whole]
    assert sum(len(e.sats) for e in chunked) == sum(len(e.sats) for e in whole)


def test_cold_start_bogus_tow_dropped():
    eps = ReceiverDecoder().feed((COLD / "rover.rtcm3").read_bytes())
    med = statistics.median(e.tow_ms for e in eps)
    assert all(abs(e.tow_ms - med) < 6 * 3600 * 1000 for e in eps)


def test_ephemeris_goes_to_sink():
    got = []
    ReceiverDecoder(eph_sink=got.append).feed((OUT2 / "base.rtcm3").read_bytes())
    assert {e.sat[0] for e in got} >= {"G", "E", "C"}
