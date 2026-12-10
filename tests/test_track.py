import numpy as np

import synth
from compass import geo
from compass.config import Config
from compass.epochs import LockMonitor, form_dd
from compass.track import Tracker

CFG = Config()


def b_at(k):
    # athwartships rod rolling +-20 deg with a 6 s period: the up component swings ~0.3 m
    roll = 20 * np.sin(2 * np.pi * k / 6)
    return 0.893 * synth.unit(270.0, roll)


def start(sk):
    b, r, g = synth.epochs(b_at(0), sk, 0)
    dd = form_dd(b, r, g, CFG)
    N = np.round(dd.phi - dd.u @ b_at(0) / dd.lam).astype(int)
    t = Tracker(CFG)
    t.init(dd, N)
    return t


def test_tracks_rolling_baseline():
    sk = synth.sky(seed=3)
    t = start(sk)
    M0 = dict(t.M)
    for k in range(1, 30):
        b, r, g = synth.epochs(b_at(k), sk, 1000 * k, noise_cyc=0.02, seed=k)
        res = t.step(form_dd(b, r, g, CFG))
        assert res.ok, (k, res.reason)
        d = res.fit.b - b_at(k)
        # noise 0.02 cycle/obs: sigma ~3 mm horizontal, ~8 mm vertical for this sky
        assert np.hypot(d[0], d[1]) < 0.015 and abs(d[2]) < 0.035, (k, d)
    assert t.M == M0          # integers never changed


def test_flagged_slip_is_refixed():
    sk = synth.sky(seed=3)
    t, locks = start(sk), LockMonitor()
    victim = sorted(s for s in sk if s[0] == "E")[2]
    for k in range(1, 6):
        slip = {(victim, "1C"): 7} if k >= 3 else None
        lock = 10
        b, r, g = synth.epochs(b_at(k), sk, 1000 * k, 0.01, k, extra_cycles=slip, lock=lock)
        if k == 3:
            for o in r.sats[victim]:
                o.lock = 1            # receiver reports loss of lock
        sl = locks.update("base", b) | locks.update("rover", r)
        res = t.step(form_dd(b, r, g, CFG, sl))
        assert res.ok, (k, res.reason)
        assert np.linalg.norm(res.fit.b - b_at(k)) < 0.01
        if k == 3:
            assert victim in res.slipped and victim in res.refixed


def test_unflagged_slip_caught_by_residual():
    sk = synth.sky(seed=4)
    t = start(sk)
    victim = sorted(s for s in sk if s[0] == "G")[1]
    b, r, g = synth.epochs(b_at(1), sk, 1000, 0.01, 1, extra_cycles={(victim, "5Q"): 3})
    res = t.step(form_dd(b, r, g, CFG))
    assert res.ok
    assert victim in res.slipped
    assert geo.angdiff(geo.azimuth_deg(res.fit.b), geo.azimuth_deg(b_at(1))) < 0.5


def test_few_satellites_reports_few():
    sk = synth.sky(seed=5)
    t = start(sk)
    small = dict(list(((s, v) for s, v in sk.items() if s[0] == "G"))[:3])
    b, r, g = synth.epochs(b_at(1), small, 1000)
    res = t.step(form_dd(b, r, g, CFG))
    assert not res.ok and res.reason == "few"


def test_reference_change_handled():
    sk = synth.sky(seed=6)
    t = start(sk)
    gps = sorted((s for s in sk if s[0] == "G"), key=lambda s: -sk[s][1])
    sk2 = dict(sk)
    del sk2[gps[0]]                       # the GPS reference sets; a new reference is chosen
    b, r, g = synth.epochs(b_at(1), sk2, 1000)
    res = t.step(form_dd(b, r, g, CFG))
    assert res.ok, res.reason
    assert np.linalg.norm(res.fit.b - b_at(1)) < 0.005
