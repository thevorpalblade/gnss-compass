import numpy as np

import synth
from compass.config import Config
from compass.epochs import LockMonitor, form_dd
from compass.receiver import ReceiverEpoch
from compass.rtcm import SigObs

B = np.array([0.3, -0.8, 0.1]) * 0.893 / np.linalg.norm([0.3, -0.8, 0.1])


def is_int(x, tol=1e-6):
    return np.all(np.abs(x - np.round(x)) < tol)


def test_form_dd_sign_and_structure():
    sk = synth.sky()
    b, r, g = synth.epochs(B, sk, 1000)
    dd = form_dd(b, r, g, Config())
    # 3 systems x 2 bands x (6 sats - 1 ref)
    assert len(dd) == 30
    assert is_int(dd.phi - dd.u @ B / dd.lam)
    for k in range(len(dd)):
        grp = [j for j in range(len(dd)) if dd.sys[j] == dd.sys[k] and dd.freq[j] == dd.freq[k]]
        assert all(dd.ref[j] == dd.ref[k] for j in grp)
        assert sk[dd.ref[k]][1] >= max(sk[dd.sat[j]][1] for j in grp)   # ref is highest


def test_masks_exclude_low_cn0_low_elev_and_half_cycle():
    sk = synth.sky()
    b, r, g = synth.epochs(B, sk, 1000)
    sats = sorted(sk)
    b.sats[sats[0]][0].cn0 = 20.0                       # weak on base, band 1
    g[sats[1]] = (g[sats[1]][0], 5.0)                   # below elevation mask
    r.sats[sats[2]][1].half = True                      # half-cycle flag, band 5
    dd = form_dd(b, r, g, Config())
    rows = set(zip(dd.sat, dd.freq))
    assert (sats[0], b.sats[sats[0]][0].freq_hz) not in rows and sats[0] in dd.ref + dd.sat
    assert sats[1] not in dd.sat and sats[1] not in dd.ref
    assert (sats[2], r.sats[sats[2]][1].freq_hz) not in rows


def test_rereference_keeps_integer_property():
    b, r, g = synth.epochs(B, synth.sky(), 1000)
    dd = form_dd(b, r, g, Config())
    k = 0
    new = dd.rereference(dd.sys[k], dd.freq[k], dd.sat[k])
    assert len(new) == len(dd)
    grp = [j for j in range(len(new)) if new.sys[j] == dd.sys[k] and new.freq[j] == dd.freq[k]]
    assert all(new.ref[j] == dd.sat[k] for j in grp)
    assert dd.ref[k] in [new.sat[j] for j in grp]
    assert is_int(new.phi - new.u @ B / new.lam)


def test_lock_monitor_flags_decrease_only():
    m = LockMonitor()
    ep = lambda lock: ReceiverEpoch(0, {"G10": [SigObs("1C", 1575.42e6, 0, 0, 45, lock, False)]})
    assert m.update("base", ep(5)) == set()
    assert m.update("base", ep(9)) == set()
    assert m.update("base", ep(2)) == {("G10", "1C")}
    assert m.update("rover", ep(1)) == set()          # roles are independent


def test_slipped_rows_marked_and_ref_avoids_slipped():
    sk = synth.sky()
    b, r, g = synth.epochs(B, sk, 1000)
    gps = sorted((s for s in sk if s[0] == "G"), key=lambda s: -sk[s][1])
    top, other = gps[0], gps[3]
    dd = form_dd(b, r, g, Config(), slipped={(top, "1C"), (other, "1C")})
    l1 = [k for k in range(len(dd)) if dd.sys[k] == "G" and dd.freq[k] == 1575.42e6]
    assert all(dd.ref[k] != top for k in l1)
    flagged = {dd.sat[k] for k in l1 if dd.slip[k]}
    assert flagged == {top, other}
