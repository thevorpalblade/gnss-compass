import numpy as np

import synth
from compass import geo
from compass.config import Config
from compass.epochs import form_dd
from compass.search import Grid, minima, search, surface

CFG = Config()
GRID = Grid(CFG)


def b_of(az, tilt, L=0.893):
    return L * synth.unit(az, tilt)


def run(az, tilt, noise=0.0, seed=0, n=6, epochs=1):
    sk = synth.sky(n, seed)
    st = []
    for k in range(epochs):
        b, r, g = synth.epochs(b_of(az, tilt), sk, 1000 * (k + 1), noise, seed + k)
        dd = form_dd(b, r, g, CFG)
        st.append((dd, surface(dd, GRID)))
    return search(st, CFG, GRID), st[-1][0]


def test_grid_bounds():
    assert GRID.B.shape == (len(GRID.az) * len(GRID.tilt), 3)
    assert np.allclose(np.linalg.norm(GRID.B, axis=1), 0.893)
    assert GRID.tilt.min() == -45 and GRID.tilt.max() == 45


def test_minima_finds_wrapped_azimuth_minimum():
    s = np.ones(GRID.shape)
    s[0, 5] = 0.1          # azimuth 0 deg: neighbours wrap to 357.5 deg
    s[40, 10] = 0.5
    m = minima(s)
    assert tuple(m[0]) == (0, 5) and tuple(m[1]) == (40, 10)


def test_recovers_heading_noiseless_and_noisy():
    for az, tilt in [(352.7, -6.0), (180.0, 0.0), (91.3, 20.0)]:
        for noise in (0.0, 0.03):
            res, dd = run(az, tilt, noise)
            assert res.accepted, (az, tilt, noise, res.reasons)
            b_true = b_of(az, tilt)
            assert np.array_equal(res.N, np.round(dd.phi - dd.u @ b_true / dd.lam))  # exact integers
            tol = 0.5 if noise == 0 else 1.5      # DD noise 0.06 cycles -> heading sigma ~0.33 deg
            assert geo.angdiff(geo.azimuth_deg(res.fit.b), az) < tol
            assert abs(geo.tilt_deg(res.fit.b) - tilt) < 2 * tol


def test_rejects_too_few_rows():
    sk = {k: v for k, v in synth.sky(6).items() if k[0] == "G"}
    sk = dict(list(sk.items())[:3])
    b, r, g = synth.epochs(b_of(10, 0), sk, 1000)
    dd = form_dd(b, r, g, CFG)
    res = search([(dd, surface(dd, GRID))], CFG, GRID)
    assert not res.accepted and "count" in res.reasons


def test_rejects_heavy_noise():
    res, _ = run(30.0, 0.0, noise=0.25)
    assert not res.accepted


def test_stacking_same_heading_accepted():
    res, _ = run(200.0, 5.0, noise=0.02, epochs=5)
    assert res.accepted and geo.angdiff(geo.azimuth_deg(res.fit.b), 200.0) < 0.5


def test_stack_spread_rule_falls_back_to_last_epoch():
    sk = synth.sky(6, 0)
    st = []
    for k, az in enumerate([10.0, 120.0, 250.0]):
        b, r, g = synth.epochs(b_of(az, 0.0), sk, 1000 * (k + 1), 0.0, k)
        dd = form_dd(b, r, g, CFG)
        st.append((dd, surface(dd, GRID)))
    res, single = search(st, CFG, GRID), search(st[-1:], CFG, GRID)
    assert res.ratio == single.ratio
    assert geo.angdiff(geo.azimuth_deg(res.fit.b), 250.0) < 0.5


from compass.search import rank  # noqa: E402


def test_rank_matches_search():
    res, dd = run(91.3, 20.0, 0.03)
    r = rank([surface(dd, GRID)], CFG, GRID)
    b1 = GRID.B[np.ravel_multi_index(r.i1, GRID.shape)]
    N = np.round(dd.phi - dd.u @ b1 / dd.lam)
    assert np.array_equal(N, res.N) and r.ratio == res.ratio


def test_rank_two_steps_is_not_far():
    s = np.ones(GRID.shape)
    s[10, 10] = 0.1
    s[10, 12] = 0.2        # exactly 2 grid steps (5 deg) away in tilt: not a separate solution
    s[40, 10] = 0.4
    r = rank([s ** 2], CFG, GRID)
    assert r.i1 == (10, 10) and abs(r.s2 - 0.4) < 1e-12 and abs(r.ratio - 4.0) < 1e-9


def test_rank_window_without_cells_is_none():
    s = np.ones(len(GRID.B))       # surfaces are flat, as surface() returns them
    assert rank([s], CFG, GRID, (1.25, 0.0, 0.5, 6.0)) is None
