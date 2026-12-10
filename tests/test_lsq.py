import numpy as np
import pytest

from compass.config import Config
from compass.lsq import solve_baseline
from compass.validate import check


def make(n=12, noise=0.0, seed=1, b=(0.5, -0.7, 0.2)):
    rng = np.random.default_rng(seed)
    b = np.asarray(b) * 0.893 / np.linalg.norm(b)
    u = rng.normal(size=(n, 3))
    lam = np.full(n, 0.19)
    y = u @ b / lam + rng.normal(0, noise, n)
    return u, lam, y, b


def test_exact_recovery_and_constraint():
    u, lam, y, b = make()
    fit = solve_baseline(u, lam, y, 0.893, 0.02, 0.01)
    assert fit.b == pytest.approx(b, abs=1e-6)
    assert fit.free_len == pytest.approx(0.893, abs=1e-6)
    assert np.abs(fit.res).max() < 1e-6
    assert fit.cov.shape == (3, 3)


def test_noisy_recovery_mm_level():
    u, lam, y, b = make(n=20, noise=0.02)
    fit = solve_baseline(u, lam, y, 0.893, 0.02, 0.01)
    assert np.linalg.norm(fit.b - b) < 0.005


def test_check_reasons():
    cfg = Config()
    u, lam, y, b = make()
    fit = solve_baseline(u, lam, y, 0.893, 0.02, 0.01)
    assert check(fit, ["G", "E"], cfg, 6) == []
    assert "systems" in check(fit, ["G"], cfg, 6)
    assert "count" in check(fit, ["G", "E"], cfg, 50)
    bad = solve_baseline(u, lam, y + 0.3 * np.sign(u[:, 0]), 0.893, 0.02, 0.01)
    assert set(check(bad, ["G", "E"], cfg, 6)) & {"residual", "length"}
    tilted = solve_baseline(*make(b=(0.1, 0.1, 1.0))[:3], 0.893, 0.02, 0.01)
    assert "tilt" in check(tilted, ["G", "E"], cfg, 6)
