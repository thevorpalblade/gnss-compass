"""Allan deviation of gyro rates, and the numbers the filter needs from it (IEEE Std 952 conventions)."""
import math

import numpy as np


def adev(rate, fs, n_taus=40):
    """Overlapping Allan deviation of a rate series sampled at fs (Hz): (taus s, adev in rate units)."""
    x = np.asarray(rate, float)
    theta = np.concatenate([[0.0], np.cumsum(x)]) / fs
    n = len(theta)
    ms = np.unique(np.logspace(0, math.log10(max(1, (n - 1) // 3)), n_taus).astype(int))
    taus, out = [], []
    for m in ms:
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        tau = m / fs
        taus.append(tau)
        out.append(math.sqrt(float(np.mean(d ** 2)) / (2 * tau ** 2)))
    return np.array(taus), np.array(out)


def at_tau(taus, ad, tau):
    """Log-log interpolation of the Allan deviation at tau."""
    return float(np.exp(np.interp(math.log(tau), np.log(taus), np.log(ad))))


def noise_density(taus, ad):
    """Angle random walk as a rate noise density (rate units / sqrt(Hz)): the white-noise line at tau = 1 s."""
    return at_tau(taus, ad, 1.0)


def bias_instability(taus, ad):
    """Flicker floor: the minimum of the Allan deviation / 0.664."""
    return float(np.min(ad)) / 0.664


def temperature_slope(t, rate, temp, bin_s=60.0):
    """Least-squares slope of the per-bin mean rate against per-bin mean temperature (rate units / degC),
    or None when the temperature hardly changed."""
    t, rate, temp = (np.asarray(a, float) for a in (t, rate, temp))
    k = ((t - t[0]) // bin_s).astype(int)
    mr = np.array([rate[k == i].mean() for i in np.unique(k)])
    mt = np.array([temp[k == i].mean() for i in np.unique(k)])
    if len(mt) < 3 or np.ptp(mt) < 0.5:
        return None
    return float(np.polyfit(mt, mr, 1)[0])
