"""Per-epoch acceptance checks shared by SEARCH and TRACK."""
import math

import numpy as np


def check(fit, systems, cfg, min_dd) -> list:
    out = []
    if abs(fit.free_len - cfg.baseline_m) > cfg.len_tol_m:
        out.append("length")
    b = fit.b
    if abs(math.degrees(math.atan2(b[2], math.hypot(b[0], b[1])))) > cfg.max_tilt_deg:
        out.append("tilt")
    if len(fit.res) < min_dd:
        out.append("count")
    elif math.sqrt(float(np.mean(fit.res ** 2))) > cfg.res_rms_max_cyc:
        out.append("residual")
    if len(set(systems)) < cfg.min_systems:
        out.append("systems")
    return out
