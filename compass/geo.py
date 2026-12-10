import math

import numpy as np


def azimuth_deg(b) -> float:
    return math.degrees(math.atan2(b[0], b[1])) % 360.0


def tilt_deg(b) -> float:
    return math.degrees(math.atan2(b[2], math.hypot(b[0], b[1])))


def angdiff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def circ_spread(degs) -> float:
    d = list(degs)
    return max((angdiff(x, y) for x in d for y in d), default=0.0)


def circ_median(degs) -> float:
    d = np.asarray(list(degs), float)
    ref = math.degrees(math.atan2(np.sin(np.radians(d)).mean(), np.cos(np.radians(d)).mean()))
    return (ref + float(np.median((d - ref + 180.0) % 360.0 - 180.0))) % 360.0
