"""Magnetic variation (declination, east positive) from WMM2025 via pygeomag."""
import datetime
import math

from pygeomag import GeoMag, calculate_decimal_year

RECOMPUTE_S = 600
MODEL_YEARS = (2025.0, 2029.999)     # WMM2025's span
MOVE_M = 5000.0
_GM = None


def declination(lat: float, lon: float, h_m: float, year: float) -> float:
    global _GM
    if _GM is None:
        _GM = GeoMag(coefficients_file="wmm/WMM_2025.COF")
    lon = (lon + 180.0) % 360.0 - 180.0
    year = min(max(year, MODEL_YEARS[0]), MODEL_YEARS[1])   # a Pi without a clock battery may think it's 1970
    r = _GM.calculate(glat=lat, glon=lon, alt=max(-1.0, h_m / 1000.0), time=year, allow_date_outside_lifespan=True)
    return float(r.d)


def _dist_m(a, b) -> float:
    k = math.pi / 180 * 6371000.0
    return math.hypot((b[0] - a[0]) * k, (b[1] - a[1]) * k * math.cos(math.radians(a[0])))


class Variation:
    def __init__(self):
        self.deg = None
        self._at = None
        self._llh = None

    def update(self, llh, when: datetime.datetime) -> bool:
        """Recompute if there's no value, 10 min have passed, or the position moved 5 km. True if recomputed."""
        if llh is None:
            return False
        if (self.deg is not None and (when - self._at).total_seconds() < RECOMPUTE_S
                and _dist_m(self._llh, llh) < MOVE_M):
            return False
        self.deg = declination(llh[0], llh[1], llh[2], calculate_decimal_year(when))
        self._at, self._llh = when, llh
        return True
