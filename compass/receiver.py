"""One receiver's byte stream -> ReceiverEpochs (MSM7), ephemerides, NMEA position."""
import pathlib, sys
from dataclasses import dataclass, field

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "tools"))
import gnsslog  # noqa: E402  (shared RTCM framing / NMEA helpers in tools/)
from compass import rtcm  # noqa: E402


@dataclass
class ReceiverEpoch:
    tow_ms: int
    sats: dict = field(default_factory=dict)      # "G05" -> [SigObs]
    pos_llh: tuple | None = None                  # (lat deg, lon deg, ellipsoidal h m)


def _llh_from_gga(f):
    try:
        if f[5] in ("", "0"):
            return None
        lat = int(f[1][:2]) + float(f[1][2:]) / 60.0
        lon = int(f[3][:3]) + float(f[3][3:]) / 60.0
        if f[2] == "S":
            lat = -lat
        if f[4] == "W":
            lon = -lon
        return (lat, lon, float(f[8]) + float(f[10] or 0.0))
    except (ValueError, IndexError):
        return None


class ReceiverDecoder:
    KEEP = 2048   # max bytes carried between feeds (an RTCM3 frame is <= 1029 bytes)

    def __init__(self, eph_sink=None):
        self.buf = b""
        self.eph_sink = eph_sink
        self.time_ok = False
        self.llh = None
        self.cur: ReceiverEpoch | None = None

    def feed(self, data: bytes) -> list[ReceiverEpoch]:
        buf = self.buf + data
        items = [(off, off + len(fr), 0, (mt, fr)) for off, mt, fr in gnsslog.iter_frames(buf)]
        for off, kind, f in gnsslog.sentences(buf, ("GGA", "RMC")):
            items.append((off, buf.index(b"*", off) + 3, 1, (kind, f)))
        items.sort(key=lambda x: x[0])
        out, consumed = [], 0
        for off, end, k, v in items:
            if off < consumed:
                continue
            consumed = end
            if k == 1:
                self._nmea(*v)
            else:
                out += self._rtcm(*v)
        tail = buf[consumed:]
        self.buf = tail[-self.KEEP:]
        return out

    def _nmea(self, kind, f):
        if kind.endswith("RMC") and len(f) > 8 and f[1] == "A" and len(f[8]) == 6 and int(f[8][4:6]) < 80:
            self.time_ok = True
        elif kind.endswith("GGA"):
            llh = _llh_from_gga(f)
            if llh:
                self.llh = llh

    def _flush(self):
        ep, self.cur = self.cur, None
        return [ep] if ep is not None else []

    def _rtcm(self, mt, fr):
        if mt in rtcm.EPH_TYPES:
            e = rtcm.decode_eph(fr)
            if e and self.eph_sink:
                self.eph_sink(e)
            return []
        m = rtcm.decode_msm7(fr)
        if m is None or not self.time_ok:
            return []
        out = []
        if self.cur is not None and self.cur.tow_ms != m.tow_ms:
            out += self._flush()
        if self.cur is None:
            self.cur = ReceiverEpoch(m.tow_ms, {}, self.llh)
        self.cur.sats.update(m.sats)
        if not m.multi:
            out += self._flush()
        return out
