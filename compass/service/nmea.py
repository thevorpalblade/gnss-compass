"""Complete, checksum-valid NMEA sentences (talker G?, e.g. $GNGGA) from a mixed RTCM3 + text stream.

Sentences cut by an interleaved RTCM frame contain non-printable bytes and never match; the tail after the
last complete match is kept (from its last '$') so a sentence split across reads is found on the next feed."""
import re

_PAT = re.compile(rb"\$(G[A-Z]{4},[\x20-\x7e]*?)\*([0-9A-F]{2})\r?\n")
KEEP = 256


class NmeaExtractor:
    def __init__(self):
        self.buf = b""

    def feed(self, data: bytes) -> list[bytes]:
        buf = self.buf + data
        out, end = [], 0
        for m in _PAT.finditer(buf):
            body = m.group(1)
            cs = 0
            for ch in body:
                cs ^= ch
            if b"$" not in body and cs == int(m.group(2), 16):
                out.append(b"$" + body + b"*" + m.group(2) + b"\r\n")
            end = m.end()
        tail = buf[end:]
        i = tail.rfind(b"$")
        self.buf = tail[i:][-KEEP:] if i >= 0 else b""
        return out


def rmc_speed_mps(sentence: bytes):
    """Speed over ground from a valid RMC sentence, m/s; None for other sentences or no fix."""
    if sentence[3:6] != b"RMC" or b"*" not in sentence:
        return None
    f = sentence[1:sentence.index(b"*")].decode(errors="replace").split(",")
    if len(f) < 8 or f[2] != "A" or not f[7]:
        return None
    try:
        return float(f[7]) * 1852.0 / 3600.0
    except ValueError:
        return None


def with_variation(sentence: bytes, deg) -> bytes:
    """Fill an RMC sentence's empty magnetic-variation fields with `deg` (east positive), as a marine GPS would.
    The LC29H leaves them empty, and SignalK would otherwise publish navigation.magneticVariation = null
    every second, overriding the service's WMM value. Other sentences, or an unknown variation, pass unchanged."""
    if deg is None or sentence[3:6] != b"RMC":
        return sentence
    body = sentence[1:sentence.index(b"*")].decode()
    f = body.split(",")
    if len(f) < 12:
        return sentence
    f[10], f[11] = f"{abs(deg):.1f}", "E" if deg >= 0 else "W"
    body = ",".join(f)
    cs = 0
    for ch in body.encode():
        cs ^= ch
    return f"${body}*{cs:02X}\r\n".encode()
