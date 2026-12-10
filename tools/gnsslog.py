"""Helpers for raw LC29H logs: interleaved RTCM3 frames and NMEA sentences."""
import re

GPS_WEEK_S = 604800
MSM7 = {1077: "GPS", 1087: "GLO", 1097: "GAL", 1117: "QZS", 1127: "BDS"}


def nmea(body: str) -> bytes:
    """Wrap an NMEA/PAIR body (no $ or *) with checksum and CRLF."""
    cs = 0
    for ch in body.encode():
        cs ^= ch
    return f"${body}*{cs:02X}\r\n".encode()


def crc24q(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def iter_frames(buf: bytes, check_crc: bool = True):
    """Yield (offset, msg_type, frame_bytes) for each RTCM3 frame in buf."""
    i, n = 0, len(buf)
    while i < n - 6:
        if buf[i] == 0xD3 and not buf[i + 1] & 0xFC:
            ln = ((buf[i + 1] & 3) << 8) | buf[i + 2]
            end = i + 6 + ln
            if end <= n and ln >= 2:
                mt = (buf[i + 3] << 4) | (buf[i + 4] >> 4)
                if 1000 <= mt <= 1230 and (not check_crc or
                                           crc24q(buf[i:end - 3]) == int.from_bytes(buf[end - 3:end], "big")):
                    yield i, mt, buf[i:end]
                    i = end
                    continue
        i += 1


def msm_gps_tow(frame: bytes):
    """GPS/GAL/QZS MSM epoch time (s of week) from a full frame; None for other types."""
    mt = (frame[3] << 4) | (frame[4] >> 4)
    if mt not in (1077, 1097, 1117):
        return None
    bits = int.from_bytes(frame[3:11], "big")  # 64 bits of payload
    return ((bits >> (64 - 24 - 30)) & ((1 << 30) - 1)) / 1000.0


def sentences(buf: bytes, kinds=("GGA", "RMC", "GSV")):
    """Yield (offset, talker+type, [fields]) for NMEA sentences of the given kinds."""
    pat = re.compile(rb"\$(G[A-Z])(" + "|".join(kinds).encode() + rb"),([^*\r\n]*)")
    for m in pat.finditer(buf):
        yield m.start(), (m.group(1) + m.group(2)).decode(), m.group(3).decode("ascii", "replace").split(",")


def first_valid_utc(buf: bytes):
    """(YYYY, MM, DD, hh, mm, ss) from the first RMC with a plausible (post-2000) date, else None."""
    for _, _, f in sentences(buf, ("RMC",)):
        if len(f) >= 9 and len(f[8]) == 6 and len(f[0]) >= 6:
            dd, mo, yy = int(f[8][:2]), int(f[8][2:4]), int(f[8][4:6])
            if yy < 80:  # receivers report 1980 before they have time
                return 2000 + yy, mo, dd, int(f[0][:2]), int(f[0][2:4]), int(float(f[0][4:]))
    return None
