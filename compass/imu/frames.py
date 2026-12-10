"""Raw IMU frames from the relay (TCP 2103). Spec: docs/superpowers/specs/2026-12-10-relay-imu-design.md."""
import math
import struct

SYNC = b"\xa5\x5a"
INERTIAL, MAGNETIC, PRESSURE, TIME, CONFIG = 1, 2, 3, 4, 5
FMT = {
    INERTIAL: "<qB6h",        # t, flags, gyro xyz, accel xyz (raw counts, board frame)
    MAGNETIC: "<qB3h",        # t, flags, mag xyz
    PRESSURE: "<qBIh",        # t, flags, pressure raw (hPa*4096), temperature (0.01 C)
    TIME: "<qBIiiH",          # t, state, pps count, offset us, drift ppb, jitter us
    CONFIG: "<fff9bff9f3ffB",  # gyro/acc/mag scale, orient 3x3, level pitch/roll, A 3x3, b, dip, cal kind
}
FLAG_PICO_TIME = 1
GYRO_SCALE = 17.5e-3 * math.pi / 180   # rad/s per LSB (+-500 dps)
ACC_SCALE = 0.122e-3 * 9.80665          # m/s^2 per LSB (+-4 g)
MAG_SCALE = 1 / 6842                    # gauss per LSB (+-4 gauss)


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(ftype: int, *values) -> bytes:
    payload = struct.pack(FMT[ftype], *values)
    body = bytes([ftype, len(payload)]) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


class Decoder:
    def __init__(self):
        self.buf = b""

    def feed(self, data: bytes) -> list:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                self.buf = self.buf[-1:]
                return out
            if len(self.buf) < i + 4:
                self.buf = self.buf[i:]
                return out
            ftype, n = self.buf[i + 2], self.buf[i + 3]
            end = i + 4 + n + 2
            if len(self.buf) < end:
                self.buf = self.buf[i:]
                return out
            body = self.buf[i + 2:end - 2]
            ok = struct.unpack("<H", self.buf[end - 2:end])[0] == crc16(body)
            if ok and ftype in FMT and struct.calcsize(FMT[ftype]) == n:
                out.append((ftype, struct.unpack(FMT[ftype], body[2:])))
                self.buf = self.buf[end:]
            else:
                self.buf = self.buf[i + 1:]
