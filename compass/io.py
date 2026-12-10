"""Byte sources: dataset replay and live TCP/serial streams, plus base/rover epoch pairing."""
import pathlib, select, socket
from urllib.parse import urlparse, parse_qs

from compass.receiver import ReceiverDecoder, gnsslog


def replay(dataset_dir, store) -> list:
    d = pathlib.Path(dataset_dir)
    base = ReceiverDecoder(store.add).feed((d / "base.rtcm3").read_bytes())
    rover = {e.tow_ms: e for e in ReceiverDecoder(store.add).feed((d / "rover.rtcm3").read_bytes())}
    return [(b, rover[b.tow_ms]) for b in base if b.tow_ms in rover]


class Pairer:
    def __init__(self, max_age_ms: int = 5000):
        self.max_age_ms = max_age_ms
        self.pending = {"base": {}, "rover": {}}
        self.latest = 0

    def add(self, role: str, ep) -> list:
        other = "rover" if role == "base" else "base"
        self.latest = max(self.latest, ep.tow_ms)
        out = []
        if ep.tow_ms in self.pending[other]:
            o = self.pending[other].pop(ep.tow_ms)
            out.append((ep, o) if role == "base" else (o, ep))
        elif self.latest - ep.tow_ms <= self.max_age_ms:
            self.pending[role][ep.tow_ms] = ep
        for r in self.pending.values():
            for t in [t for t in r if self.latest - t > self.max_age_ms]:
                del r[t]
        return out


class _Tcp:
    def __init__(self, host, port):
        self.s = socket.create_connection((host, port), timeout=10)
        self.s.setblocking(False)

    def fileno(self):
        return self.s.fileno()

    def read_some(self) -> bytes:
        try:
            data = self.s.recv(65536)
        except BlockingIOError:
            return b""
        if not data:
            raise ConnectionError("stream closed")
        return data

    def write(self, data: bytes):
        self.s.sendall(data)


class _Serial:
    def __init__(self, path, baud):
        import serial
        self.p = serial.Serial(path, baud, timeout=0)

    def fileno(self):
        return self.p.fileno()

    def read_some(self) -> bytes:
        return self.p.read(65536)

    def write(self, data: bytes):
        self.p.write(data)


def open_stream(url: str):
    u = urlparse(url)
    if u.scheme == "tcp":
        return _Tcp(u.hostname, u.port)
    if u.scheme == "serial":
        baud = int(parse_qs(u.query).get("baud", ["115200"])[0])
        return _Serial(u.path, baud)
    raise ValueError(f"unsupported source {url!r} (use tcp://host:port or serial:///dev/...)")


def live(base_url: str, rover_url: str, store, enable_msm: bool = True):
    streams = {"base": open_stream(base_url), "rover": open_stream(rover_url)}
    if enable_msm:
        for s in streams.values():
            s.write(gnsslog.nmea("PAIR432,1"))
            s.write(gnsslog.nmea("PAIR436,1"))
    dec = {r: ReceiverDecoder(store.add) for r in streams}
    pairer = Pairer()
    by_fd = {s.fileno(): r for r, s in streams.items()}
    while True:
        ready, _, _ = select.select(list(by_fd), [], [], 5.0)
        if not ready:
            raise TimeoutError("no data from receivers for 5 s")
        for fd in ready:
            role = by_fd[fd]
            for ep in dec[role].feed(streams[role].read_some()):
                yield from pairer.add(role, ep)
