"""The whole service against a fake relay replaying a recorded dataset (fast). Needs the local outdoor
dataset: data/ is gitignored in this public repo, so these skip elsewhere."""
import asyncio
import json
import math
import pathlib
import re
import socket
import statistics

import pytest

from compass import io
from compass.orbits import EphStore
from compass.receiver import ReceiverDecoder, gnsslog
from compass.service import config as scfg
from compass.service.app import Service

DATASET = pathlib.Path(__file__).resolve().parent.parent / "data/outdoor/2026-12-09_static-north_12min"
pytestmark = pytest.mark.skipif(not DATASET.exists(), reason="needs the local outdoor dataset")
TRUTH_AZ = 352.65          # tools/solve.py median on this dataset


def epoch_batches(buf: bytes) -> dict:
    """Split a recording into per-epoch byte batches {tow_ms: bytes}, cut at RTCM frame ends, so the fake relay
    can send base and rover in step, one epoch at a time, as the real relay does."""
    dec = ReceiverDecoder(lambda *a, **k: None)
    out, prev, tow = {}, 0, 0
    for off, _mt, fr in gnsslog.iter_frames(buf):
        end = off + len(fr)
        eps = dec.feed(buf[prev:end])
        if eps:
            tow = eps[-1].tow_ms
        out[tow] = out.get(tow, b"") + buf[prev:end]
        prev = end
    out[tow] = out.get(tow, b"") + buf[prev:]
    return out


class FakeRelay:
    """Base/rover ports stream the dataset epoch by epoch, in step; the status port answers truth lines.
    first_fraction < 1 cuts the first session short (the relay closes), to test reconnecting."""

    def __init__(self, pause=0.005, first_fraction=1.0):
        self.batches = {r: epoch_batches((DATASET / f"{r}.rtcm3").read_bytes()) for r in ("base", "rover")}
        self.tows = sorted(set(self.batches["base"]) | set(self.batches["rover"]))
        self.pause, self.first_fraction = pause, first_fraction
        self.sessions = {"base": 0, "rover": 0}
        self.truth_lines = []
        self.finished = asyncio.Event()

    async def start(self):
        self.servers = [await asyncio.start_server(self._stream("base"), "127.0.0.1", 0),
                        await asyncio.start_server(self._stream("rover"), "127.0.0.1", 0),
                        await asyncio.start_server(self._status, "127.0.0.1", 0)]
        self.ports = [s.sockets[0].getsockname()[1] for s in self.servers]

    def _stream(self, role):
        async def handle(reader, writer):
            self.sessions[role] += 1
            frac = self.first_fraction if self.sessions[role] == 1 else 1.0
            for tow in self.tows[:int(len(self.tows) * frac)]:
                writer.write(self.batches[role].get(tow, b""))
                await writer.drain()
                await asyncio.sleep(self.pause)
            if frac == 1.0:
                self.finished.set()
                await asyncio.sleep(30)          # stay connected; the test stops first
            writer.close()
        return handle

    async def _status(self, reader, writer):
        while line := await reader.readline():
            self.truth_lines.append(line.decode())
            writer.write(b"truth ok\n")

    def close(self):
        for s in self.servers:
            s.close()


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def make_service(tmp_path, relay):
    cfg = scfg.parse({"relay_host": "127.0.0.1", "rover_side": "starboard", "heading_offset_deg": -90.0,
                      "relay_base_port": relay.ports[0], "relay_rover_port": relay.ports[1],
                      "relay_status_port": relay.ports[2], "relay_imu_port": free_port(),
                      "bind": "127.0.0.1", "signalk_port": 0, "nmea_port": 0, "status_port": 0,
                      "state_dir": str(tmp_path)})
    svc = Service(cfg)
    svc.rec.min_free_bytes = 0
    return svc


async def collect(reader, out):
    while line := await reader.readline():
        out.append(line)


def headings(lines):
    hs = []
    for ln in lines:
        for v in json.loads(ln)["updates"][0]["values"]:
            if v["path"] == "navigation.headingTrue":
                hs.append(math.degrees(v["value"]))
    return hs


def test_service_end_to_end(tmp_path):
    async def main():
        relay = FakeRelay()
        await relay.start()
        svc = make_service(tmp_path, relay)
        ready = asyncio.Event()
        task = asyncio.create_task(svc.run(ready))
        await ready.wait()
        sk_r, sk_w = await asyncio.open_connection("127.0.0.1", svc.sk.port)     # keep the writers:
        nm_r, nm_w = await asyncio.open_connection("127.0.0.1", svc.nmea_out.port)  # a dropped one closes
        st_r, st_w = await asyncio.open_connection("127.0.0.1", svc.status.port)
        sk, nm = [], []
        collectors = [asyncio.create_task(collect(sk_r, sk)), asyncio.create_task(collect(nm_r, nm))]
        st_w.write(b"record 30\n")
        rec_reply = (await asyncio.wait_for(st_r.readline(), 2)).decode()
        await asyncio.wait_for(relay.finished.wait(), 60)
        await asyncio.sleep(0.5)
        st_w.write(b"status\n")
        await asyncio.sleep(0.3)
        status = (await asyncio.wait_for(st_r.read(4096), 2)).decode()
        st_w.write(b"record stop\n")
        stop_reply = (await asyncio.wait_for(st_r.readline(), 2)).decode()
        svc.stop()
        await task
        sk_w.close()
        nm_w.close()
        for c in collectors:
            c.cancel()
        relay.close()
        return rec_reply, status, stop_reply, sk, nm, relay.truth_lines, svc.rec.last_path

    rec_reply, status, stop_reply, sk, nm, truth_lines, rec_dir = asyncio.run(main())
    assert rec_reply.startswith("recording ")
    hs = headings(sk)
    assert len(hs) >= 10, len(hs)
    err = statistics.median(math.remainder(h - TRUTH_AZ, 360.0) for h in hs)
    assert abs(err) < 3.0, err
    assert any(b"navigation.magneticVariation" in ln for ln in sk)
    assert len(nm) >= 700 and all(ln.startswith(b"$G") and ln.endswith(b"\r\n") for ln in nm)
    assert len(truth_lines) >= 5
    assert all(re.fullmatch(r"truth \d+ \d+\.\d{3} \d+\.\d{3} -?\d+\.\d{2}\n", t) for t in truth_lines)
    assert "relay up" in status and "solver " in status and "truth sent" in status, status
    assert stop_reply.startswith("stopped ")
    assert len(io.replay(rec_dir, EphStore())) >= 600
    meta = json.loads((rec_dir / "meta.json").read_text())
    assert meta["source"] == "pi-service" and meta["imu"] == "relay IMU port unreachable"
    assert (tmp_path / "eph.json").exists()


def test_service_reconnects_and_tracks_again(tmp_path):
    async def main():
        relay = FakeRelay(first_fraction=0.3)
        await relay.start()
        svc = make_service(tmp_path, relay)
        ready = asyncio.Event()
        task = asyncio.create_task(svc.run(ready))
        await ready.wait()
        sk_r, sk_w = await asyncio.open_connection("127.0.0.1", svc.sk.port)
        sk = []
        col = asyncio.create_task(collect(sk_r, sk))
        mark = None
        while not relay.finished.is_set():
            if mark is None and svc.reconnects >= 1:
                mark = len(sk)
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.5)
        svc.stop()
        await task
        sk_w.close()
        col.cancel()
        relay.close()
        return svc.reconnects, relay.sessions, sk[mark or 0:]

    reconnects, sessions, after = asyncio.run(main())
    assert reconnects >= 1 and sessions["base"] >= 2 and sessions["rover"] >= 2
    assert len(headings(after)) >= 10
