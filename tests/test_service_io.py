import asyncio
import json

from compass.service import outputs, recorder
from compass.solver import Solution


def test_line_server_broadcast_limit_and_commands():
    async def main():
        srv = outputs.LineServer("t", max_clients=2, on_line=lambda line: f"echo {line}\n")
        await srv.start("127.0.0.1", 0)
        r1, w1 = await asyncio.open_connection("127.0.0.1", srv.port)
        r2, w2 = await asyncio.open_connection("127.0.0.1", srv.port)
        await asyncio.sleep(0.05)
        r3, w3 = await asyncio.open_connection("127.0.0.1", srv.port)
        assert await asyncio.wait_for(r3.read(), 1) == b""          # over the limit: closed at once
        assert srv.count() == 2
        srv.broadcast(b"hello\n")
        assert await asyncio.wait_for(r1.readline(), 1) == b"hello\n"
        assert await asyncio.wait_for(r2.readline(), 1) == b"hello\n"
        w1.write(b"ping\n")
        assert await asyncio.wait_for(r1.readline(), 1) == b"echo ping\n"
        for w in (w1, w2, w3):
            w.close()
        await srv.close()
    asyncio.run(main())


def test_line_server_drops_a_client_that_stops_reading():
    async def main():
        srv = outputs.LineServer("t", max_buffer=1 << 16)
        await srv.start("127.0.0.1", 0)
        _r, w = await asyncio.open_connection("127.0.0.1", srv.port)
        await asyncio.sleep(0.05)
        chunk = b"x" * 65535 + b"\n"
        for _ in range(600):                     # ~39 MB: more than the kernel buffers hold
            srv.broadcast(chunk)
            await asyncio.sleep(0)
            if srv.dropped:
                break
        assert srv.dropped == 1 and srv.count() == 0
        w.close()
        await srv.close()
    asyncio.run(main())


def test_recorder_writes_a_dataset(tmp_path):
    rec = recorder.Recorder(tmp_path, max_min=120, min_free_bytes=0)
    assert rec.status() == "recording off"
    assert rec.start(1, {"relay": "192.0.2.10"}).startswith("recording ")
    assert rec.start(1, {}).startswith("refused")
    rec.write("base", b"abc")
    rec.write("rover", b"defg")
    rec.solution(Solution(1000, "SEARCH"))
    d = rec.path
    assert rec.stop().startswith("stopped ")
    assert rec.last_path == d and not rec.active
    assert (d / "base.rtcm3").read_bytes() == b"abc" and (d / "rover.rtcm3").read_bytes() == b"defg"
    meta = json.loads((d / "meta.json").read_text())
    assert meta["source"] == "pi-service" and meta["relay"] == "192.0.2.10" and meta["imu"] == "not recorded"
    assert json.loads((d / "solution.jsonl").read_text().splitlines()[0])["tow_ms"] == 1000
    assert rec.stop() == "not recording"


def test_recorder_limits(tmp_path):
    assert "free" in recorder.Recorder(tmp_path, max_min=5, min_free_bytes=1 << 62).start(1, {})
    rec = recorder.Recorder(tmp_path, max_min=5, min_free_bytes=0)
    assert rec.start(0, {}).startswith("refused")
    assert "at most 5" in rec.start(6, {})


def test_recorder_times_out_and_records_imu(tmp_path):
    async def main():
        got = []

        async def imu(reader, writer):
            writer.write(b"\xa5\x5aimu-bytes")
            await writer.drain()
            got.append(1)
            await asyncio.sleep(5)

        srv = await asyncio.start_server(imu, "127.0.0.1", 0)
        port = srv.sockets[0].getsockname()[1]
        rec = recorder.Recorder(tmp_path, max_min=5, imu=("127.0.0.1", port), min_free_bytes=0)
        rec.start(1, {})
        d = rec.path
        await asyncio.sleep(0.3)
        rec.started -= 61                         # pretend a minute has passed
        assert rec.poll() is True and not rec.active
        await asyncio.sleep(0.1)
        assert (d / "imu.bin").read_bytes() == b"\xa5\x5aimu-bytes"
        assert json.loads((d / "meta.json").read_text())["imu"] == "recorded"
        srv.close()
    asyncio.run(main())


def test_relay_half_connect_does_not_leak(tmp_path):
    """Base port up, rover port refusing: every attempt's base connection must be closed again."""
    import socket

    from compass.service import config as scfg
    from compass.service.app import Service

    async def main():
        open_now = []

        async def base(reader, writer):
            open_now.append(1)
            await reader.read()          # until the service closes it
            open_now.pop()
            writer.close()

        srv = await asyncio.start_server(base, "127.0.0.1", 0)
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            dead = s.getsockname()[1]
        cfg = scfg.parse({"relay_host": "127.0.0.1", "rover_side": "port",
                          "relay_base_port": srv.sockets[0].getsockname()[1], "relay_rover_port": dead,
                          "relay_status_port": dead, "relay_imu_port": dead, "bind": "127.0.0.1",
                          "signalk_port": 0, "nmea_port": 0, "status_port": 0, "state_dir": str(tmp_path)})
        svc = Service(cfg)
        task = asyncio.create_task(svc.run())
        await asyncio.sleep(3.5)         # attempts at 0, 1 and 3 s
        leaked = len(open_now)
        svc.stop()
        await task
        srv.close()
        return leaked

    assert asyncio.run(main()) == 0
