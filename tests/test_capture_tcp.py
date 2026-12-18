"""capture.py must record from tcp:// sources (the WiFi relay) exactly what the server sends."""
import pathlib, socket, subprocess, sys, threading

ROOT = pathlib.Path(__file__).resolve().parent.parent
DS = ROOT / "data/outdoor/2026-12-09_static-north_30s"


def serve(data: bytes):
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    got = []

    def run():
        conn, _ = srv.accept()
        conn.settimeout(0.5)
        conn.sendall(data)
        try:
            got.append(conn.recv(1024))   # the enable commands capture.py sends
        except OSError:
            pass
        conn.close()
        srv.close()

    threading.Thread(target=run, daemon=True).start()
    return srv.getsockname()[1], got


def test_capture_records_tcp_streams(tmp_path):
    base, rover = (DS / "base.rtcm3").read_bytes(), (DS / "rover.rtcm3").read_bytes()
    pb, got_b = serve(base)
    pr, _ = serve(rover)
    out = tmp_path / "run"
    r = subprocess.run([sys.executable, str(ROOT / "tools/capture.py"), str(out), "4",
                        "--base", f"tcp://127.0.0.1:{pb}", "--rover", f"tcp://127.0.0.1:{pr}"],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    assert (out / "base.rtcm3").read_bytes() == base
    assert (out / "rover.rtcm3").read_bytes() == rover
    assert got_b and b"$PAIR432,1*22" in got_b[0]


def test_capture_records_the_relays_signalk_with_arrival_times(tmp_path):
    """--sk records the relay's SignalK stream (port 2104), one line per delta with the time it arrived, so that
    tools/compare_pico.py can match the Pico's headings with a host replay of the same recording."""
    base, rover = (DS / "base.rtcm3").read_bytes(), (DS / "rover.rtcm3").read_bytes()
    lines = [b'{"updates":[{"$source":"gnss-relay.compass","values":[{"path":"navigation.headingTrue","value":1.5}]}]}',
             b'{"updates":[{"$source":"gnss-relay.imu","values":[{"path":"navigation.rateOfTurn","value":0.0}]}]}']
    pb, _ = serve(base)
    pr, _ = serve(rover)
    ps, _ = serve(b"\n".join(lines[:1]) + b"\n" + lines[1][:40])   # the second line arrives in two pieces
    out = tmp_path / "run"
    r = subprocess.run([sys.executable, str(ROOT / "tools/capture.py"), str(out), "3",
                        "--base", f"tcp://127.0.0.1:{pb}", "--rover", f"tcp://127.0.0.1:{pr}",
                        "--sk", f"tcp://127.0.0.1:{ps}"], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    got = (out / "sk.log").read_text().splitlines()
    assert len(got) == 1                      # the unfinished line is not written
    t, msg = got[0].split(" ", 1)
    assert float(t) > 1.7e9 and msg == lines[0].decode()
    assert "sk.log" in (out / "meta.json").read_text()
