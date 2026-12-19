"""Relay IMU hardware tests. AltIMU wired as in the spec, PPS wired, receivers with a fix:
    GNSS_RELAY_HOST=192.168.1.129 python3 -m pytest tests/test_relay_imu_hw.py -v -p no:asyncio
SignalK test also needs SIGNALK_URL (e.g. http://localhost:3000) with a "Signal K, TCP" data connection to
the relay's port 2104."""
import json, math, os, select, socket, time, urllib.request

import pytest

from compass.imu import frames

HOST = os.environ.get("GNSS_RELAY_HOST")
pytestmark = [pytest.mark.skipif(not HOST, reason="set GNSS_RELAY_HOST to run relay hardware tests"),
              pytest.mark.xdist_group("relay")]     # one relay: these run on one worker, in order


def status(cmd="imu"):
    with socket.create_connection((HOST, 2100), timeout=10) as s:
        s.sendall(cmd.encode() + b"\n")
        time.sleep(1.0)
        return s.recv(8192).decode(errors="replace")


def read(port, secs):
    buf, end = b"", time.time() + secs
    with socket.create_connection((HOST, port), timeout=10) as s:
        while time.time() < end:
            r, _, _ = select.select([s], [], [], 0.2)
            if r:
                buf += s.recv(65536)
    return buf


def test_sensor_present():
    text = status()
    assert text.startswith("imu ok"), text


def test_raw_stream_rates_and_crc():
    """Rates from the GPS timestamps. The chips' own oscillators are a few percent off nominal (measured:
    gyro +1.7 %, mag -1.9 %, baro -7 %), so allow 10 %; what matters is that no sample is skipped."""
    fr = frames.Decoder().feed(read(2103, 10.5))
    for kind, nominal in ((frames.INERTIAL, 104), (frames.MAGNETIC, 40), (frames.PRESSURE, 10)):
        t = [v[0] for k, v in fr if k == kind]
        assert len(t) > nominal * 8, (kind, len(t))
        assert all(b > a for a, b in zip(t, t[1:])), kind
        gaps = sorted(b - a for a, b in zip(t, t[1:]))
        median = gaps[len(gaps) // 2]
        rate = (len(t) - 1) / ((t[-1] - t[0]) / 1e6)
        assert abs(rate - nominal) < 0.1 * nominal, (kind, rate)
        assert gaps[-1] < 1.6 * median, (kind, "skipped sample", gaps[-1], median)


def test_pps_locks():
    end = time.time() + 15
    while time.time() < end:
        text = status()
        if "time GPS" in text:
            jitter = int(text.split("jitter ")[1].split()[0])
            assert jitter < 50, text
            return
        time.sleep(1)
    pytest.fail("no GPS time lock: check the PPS wire (P -> GP18) and the receiver fix\n" + status())


def test_still_attitude_steady():
    lines = read(2104, 30).decode(errors="replace").splitlines()
    rp = []
    for ln in lines:
        d = json.loads(ln)
        for v in d["updates"][0]["values"]:
            if v["path"] == "navigation.attitude":
                rp.append((v["value"]["roll"], v["value"]["pitch"]))
    assert len(rp) > 250
    late = rp[len(rp) // 3:]
    for i in (0, 1):
        span = math.degrees(max(x[i] for x in late) - min(x[i] for x in late))
        assert span < 0.4, span      # +-0.2 deg


@pytest.mark.skipif(not os.environ.get("SIGNALK_URL"), reason="set SIGNALK_URL")
def test_signalk_server_receives_deltas():
    url = os.environ["SIGNALK_URL"].rstrip("/") + "/signalk/v1/api/vessels/self/"
    time.sleep(3)
    att = json.load(urllib.request.urlopen(url + "navigation/attitude", timeout=5))
    assert "roll" in json.dumps(att)
    p = json.load(urllib.request.urlopen(url + "environment/outside/pressure", timeout=5))
    assert 87000 < p["value"] < 109000


def test_truth_lines_accepted():
    with socket.create_connection((HOST, 2100), timeout=10) as s:
        s.settimeout(1)
        s.sendall(b"imu\n")
        time.sleep(1)
        s.recv(8192)
        replies = []
        for _ in range(5):
            gps_ms = int((time.time() - 315964800 + 18) * 1000)    # Unix -> GPS (leap 18)
            s.sendall(f"truth {gps_ms % 604800000} 180.0 0.3 6.0\n".encode())
            time.sleep(1)
            replies.append(s.recv(4096).decode(errors="replace"))
    assert any("truth ok" in r for r in replies), replies
