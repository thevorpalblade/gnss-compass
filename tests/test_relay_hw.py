"""Relay hardware tests. Run with the relay flashed, both receivers powered and outdoors or at a window:
    GNSS_RELAY_HOST=gnss-compass.local python3 -m pytest tests/test_relay_hw.py -v -p no:asyncio
USB test additionally needs GNSS_RELAY_USB_BASE (e.g. /dev/serial/by-id/usb-gps_compass_GNSS_relay_...-if02).
"""
import os, select, socket, time

import pytest

import gnsslog
from compass import io as cio
from compass.orbits import EphStore

HOST = os.environ.get("GNSS_RELAY_HOST")
pytestmark = [pytest.mark.skipif(not HOST, reason="set GNSS_RELAY_HOST to run relay hardware tests"),
              pytest.mark.xdist_group("relay")]     # one relay: these run on one worker, in order
MSM = (1077, 1097, 1127)


def read_for(socks, secs):
    bufs = {s: b"" for s in socks}
    end = time.time() + secs
    while time.time() < end:
        r, _, _ = select.select(list(socks), [], [], 0.2)
        for s in r:
            bufs[s] += s.recv(65536)
    return [bufs[s] for s in socks]


def frames(buf, types=MSM):
    return [fr for _, mt, fr in gnsslog.iter_frames(buf) if mt in types]


def test_both_ports_stream_msm7():
    for port in (2101, 2102):
        with socket.create_connection((HOST, port), timeout=10) as s:
            buf, = read_for([s], 5)
        gps = frames(buf, (1077,))
        assert len(gps) >= 4, (port, len(buf))


def test_three_clients_get_identical_bytes():
    socks = [socket.create_connection((HOST, 2101), timeout=10) for _ in range(3)]
    try:
        bufs = read_for(socks, 6)
    finally:
        for s in socks:
            s.close()
    sets = [set(frames(b, (1077,))[1:-1]) for b in bufs]
    common = sets[0] & sets[1] & sets[2]
    assert len(common) >= 3
    assert sets[0] == sets[1] == sets[2]


def test_command_round_trip():
    with socket.create_connection((HOST, 2101), timeout=10) as s:
        s.sendall(gnsslog.nmea("PQTMVERNO"))
        buf, = read_for([s], 3)
    assert b"$PQTMVERNO," in buf


def test_status_port():
    with socket.create_connection((HOST, 2100), timeout=10) as s:
        s.sendall(b"status\n")
        buf, = read_for([s], 1.5)
    text = buf.decode(errors="replace")
    assert "wifi up" in text and text.count("bytes_in") == 2 and "SILENT" not in text


def test_relay_reenables_raw_output():
    with socket.create_connection((HOST, 2101), timeout=10) as s:
        s.sendall(gnsslog.nmea("PAIR432,0"))
        buf, = read_for([s], 4)
        assert not frames(buf[len(buf) // 2:], (1077,)), "receiver did not stop MSM output"
        t0, resumed = time.time(), None
        while time.time() - t0 < 25:
            b, = read_for([s], 1)
            if frames(b, (1077,)):
                resumed = time.time() - t0
                break
    assert resumed is not None and resumed < 20, resumed


def test_solver_pairs_every_epoch_over_wifi():
    store = EphStore()
    pairs, t0 = [], time.time()
    for b, r in cio.live(f"tcp://{HOST}:2101", f"tcp://{HOST}:2102", store):
        pairs.append(b.tow_ms)
        if time.time() - t0 > 120:
            break
    steps = [y - x for x, y in zip(pairs, pairs[1:])]
    assert len(pairs) >= 110 and all(st == 1000 for st in steps), (len(pairs), set(steps))


@pytest.mark.skipif(not os.environ.get("GNSS_RELAY_USB_BASE"), reason="set GNSS_RELAY_USB_BASE")
def test_usb_matches_tcp_and_takes_commands():
    usb = cio.open_stream(f"serial://{os.environ['GNSS_RELAY_USB_BASE']}")
    with socket.create_connection((HOST, 2101), timeout=10) as s:
        ub, tb, end = b"", b"", time.time() + 6
        while time.time() < end:
            r, _, _ = select.select([s, usb.fileno()], [], [], 0.2)
            if s in r:
                tb += s.recv(65536)
            if usb.fileno() in r:
                ub += usb.read_some()
    common = set(frames(ub, (1077,))) & set(frames(tb, (1077,)))
    assert len(common) >= 3
    usb.write(gnsslog.nmea("PQTMVERNO"))
    reply, end = b"", time.time() + 3
    while time.time() < end:
        select.select([usb.fileno()], [], [], 0.2)
        reply += usb.read_some()
    assert b"$PQTMVERNO," in reply
