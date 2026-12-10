#!/usr/bin/env python3
"""Send $PAIR432,1 (MSM7) and $PAIR436,1 (ephemeris) to each port and report the ACKs.
Not saved to flash. Usage: enable_msm.py PORT [PORT...]"""
import pathlib, re, sys, time
import serial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import gnsslog  # noqa: E402

ok = True
for port in sys.argv[1:]:
    with serial.Serial(port, 115200, timeout=0.2) as s:
        s.reset_input_buffer()
        buf = bytearray()
        for body in ("PAIR432,1", "PAIR436,1"):
            s.write(gnsslog.nmea(body))
            t0 = time.time()
            while time.time() - t0 < 1.0:
                buf += s.read(4096)
    acks = dict(re.findall(rb"\$PAIR001,(43[26]),(\d)", buf))
    good = acks.get(b"432") == b"0" and acks.get(b"436") == b"0"
    ok &= good
    print(f"{port}: {'OK' if good else 'NO ACK'} {({k.decode(): v.decode() for k, v in acks.items()})}")
sys.exit(0 if ok else 1)
