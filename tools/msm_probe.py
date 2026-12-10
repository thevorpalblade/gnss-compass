#!/usr/bin/env python3
"""Check one receiver: query firmware, enable MSM7 + ephemeris, capture, summarise RTCM.
Nothing is saved to the receiver's flash.
Usage: msm_probe.py PORT [SECONDS] [OUTFILE]"""
import collections, pathlib, re, sys, time
import serial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import gnsslog  # noqa: E402


def main():
    port = sys.argv[1]
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 20
    out = sys.argv[3] if len(sys.argv) > 3 else None
    raw = bytearray()
    with serial.Serial(port, 115200, timeout=0.2) as s:
        s.reset_input_buffer()
        for body in ("PQTMVERNO", "PAIR432,1", "PAIR436,1"):
            s.write(gnsslog.nmea(body))
            t0 = time.time()
            while time.time() - t0 < 1.0:
                raw += s.read(4096)
        t0 = time.time()
        while time.time() - t0 < secs:
            raw += s.read(4096)
    if out:
        pathlib.Path(out).write_bytes(raw)
    text = raw.decode("ascii", "replace")
    for m in sorted(set(re.findall(r"\$(?:PQTMVERNO|PAIR001),[^*\r\n]*", text))):
        print(m)  # PAIR001,<cmd>,<0 ok|1 busy|2 fail|3 unsupported|4 bad param>
    types = collections.Counter(mt for _, mt, _ in gnsslog.iter_frames(bytes(raw)))
    print(f"RTCM3 frames: {sum(types.values())}  " + " ".join(f"{k}:{v}" for k, v in sorted(types.items())))
    gga = [f for _, _, f in gnsslog.sentences(bytes(raw), ("GGA",))]
    if gga:
        print(f"last GGA: fix {gga[-1][5]}, sats {gga[-1][6]}, HDOP {gga[-1][7]}")


if __name__ == "__main__":
    main()
