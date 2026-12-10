#!/usr/bin/env python3
"""Copy RTCM3 frames from IN to OUT, dropping the given message types (NMEA is dropped too).
Usage: rtcm_filter.py IN OUT TYPE [TYPE...]"""
import pathlib, sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import gnsslog  # noqa: E402

src, dst, drop = sys.argv[1], sys.argv[2], {int(t) for t in sys.argv[3:]}
kept, dropped, out = 0, 0, bytearray()
for _, mt, fr in gnsslog.iter_frames(pathlib.Path(src).read_bytes()):
    if mt in drop:
        dropped += 1
    else:
        out += fr
        kept += 1
pathlib.Path(dst).write_bytes(out)
print(f"kept {kept} frames, dropped {dropped}")
