#!/usr/bin/env python3
"""Print the newest lines of a live RTKLIB ENU .pos file with heading/pitch/length.
Usage: heading_view.py POS [N_LINES] [BASELINE_M]"""
import sys, math, collections

BASELINE = float(sys.argv[3]) if len(sys.argv) > 3 else 0.893
TOL = 0.05
NAMES = {"1": "FIX", "2": "float", "4": "dgps", "5": "single"}
lines = collections.deque(maxlen=int(sys.argv[2]) if len(sys.argv) > 2 else 15)
for l in open(sys.argv[1]):
    if not l.startswith("%") and l.strip():
        lines.append(l.split())
counts = collections.Counter()
for f in lines:
    e, n, u = map(float, f[2:5])
    L = math.sqrt(e * e + n * n + u * u)
    q = NAMES.get(f[5], f[5])
    if q == "FIX" and abs(L - BASELINE) > TOL:
        q = "BADfix"
    counts[q] += 1
    hdg = math.degrees(math.atan2(e, n)) % 360
    pitch = math.degrees(math.atan2(u, math.hypot(e, n)))
    ok = "  <- heading OK" if q == "FIX" else ""
    print(f"{f[1][:8]} {q:6s} ns {f[6]:>2s} len {L:7.3f} hdg {hdg:6.1f} pitch {pitch:5.1f} ratio {float(f[-1]):5.1f}{ok}")
print(dict(counts))
