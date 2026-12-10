#!/usr/bin/env python3
"""Summarise an RTKLIB ENU-baseline .pos file by solution type.
A fix whose length is off the measured baseline by more than --tol is reported as BADfix.
Usage: summarise.py POS [--baseline 0.893] [--tol 0.05] [--last N]"""
import argparse, math, statistics as st

NAMES = {"1": "fix", "2": "float", "4": "dgps", "5": "single", "1x": "BADfix"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("pos")
    ap.add_argument("--baseline", type=float, default=0.893)
    ap.add_argument("--tol", type=float, default=0.05)
    ap.add_argument("--last", type=int, default=0, help="only the last N epochs (0 = all)")
    a = ap.parse_args()
    rows = []
    for l in open(a.pos):
        if l.startswith("%") or not l.strip():
            continue
        f = l.split()
        e, n, u = map(float, f[2:5])
        q = f[5]
        L = math.sqrt(e * e + n * n + u * u)
        if q == "1" and abs(L - a.baseline) > a.tol:
            q = "1x"
        rows.append((f[1][:8], e, n, u, q, int(f[6]), float(f[-1]), L))
    if a.last:
        rows = rows[-a.last:]
    if not rows:
        raise SystemExit("no solutions")
    print(f"{len(rows)} epochs {rows[0][0]}-{rows[-1][0]}  (baseline {a.baseline} m ± {a.tol})")
    p = lambda xs, k: xs[min(len(xs) - 1, int(k * len(xs)))]
    for q in sorted({r[4] for r in rows}):
        r = [x for x in rows if x[4] == q]
        L = sorted(x[7] for x in r)
        H = sorted(math.degrees(math.atan2(x[1], x[2])) % 360 for x in r)
        P = sorted(math.degrees(math.atan2(x[3], math.hypot(x[1], x[2]))) for x in r)
        print(f"  {NAMES.get(q, q):6s} {len(r):4d} | sats med {st.median(x[5] for x in r):.0f}"
              f" | length med {st.median(L):.3f} m (p10 {p(L, .1):.3f}, p90 {p(L, .9):.3f})"
              f" | heading med {st.median(H):.1f} (p10 {p(H, .1):.1f}, p90 {p(H, .9):.1f})"
              f" | pitch med {st.median(P):+.1f}")


main()
