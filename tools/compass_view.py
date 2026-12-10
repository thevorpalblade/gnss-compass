#!/usr/bin/env python3
"""Live terminal display for the dual-LC29H moving-baseline GPS compass.

Reads, once per second, from an rtkrcv run directory:
  live.pos      rtkrcv solution, ENU baseline format (rover minus base)
  base.rtcm3    raw log of the base receiver (RTCM3 + NMEA interleaved)
  rover.rtcm3   raw log of the rover receiver

Usage: compass_view.py RUN_DIR [--baseline 0.893] [--tol 0.05] [--once]
"""
import argparse
import math
import os
import re
import sys
import time
from collections import deque

QNAME = {1: "FIX", 2: "FLOAT", 3: "SBAS", 4: "DGPS", 5: "SINGLE", 6: "PPP"}
GGA_Q = {"0": "no fix", "1": "GPS", "2": "DGPS/SBAS", "4": "RTK fix", "5": "RTK float", "6": "dead reck."}
TALKER = {"GP": "GPS", "GL": "GLO", "GA": "GAL", "GB": "BDS", "GQ": "QZS"}

GGA_RE = re.compile(rb"\$G[NP]GGA,([^*\r\n]*)")
GSV_RE = re.compile(rb"\$(G[PLABQ])GSV,([^*\r\n]*)")

# ANSI
CLR, HOME, BOLD, DIM, RST = "\x1b[2J", "\x1b[H", "\x1b[1m", "\x1b[2m", "\x1b[0m"
GREEN, YELLOW, RED, CYAN = "\x1b[32m", "\x1b[33m", "\x1b[31m", "\x1b[36m"


def tail_bytes(path, n=16384):
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - n))
            return f.read(), size
    except OSError:
        return b"", 0


def tail_lines(path, n=60):
    data, _ = tail_bytes(path, 200 * n)
    out = []
    for line in data.decode("ascii", "replace").splitlines():
        if line and not line.startswith("%"):
            f = line.split()
            if len(f) >= 15:
                out.append(f)
    return out[-n:]


def parse_solution(f):
    e, n, u = map(float, f[2:5])
    return {
        "time": f[1][:8],
        "e": e, "n": n, "u": u,
        "q": int(f[5]), "ns": int(f[6]),
        "sd": tuple(map(float, f[7:10])),
        "age": float(f[13]), "ratio": float(f[14]),
        "len": math.sqrt(e * e + n * n + u * u),
        "hdg": math.degrees(math.atan2(e, n)) % 360,
        "pitch": math.degrees(math.atan2(u, math.hypot(e, n))),
    }


def receiver_info(path):
    """Latest GGA + per-constellation satellites/SNR from the newest GSV burst."""
    data, size = tail_bytes(path)
    info = {"bytes": size, "fix": "?", "sats": "?", "hdop": "?", "utc": "?", "gsv": {}}
    gga = GGA_RE.findall(data)
    if gga:
        g = gga[-1].decode("ascii", "replace").split(",")
        if len(g) >= 8:
            info["utc"] = g[0][:2] + ":" + g[0][2:4] + ":" + g[0][4:6] if len(g[0]) >= 6 else "?"
            info["fix"] = GGA_Q.get(g[5], g[5])
            info["sats"] = g[6]
            info["hdop"] = g[7]
    # Take GSV sentences after the last GGA's predecessor: just use the last ~1 s worth.
    snr = {}
    for talker, body in GSV_RE.findall(data[-4000:]):
        sys_ = TALKER.get(talker.decode(), talker.decode())
        parts = body.decode("ascii", "replace").split(",")
        # fields: total, idx, inview, then groups of 4 (prn, elev, az, snr), last field = signal id
        for k in range(3, len(parts) - 3, 4):
            prn, s = parts[k], parts[k + 3]
            if prn and s:
                try:
                    snr.setdefault(sys_, {})[prn] = max(snr.get(sys_, {}).get(prn, 0), int(s))
                except ValueError:
                    pass
    info["gsv"] = snr
    return info


def circ_mean(degs):
    if not degs:
        return None, None
    s = sum(math.sin(math.radians(d)) for d in degs)
    c = sum(math.cos(math.radians(d)) for d in degs)
    mean = math.degrees(math.atan2(s, c)) % 360
    r = math.hypot(s, c) / len(degs)
    spread = math.degrees(math.sqrt(-2 * math.log(r))) if 0 < r < 1 else 0.0
    return mean, spread


def compass_rose(hdg):
    pts = ["N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
           "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"]
    return pts[int((hdg + 11.25) // 22.5) % 16]


def tape(hdg, width=41):
    """A heading tape centred on hdg, ticks every 5 deg, labels every 30."""
    half = width // 2
    top, bot = [], []
    for i in range(-half, half + 1):
        d = (round(hdg) + i * 2) % 360
        top.append("|" if d % 10 == 0 else ("." if d % 5 == 0 else " "))
    labels = [" "] * width
    for i in range(-half, half + 1):
        d = (round(hdg) + i * 2) % 360
        if d % 30 == 0:
            lab = {0: "N", 90: "E", 180: "S", 270: "W"}.get(d, str(d))
            pos = i + half - len(lab) // 2
            for j, ch in enumerate(lab):
                if 0 <= pos + j < width:
                    labels[pos + j] = ch
    bot = " " * half + "^" + " " * half
    return "".join(labels), "".join(top), bot


def render(run_dir, args, hist):
    lines = []
    sols = [parse_solution(f) for f in tail_lines(os.path.join(run_dir, "live.pos"))]
    now = time.strftime("%H:%M:%S")
    lines.append(f"{BOLD}GPS COMPASS{RST}  {DIM}{run_dir}{RST}   {now}")
    lines.append("")

    if not sols:
        lines.append(f"{YELLOW}waiting for solutions in live.pos ...{RST}")
    else:
        s = sols[-1]
        len_ok = abs(s["len"] - args.baseline) <= args.tol
        if s["q"] == 1 and len_ok:
            state, col = "FIX  (heading trusted)", GREEN
        elif s["q"] == 1:
            state, col = "FIX REJECTED (length mismatch)", RED
        elif s["q"] == 2:
            state, col = "FLOAT (heading not trusted)", YELLOW
        else:
            state, col = f"{QNAME.get(s['q'], s['q'])} (no carrier-phase solution)", RED

        trusted = [x["hdg"] for x in sols[-10:]
                   if x["q"] == 1 and abs(x["len"] - args.baseline) <= args.tol]
        mean10, spread10 = circ_mean(trusted)
        allmean, allspread = circ_mean([x["hdg"] for x in sols[-10:]])

        lab, ticks, ptr = tape(s["hdg"])
        lines.append(f"   {col}{BOLD}HEADING {s['hdg']:6.1f}°  {compass_rose(s['hdg']):>3s}{RST}"
                     f"     pitch {s['pitch']:+5.1f}°")
        lines.append(f"   {CYAN}{lab}{RST}")
        lines.append(f"   {ticks}")
        lines.append(f"   {col}{ptr}{RST}")
        lines.append(f"   status: {col}{state}{RST}")
        if mean10 is not None:
            lines.append(f"   10 s trusted mean {mean10:6.1f}°  ±{spread10:.1f}°  ({len(trusted)} epochs)")
        else:
            lines.append(f"   10 s mean (untrusted) {allmean:6.1f}°  ±{allspread:.1f}°")
        lines.append("")
        lcol = GREEN if len_ok else RED
        lines.append(f"{BOLD}BASELINE{RST}  (rover - base, {s['time']} GPST)")
        lines.append(f"   E {s['e']:+8.3f}  N {s['n']:+8.3f}  U {s['u']:+8.3f} m")
        lines.append(f"   length {lcol}{s['len']:.3f} m{RST}  (expected {args.baseline:.3f} ± {args.tol:.3f})"
                     f"   err {1000 * (s['len'] - args.baseline):+.0f} mm")
        lines.append(f"   sd e/n/u {s['sd'][0]:.3f}/{s['sd'][1]:.3f}/{s['sd'][2]:.3f} m"
                     f"   sats {s['ns']}   ratio {s['ratio']:.1f}   age {s['age']:.1f}s")

        hist.extend(sols[-1:])
        counts = {}
        for x in sols:
            counts[QNAME.get(x["q"], str(x["q"]))] = counts.get(QNAME.get(x["q"], str(x["q"])), 0) + 1
        lines.append(f"   last {len(sols)} s: " + "  ".join(f"{k} {v}" for k, v in sorted(counts.items())))
        spark = "".join({1: f"{GREEN}█", 2: f"{YELLOW}▄", 4: f"{RED}▁", 5: f"{RED}▁"}.get(x["q"], f"{RED}·")
                        for x in sols[-60:]) + RST
        lines.append(f"   {spark}  {DIM}(█ fix ▄ float ▁ other, newest right){RST}")

    lines.append("")
    lines.append(f"{BOLD}RECEIVERS{RST}")
    for name in ("base", "rover"):
        r = receiver_info(os.path.join(run_dir, f"{name}.rtcm3"))
        gsv = r["gsv"]
        per = "  ".join(f"{k} {len(v)}" for k, v in sorted(gsv.items()))
        allsnr = [x for v in gsv.values() for x in v.values()]
        snr = f"SNR avg {sum(allsnr) / len(allsnr):.0f} max {max(allsnr)} dB-Hz" if allsnr else "SNR -"
        lines.append(f"   {name:5s} fix {r['fix']:<9s} used {r['sats']:>2s}  HDOP {r['hdop']:<5s}"
                     f" UTC {r['utc']}  log {r['bytes'] // 1024} KB")
        lines.append(f"         in view: {per or '-'}   {snr}")
    lines.append("")
    lines.append(f"{DIM}Ctrl-C to quit{RST}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--baseline", type=float, default=0.893, help="measured antenna spacing, m")
    ap.add_argument("--tol", type=float, default=0.05, help="accepted length error for a fix, m")
    ap.add_argument("--once", action="store_true", help="print one frame without ANSI clear and exit")
    args = ap.parse_args()
    hist = deque(maxlen=600)
    if args.once:
        print(render(args.run_dir, args, hist))
        return
    try:
        sys.stdout.write(CLR)
        while True:
            frame = render(args.run_dir, args, hist)
            sys.stdout.write(HOME + "\n".join(l + "\x1b[K" for l in frame.split("\n")) + "\x1b[J")
            sys.stdout.flush()
            time.sleep(1)
    except KeyboardInterrupt:
        sys.stdout.write(RST + "\n")


if __name__ == "__main__":
    main()
