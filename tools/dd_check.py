#!/usr/bin/env python3
"""Double-difference carrier-phase and code stability check between two RINEX 3 obs files.
For a static short baseline, DD phase (m) should drift only ~mm/min and DD code should
agree with DD phase up to a constant (the ambiguity). Prints per-satellite stats.
Usage: dd_check.py BASE.obs ROVER.obs SYS(G/E/C) [BAND 1|5|2]"""
import sys, statistics as st

C = 299792458.0
FREQ = {("G", "1"): 1575.42e6, ("G", "5"): 1176.45e6, ("E", "1"): 1575.42e6,
        ("E", "5"): 1176.45e6, ("C", "2"): 1561.098e6, ("C", "5"): 1176.45e6}


def read(fn, sysc, band):
    types, data, hdr, t = {}, {}, True, None
    for l in open(fn):
        if hdr:
            if "SYS / # / OBS TYPES" in l and l[0] == sysc:
                types = l[7:58].split()
            hdr = "END OF HEADER" not in l
            continue
        if l.startswith(">"):
            t = l[2:29]
            data[t] = {}
            continue
        if l[0] != sysc:
            continue
        vals = {}
        for k, ty in enumerate(types):
            s = l[3 + 16 * k:3 + 16 * k + 14].strip()
            lli = l[3 + 16 * k + 14:3 + 16 * k + 15].strip()
            if s:
                vals[ty] = (float(s), lli)
        cc = next((v for k, v in vals.items() if k[0] == "C" and k[1] == band), None)
        ll = next((v for k, v in vals.items() if k[0] == "L" and k[1] == band), None)
        if cc and ll:
            data[t][l[:3]] = (cc[0], ll[0], ll[1])
    return data


def main():
    bfn, rfn, sysc = sys.argv[1:4]
    band = sys.argv[4] if len(sys.argv) > 4 else ("2" if sysc == "C" else "1")
    lam = C / FREQ[(sysc, band)]
    b, r = read(bfn, sysc, band), read(rfn, sysc, band)
    epochs = sorted(set(b) & set(r))
    # reference sat: the one present in most epochs
    cnt = {}
    for t in epochs:
        for s in set(b[t]) & set(r[t]):
            cnt[s] = cnt.get(s, 0) + 1
    if not cnt:
        sys.exit("no common satellites")
    ref = max(cnt, key=cnt.get)
    print(f"{sysc} band {band}  lambda {lam:.4f} m  epochs {len(epochs)}  ref {ref}")
    series = {}
    for t in epochs:
        if ref not in b[t] or ref not in r[t]:
            continue
        sdc_ref = r[t][ref][0] - b[t][ref][0]
        sdl_ref = (r[t][ref][1] - b[t][ref][1]) * lam
        for s in set(b[t]) & set(r[t]):
            if s == ref:
                continue
            ddc = (r[t][s][0] - b[t][s][0]) - sdc_ref
            ddl = (r[t][s][1] - b[t][s][1]) * lam - sdl_ref
            slip = bool(r[t][s][2] or b[t][s][2])
            series.setdefault(s, []).append((t, ddc, ddl, slip))
    print(" sat   n   DDphase drift  max step(cyc)  half-cyc steps  code-phase: mean  sd   (m)  slips")
    for s, v in sorted(series.items()):
        if len(v) < 20:
            continue
        ddl = [x[2] for x in v]
        steps = [(ddl[i] - ddl[i - 1]) / lam for i in range(1, len(ddl))]
        cmp_ = [x[1] - x[2] for x in v]
        drift = (ddl[-1] - ddl[0])
        big = max(abs(x) for x in steps)
        half = sum(1 for x in steps if 0.35 < abs(x) % 1 < 0.65)
        print(f" {s} {len(v):4d}  {drift:+9.3f} m   {big:9.2f}      {half:4d}        "
              f"{st.mean(cmp_):+8.2f} {st.pstdev(cmp_):5.2f}      {sum(x[3] for x in v)}")


main()
