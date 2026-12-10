#!/usr/bin/env python3
"""Heading/pitch from carrier phase with the Ambiguity Function Method (AFM).

With a known antenna spacing L, every candidate orientation (heading h, pitch p) predicts the
double-differenced (DD) carrier phase of each satellite pair. Only the fractional part of the
measured DD phase is used, so integer ambiguities, cycle slips and code noise don't matter:

    AF(h, p) = | mean_s exp(2*pi*i * (DDobs_s - DDpred_s(h, p))) |      (1 = perfect match)

The rod is assumed static within a window, so AF surfaces of all epochs in the window are
averaged; the true orientation reinforces while false peaks wash out.

Satellite directions come from the receivers' own NMEA GSV (1 degree resolution).
Heading = direction from base antenna to rover antenna, degrees true; pitch up positive.

Usage: afm.py DATASET [--window 30] [--snr 33] [--elev 15]
       (runs tools/prepare.py into build/ first if needed)
"""
import argparse, json, math, pathlib, subprocess, sys
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import gnsslog  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
C = 299792458.0
LAM = {"G": C / 1575.42e6, "E": C / 1575.42e6, "C": C / 1561.098e6}  # L1 / E1 / B1I
TALKER = {"GP": "G", "GA": "E", "GB": "C"}


def read_obs(fn):
    """{gpst_second_of_day: {sat: (phase_cycles, slip_flag, snr)}} for L1-band phase."""
    types, data, hdr, t = {}, {}, True, None
    for l in open(fn):
        if hdr:
            if "SYS / # / OBS TYPES" in l:
                types[l[0]] = l[7:58].split()
            hdr = "END OF HEADER" not in l
            continue
        if l.startswith(">"):
            f = l[1:].split()
            t = int(f[3]) * 3600 + int(f[4]) * 60 + round(float(f[5]))
            data[t] = {}
            continue
        if l[0] not in LAM:
            continue
        v = {}
        for k, ty in enumerate(types.get(l[0], [])):
            s = l[3 + 16 * k:3 + 16 * k + 14].strip()
            lli = l[3 + 16 * k + 14:3 + 16 * k + 15].strip()
            if s:
                v[ty] = (float(s), int(lli) if lli else 0)
        L = next((x for k, x in v.items() if k[0] == "L" and k[1] in "12"), None)
        S = next((x[0] for k, x in v.items() if k[0] == "S" and k[1] in "12"), None)
        if L and S is not None:
            data[t][l[:3].replace(" ", "0")] = (L[0], L[1] & 1, S)
    return data


def read_azel(raw: bytes):
    """{gpst_second_of_day: {sat: (az, el)}} from GGA-timestamped GSV bursts."""
    out, cur, t = {}, {}, None
    for _, kind, f in gnsslog.sentences(raw, ("GGA", "GSV")):
        if kind.endswith("GGA") and len(f[0]) >= 6:
            if t is not None and cur:
                out[t] = cur
            t = (int(f[0][:2]) * 3600 + int(f[0][2:4]) * 60 + round(float(f[0][4:])) + 18) % 86400
            cur = {}
        elif kind.endswith("GSV") and kind[:2] in TALKER:
            for k in range(3, len(f) - 3, 4):
                if f[k] and f[k + 1] and f[k + 2]:
                    cur[f"{TALKER[kind[:2]]}{int(f[k]):02d}"] = (float(f[k + 2]), float(f[k + 1]))
    if t is not None and cur:
        out[t] = cur
    return out


def los(az, el):
    a, e = math.radians(az), math.radians(el)
    return np.array([math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), math.sin(e)])  # ENU


def candidates(hs, ps, L):
    H, P = np.meshgrid(np.radians(hs), np.radians(ps), indexing="ij")
    return L * np.stack([np.cos(P) * np.sin(H), np.cos(P) * np.cos(H), np.sin(P)], -1)


def epoch_dd(b, r, ae, snr_min, el_min):
    """Per-constellation DDs vs the highest satellite: (dd_frac, los_diff, lam) arrays or None."""
    rows = []
    for s in set(b) & set(r):
        (Lb, sb, Sb), (Lr, sr, Sr) = b[s], r[s]
        if sb or sr or min(Sb, Sr) < snr_min or s not in ae or ae[s][1] < el_min:
            continue
        rows.append((s, Lr - Lb, los(*ae[s])))
    dd, dl, lam = [], [], []
    for sysc in "GEC":
        g = [x for x in rows if x[0][0] == sysc]
        if len(g) < 2:
            continue
        ref = max(g, key=lambda x: x[2][2])
        for s, sd, e in g:
            if s != ref[0]:
                dd.append((sd - ref[1]) % 1.0)
                # rover = base + b, so the rover's range to the sat is shorter by e.b
                dl.append(-(e - ref[2]))
                lam.append(LAM[sysc])
    if len(dd) < 5:
        return None
    return np.array(dd), np.array(dl), np.array(lam)


def af_surface(B, dd, dl, lam):
    pred = np.einsum("hpk,sk->hps", B, dl) / lam[None, None, :]
    return np.abs(np.exp(2j * np.pi * (dd[None, None, :] - pred)).sum(-1)) / len(dd)


def peaks(af, hs, ps, k=2, sep=6.0):
    a, out = af.copy(), []
    for _ in range(k):
        i, j = np.unravel_index(np.argmax(a), a.shape)
        out.append((hs[i], ps[j], a[i, j]))
        dh = np.minimum(np.abs(hs[:, None] - hs[i]), 360 - np.abs(hs[:, None] - hs[i]))
        a[(dh < sep) & (np.abs(ps[None, :] - ps[j]) < sep)] = 0
    return out


def refine(epochs, h0, p0, L):
    hs = (h0 + np.arange(-1.0, 1.001, 0.05)) % 360
    ps = p0 + np.arange(-1.0, 1.001, 0.05)
    B = candidates(hs, ps, L)
    acc = np.mean(np.stack([af_surface(B, *e) for e in epochs]), axis=0)
    i, j = np.unravel_index(np.argmax(acc), acc.shape)
    return hs[i], ps[j], acc[i, j]


def circ_stats(degs):
    s, c = np.sin(np.radians(degs)).mean(), np.cos(np.radians(degs)).mean()
    r = math.hypot(s, c)
    return math.degrees(math.atan2(s, c)) % 360, math.degrees(math.sqrt(-2 * math.log(r))) if r < 1 else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset")
    ap.add_argument("--window", type=int, default=30, help="seconds per accumulation window")
    ap.add_argument("--snr", type=float, default=33, help="min C/N0 on both receivers (dB-Hz)")
    ap.add_argument("--elev", type=float, default=15, help="min elevation (deg)")
    ap.add_argument("--margin", type=float, default=0.05, help="min AF lead over 2nd peak to trust")
    ap.add_argument("--max-epochs", type=int, default=0, help="only the first N epochs (0 = all)")
    a = ap.parse_args()
    ds = pathlib.Path(a.dataset).resolve()
    meta = json.loads((ds / "meta.json").read_text())
    wins = solve(ds, a.window, a.snr, a.elev, a.margin, a.max_epochs)
    print(f"{ds.name}: L={meta['baseline_m']} m, window {a.window}s, SNR>={a.snr}, elev>={a.elev}")
    print("  start     n   heading  pitch    AF   2nd   lead")
    for w in wins:
        if w["heading"] is None:
            print(f"  {w['start']} {w['n']:3d}   (too few usable epochs)")
        else:
            print(f"  {w['start']} {w['n']:3d}   {w['heading']:6.2f}  {w['pitch']:+6.2f}  {w['af']:.2f}  "
                  f"{w['af2']:.2f}  {w['af'] - w['af2']:+.2f}" + ("  OK" if w["trusted"] else ""))
    print()
    s = summary(wins)
    if s:
        print(f"trusted windows {s['n']}: heading {s['heading']:.1f} deg (sd {s['sd']:.1f}), pitch {s['pitch']:+.1f} deg")
    else:
        print("no trusted windows")
    truth = meta.get("truth", {})
    if truth.get("heading_deg") is not None:
        print(f"truth: {truth['heading_deg']} deg ± {truth.get('heading_tol_deg', '?')} ({truth.get('source', '')})")


def load(ds):
    """Prepare (if needed) and load a dataset: (base_obs, rover_obs, azel, baseline_m)."""
    ds = pathlib.Path(ds).resolve()
    meta = json.loads((ds / "meta.json").read_text())
    if ds.is_relative_to(ROOT / "data"):
        work = ROOT / "build" / ds.relative_to(ROOT / "data")
    else:  # e.g. a fresh capture in build/: keep RINEX in a sibling folder
        work = ds.parent / f"{ds.name}.prep"
    if not (work / "rover.obs").exists():
        subprocess.run([sys.executable, str(ROOT / "tools/prepare.py"), str(ds), str(work)],
                       check=True, capture_output=True)
    return (read_obs(work / "base.obs"), read_obs(work / "rover.obs"),
            read_azel((ds / "base.rtcm3").read_bytes()), meta["baseline_m"])


def solve(ds, window=30, snr=33, elev=15, margin=0.05, max_epochs=0):
    """Run the windowed AFM over a dataset; returns a list of per-window dicts."""
    b, r, azel, L = load(ds)
    hs, ps = np.arange(0, 360, 0.5), np.arange(-40, 40.01, 0.5)
    B = candidates(hs, ps, L)
    times = sorted(set(b) & set(r))
    if max_epochs:
        times = times[:max_epochs]
    wins = []
    for w0 in range(0, len(times), window):
        eps = []
        for t in times[w0:w0 + window]:
            ae = azel.get(t) or azel.get(t - 1) or azel.get(t + 1)
            e = epoch_dd(b[t], r[t], ae, snr, elev) if ae else None
            if e is not None:
                eps.append(e)
        t = times[w0]
        w = {"start": f"{t // 3600:02d}:{t % 3600 // 60:02d}:{t % 60:02d}", "n": len(eps),
             "heading": None, "pitch": None, "af": None, "af2": None, "trusted": False}
        if len(eps) >= max(3, window // 3):
            acc = np.mean(np.stack([af_surface(B, *e) for e in eps]), axis=0)
            (h1, p1, _), (_, _, v2) = peaks(acc, hs, ps)
            h, p, v = refine(eps, h1, p1, L)
            w.update(heading=float(h), pitch=float(p), af=float(v), af2=float(v2), trusted=bool(v - v2 >= margin))
        wins.append(w)
    return wins


def summary(wins):
    """Circular mean heading over trusted windows, or None."""
    t = [w for w in wins if w["trusted"]]
    if not t:
        return None
    mh, sh = circ_stats([w["heading"] for w in t])
    return {"n": len(t), "heading": mh, "sd": sh, "pitch": float(np.mean([w["pitch"] for w in t]))}


if __name__ == "__main__":
    main()
