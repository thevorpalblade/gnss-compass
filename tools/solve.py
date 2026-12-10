#!/usr/bin/env python3
"""Run the heading solver on a dataset (replay) or on live receiver streams.

Usage:
  solve.py DATASET [--set key=value ...] [--out FILE]
  solve.py --base tcp://host:2101 --rover tcp://host:2102 [--set ...] [--eph-cache build/eph.json]
  (serial:///dev/ttyACM2 also works as a URL; MSM output is enabled on connect)
Dataset replay writes JSONL to build/solve/<dataset>.jsonl and prints a summary. With no mount
configured (rover_side), heading = baseline azimuth base -> rover, the dataset convention.
"""
import argparse, dataclasses, json, pathlib, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from compass import geo, io  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.solver import Solver  # noqa: E402


def make_config(sets) -> Config:
    kw = {}
    types = {f.name: f.type for f in dataclasses.fields(Config)}
    for s in sets or []:
        k, v = s.split("=", 1)
        if k not in types:
            raise SystemExit(f"unknown config key {k!r}")
        t = types[k]
        kw[k] = None if v == "None" else int(v) if t is int else float(v) if t is float else v
    return Config(**kw)


def run_dataset(path, cfg: Config) -> list:
    store = EphStore()
    pairs = io.replay(path, store)
    s = Solver(cfg, store)
    return [s.step(b, r) for b, r in pairs]


def summarise(sols, meta) -> dict:
    truth = (meta or {}).get("truth", {}) or {}
    hd = [x.heading_deg for x in sols if x.heading_deg is not None]
    states: dict = {}
    for x in sols:
        states[x.state] = states.get(x.state, 0) + 1
    if truth.get("heading_deg") is None:
        false = len(hd)
    else:
        tol = truth.get("heading_tol_deg", 10)
        false = sum(geo.angdiff(h, truth["heading_deg"]) > tol for h in hd)
    med = geo.circ_median(hd) if hd else None
    spread = None
    if hd:
        d = sorted(geo.angdiff(h, med) for h in hd)
        spread = d[int(0.95 * (len(d) - 1))]
    return {"epochs": len(sols), "states": states, "availability": len(hd) / max(len(sols), 1),
            "heading_median": med, "heading_spread_p95": spread, "false_fixes": false}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", nargs="?")
    ap.add_argument("--base")
    ap.add_argument("--rover")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    ap.add_argument("--out")
    ap.add_argument("--eph-cache", default=str(ROOT / "build/eph.json"))
    a = ap.parse_args()
    cfg = make_config(a.set)
    if a.dataset:
        ds = pathlib.Path(a.dataset).resolve()
        meta = json.loads((ds / "meta.json").read_text()) if (ds / "meta.json").exists() else {}
        sols = run_dataset(ds, cfg)
        out = pathlib.Path(a.out) if a.out else ROOT / "build/solve" / f"{ds.name}.jsonl"
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w") as f:
            for x in sols:
                f.write(json.dumps(x.as_dict()) + "\n")
        print(json.dumps(summarise(sols, meta), indent=2))
        print(f"wrote {out}")
        return
    if not (a.base and a.rover):
        ap.error("give DATASET or both --base and --rover")
    store = EphStore.load(a.eph_cache)
    s = Solver(cfg, store)
    n = 0
    for b, r in io.live(a.base, a.rover, store):
        x = s.step(b, r)
        print(json.dumps(x.as_dict()), flush=True)
        n += 1
        if n % 60 == 0:
            pathlib.Path(a.eph_cache).parent.mkdir(parents=True, exist_ok=True)
            store.save(a.eph_cache)


if __name__ == "__main__":
    main()
