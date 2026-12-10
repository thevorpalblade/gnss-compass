#!/usr/bin/env python3
"""Live terminal view of the heading solver (laptop / development only).

Usage:
  compass_view.py --base serial:///dev/ttyACM2 --rover serial:///dev/ttyACM3 [--set key=value ...]
  compass_view.py --base tcp://gnss-compass.local:2101 --rover tcp://gnss-compass.local:2102
  compass_view.py DATASET [--speed 10]          replay a recorded dataset (0 = no delay)
Heading is green in TRACK and absent otherwise. Ctrl-C quits.
"""
import argparse, pathlib, sys, time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from compass import io  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.solver import Solver  # noqa: E402
from solve import make_config  # noqa: E402

GREEN, YELLOW, RED, DIM, RESET = "\033[32m", "\033[33m", "\033[31m", "\033[2m", "\033[0m"
MARK = {"TRACK": "█", "HOLD": "▄", "SEARCH": "▁"}


def render(sol, history) -> str:
    utc = (sol.tow_ms // 1000 - 18) % 86400
    lines = [f"GPS compass   {utc // 3600:02d}:{utc // 60 % 60:02d}:{utc % 60:02d} UTC   state {sol.state}"]
    if sol.heading_deg is not None:
        lines.append(f"{GREEN}  HEADING {sol.heading_deg:6.1f}°  ± {sol.sigma_heading_deg:.2f}°{RESET}")
        lines.append(f"  roll    {sol.roll_deg:6.1f}°  ± {sol.sigma_roll_deg:.2f}°")
        e, n, u = sol.baseline_enu
        lines.append(f"  baseline E {e:+.3f}  N {n:+.3f}  U {u:+.3f} m   length err {sol.length_err_m * 1000:+.1f} mm")
    else:
        lines.append(f"{YELLOW}  no heading{RESET}")
    ratio = f"{sol.ratio:.2f}" if sol.ratio not in (None, float('inf')) else "-"
    lines.append(f"  DDs {sol.n_dd}  systems {','.join(sol.systems) or '-'}  ratio {ratio}")
    if sol.flags:
        lines.append(f"{DIM}  flags {' '.join(sol.flags)}{RESET}")
    lines.append("  last 60 s: " + "".join(MARK.get(s, "?") for s in history[-60:]))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", nargs="?")
    ap.add_argument("--base")
    ap.add_argument("--rover")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--eph-cache", default=str(ROOT / "build/eph.json"))
    a = ap.parse_args()
    cfg = make_config(a.set)
    if a.dataset:
        store = EphStore()
        pairs = io.replay(a.dataset, store)
    elif a.base and a.rover:
        store = EphStore.load(a.eph_cache)
        pairs = io.live(a.base, a.rover, store)
    else:
        ap.error("give DATASET or both --base and --rover")
    s, hist = Solver(cfg, store), []
    try:
        for b, r in pairs:
            sol = s.step(b, r)
            hist.append(sol.state)
            sys.stdout.write("\033[H\033[J" + render(sol, hist) + "\n")
            sys.stdout.flush()
            if a.dataset and a.speed > 0:
                time.sleep(1.0 / a.speed)
    except KeyboardInterrupt:
        pass
    finally:
        if not a.dataset:
            store.save(a.eph_cache)


if __name__ == "__main__":
    main()
