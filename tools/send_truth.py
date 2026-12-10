#!/usr/bin/env python3
"""Stand-in for the Pi service: run the heading solver on the relay's streams and send `truth` lines to the
relay's status port while the solver tracks with fixed integers.

Usage: send_truth.py --relay HOST [--variation DEG] [--set rover_side=starboard --set heading_offset_deg=0]
The variation (degrees east positive) comes from a chart or the world magnetic model for your position."""
import argparse, pathlib, socket, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
from compass import io  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.solver import Solver  # noqa: E402
from solve import make_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--relay", required=True)
    ap.add_argument("--variation", type=float, default=0.0)
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = ap.parse_args()
    cfg, store = make_config(a.set), EphStore()
    solver = Solver(cfg, store)
    status = socket.create_connection((a.relay, 2100), timeout=10)
    status.settimeout(0.05)
    sent = 0
    for b, r in io.live(f"tcp://{a.relay}:2101", f"tcp://{a.relay}:2102", store):
        sol = solver.step(b, r)
        if sol.state == "TRACK" and sol.heading_deg is not None and sol.sigma_heading_deg is not None:
            status.sendall(f"truth {sol.tow_ms} {sol.heading_deg:.3f} {sol.sigma_heading_deg:.3f} "
                           f"{a.variation:.2f}\n".encode())
            sent += 1
        try:
            reply = status.recv(4096).decode(errors="replace").strip()
        except (socket.timeout, BlockingIOError):
            reply = ""
        print(f"{sol.tow_ms} {sol.state:6s} hdg {sol.heading_deg if sol.heading_deg is not None else '-':>8} "
              f"sent {sent} {reply}", flush=True)


if __name__ == "__main__":
    main()
