#!/usr/bin/env python3
"""The whole heading chain end to end: inputs for the C (firmware/tests/test_chain.c) and the Python's score.

A recording with an IMU is replayed as the live service sees it: both receivers' raw bytes fed in pieces (the
schedule of tools/make_solver_vectors.py --stream), the IMU 0.3 s ahead of each epoch (fixes reach the filter
late), the solver aided by the filter once it runs. Nothing the Python computes is fed to the C: each side's fixes
and published headings are scored against meta.json's truth, the same way (as the snow-bank comparison in
docs/findings.md scores them).

Output (the recording's sky and position: under build/ only, never committed):
  <out>          text: source,<dataset dir>  mount,<rover side>,<heading offset deg>  imu,<file>
                 speed,<m/s>: the base's RMC speed over ground, before the next feed (as the service sets it)
                 feed,<role>,<from>,<to>,<t_us>: feed these bytes, the IMU first up to t_us (0: as it is),
                 truth lines (make_solver_vectors.truth_lines), and py,<metric>=<value>,... (the Python's score)
  <out>.imu      binary IMU samples, little-endian: int64 t_us (GPS microseconds), 3 double gyro (rad/s, body
                 FRD), 3 double acc (m/s^2, body FRD)
"""
import argparse, json, math, pathlib, struct, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tools"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import make_solver_vectors as msv  # noqa: E402
from compass import geo, io  # noqa: E402
from compass import solver as solver_mod  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.fusion.fusion import Fusion  # noqa: E402
from compass.fusion.imu_stream import ImuStream  # noqa: E402
from compass.orbits import EphStore  # noqa: E402
from compass.receiver import ReceiverDecoder  # noqa: E402
from compass.service import nmea  # noqa: E402

LATE_S = 0.3
FALSE_DEG = 5.0       # a fix this far from the truth is false (a wrong integer set sits 4-5 deg off or more)


class Score:
    """The snow-bank comparison's metrics: fixes against the truth segments and the published heading's error.
    test_chain.c keeps the same counts."""

    def __init__(self, segments):
        self.seg = segments       # (from tow ms, to tow ms, baseline azimuth, tol)
        self.true = self.unconfirmed = self.false = self.false_fed = self.published = 0
        self.pub_solver = self.pub_fused = 0     # what the service sends (compass/service/app.py)
        self.err = []

    def truth(self, tow):
        return next(((az, tol) for a, b, az, tol in self.seg if a <= tow < b), None)

    def add(self, sol, fed, published_az):
        tr = self.truth(sol.tow_ms)
        if tr is None:
            return
        az, tol = tr
        if sol.state == "TRACK" and sol.baseline_enu:
            dev = geo.angdiff(geo.azimuth_deg(sol.baseline_enu), az)
            if dev <= tol:
                if "unconfirmed" in sol.flags:
                    self.unconfirmed += 1
                else:
                    self.true += 1
            if dev > FALSE_DEG:
                self.false += 1
                self.false_fed += fed
        if published_az is not None:
            self.published += 1
            self.err.append(geo.angdiff(published_az, az))

    def line(self, counts) -> str:
        e = np.array(self.err) if self.err else np.zeros(1)
        vals = dict(true=self.true, unconfirmed=self.unconfirmed, false=self.false, false_fed=self.false_fed,
                    gated=counts["gated"], accepted=counts["accepted"], resets=counts["resets"],
                    published=self.published, pub_solver=self.pub_solver, pub_fused=self.pub_fused,
                    err_p50=float(np.median(e)), err_p95=float(np.percentile(e, 95)),
                    err_max=float(e.max()))
        return ",".join(f"{k}={v:.4f}" if isinstance(v, float) else f"{k}={v}" for k, v in vals.items())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", type=pathlib.Path, required=True, help="a recording with imu.bin and truth")
    ap.add_argument("--out", type=pathlib.Path, required=True, help="output file, under build/")
    ap.add_argument("--max-epochs", type=int)
    ap.add_argument("--rover-side", choices=("port", "starboard"), help="when meta.json has none (a new capture)")
    ap.add_argument("--heading-offset", type=float, help="degrees; default meta.json's, or 0")
    a = ap.parse_args()
    out = a.out.resolve()
    if (ROOT / "build").resolve() not in out.parents:
        ap.error("the vectors reveal the recording location: --out must be under build/")
    out.parent.mkdir(parents=True, exist_ok=True)
    d = a.dataset.resolve()
    meta = json.loads((d / "meta.json").read_text())
    side = a.rover_side or meta.get("rover_side")
    if side is None:
        ap.error("meta.json has no rover_side: give --rover-side")
    offset = a.heading_offset if a.heading_offset is not None else meta.get("heading_offset_deg", 0.0)

    samples = ImuStream().feed((d / "imu.bin").read_bytes())
    imu_path = out.with_name(out.name + ".imu")
    with open(imu_path, "wb") as f:
        for s in samples:
            f.write(struct.pack("<q6d", round(s.t * 1e6), *s.gyro, *s.acc))
    week0 = math.floor(samples[0].t / 604800.0) * 604800.0

    data = [(d / "base.rtcm3").read_bytes(), (d / "rover.rtcm3").read_bytes()]
    store = EphStore()
    dec = [ReceiverDecoder(store.add), ReceiverDecoder(store.add)]
    pairer = io.Pairer()
    cfg = Config(rover_side=side, heading_offset_deg=offset, baseline_m=meta["baseline_m"])
    s = solver_mod.Solver(cfg, store)
    fu = Fusion(side, offset)
    nmea_x = nmea.NmeaExtractor()
    lines, score, k, n, t0, last_tick = [], Score([]), 0, 0, None, None
    for role, x, y in msv.schedule(data):
        if a.max_epochs is not None and n >= a.max_epochs:
            break
        imu_to = 0      # the IMU is fed up to here before this piece's bytes (0: the piece completes no epoch)
        if role == 0:   # compass.service.app.on_bytes: the base's RMC sets the speed before the epochs
            for snt in nmea_x.feed(data[role][x:y]):
                v = nmea.rmc_speed_mps(snt)
                if v is not None:
                    fu.set_speed(v)
                    lines.append(f"speed,{v!r}\n")
        for ep in dec[role].feed(data[role][x:y]):
            for base, rover in pairer.add(("base", "rover")[role], ep):
                if t0 is None:
                    t0 = base.tow_ms
                    score.seg = [tuple(float(v) for v in ln.strip().split(",")[1:])
                                 for ln in msv.truth_lines(meta, t0)]
                imu_to = round((week0 + base.tow_ms / 1000.0 + LATE_S) * 1e6)
                while k < len(samples) and samples[k].t <= week0 + base.tow_ms / 1000.0 + LATE_S:
                    fu.filter.step(samples[k])
                    tick = math.floor(samples[k].t * 10.0)           # publish_fused, at 10 Hz of IMU time
                    if tick != last_tick:
                        last_tick = tick
                        score.pub_fused += fu.heading() is not None
                    k += 1
                sol = s.step(base, rover, aid=fu.aid)
                r = fu.on_solution(sol)
                # on_epoch: the solver's heading while there is no fused one, unless gated or unconfirmed
                held = (r is not None and not r.accepted and r.reason == "gate") or "unconfirmed" in sol.flags
                if sol.state == "TRACK" and sol.heading_deg is not None and fu.heading() is None and not held:
                    score.pub_solver += 1
                score.add(sol, r is not None and r.accepted,
                          fu.filter.baseline_azimuth_deg() if fu.heading() is not None else None)
                n += 1
        lines.append(f"feed,{role},{x},{y},{imu_to}\n")
    with open(out, "w") as f:
        f.write("# generated by tools/make_chain_vectors.py\n")
        f.write(f"source,{d}\nmount,{side},{offset!r}\nimu,{imu_path.name}\n")
        f.write(f"cfg,baseline_m,{meta['baseline_m']!r}\n")
        f.writelines(lines)
        f.writelines(msv.truth_lines(meta, t0) if t0 is not None else [])
        f.write("py," + score.line(fu.counts) + "\n")
    print(f"{n} epochs; Python: {score.line(fu.counts)}")


if __name__ == "__main__":
    main()
