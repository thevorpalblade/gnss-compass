#!/usr/bin/env python3
"""Write synthetic test vectors for the firmware host tests (tests/vectors/). Deterministic; re-run after
changing compass/imu and commit the result."""
import math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from compass.imu import ahrs, frames, magcal, sim  # noqa: E402

OUT = ROOT / "tests/vectors"
A = 0.5 * np.array([[1.05, 0.02, 0.0], [0.0, 0.95, 0.01], [0.0, 0.0, 1.0]])
B = np.array([0.08, -0.05, 0.12])


def ahrs_vectors():
    s = sim.boat(20, seed=11, A=A, b=B)
    cal = {"A": A, "b": B, "dip": math.radians(72)}
    f, mag = ahrs.Mahony(), None
    with open(OUT / "ahrs_in.csv", "w") as fi, open(OUT / "ahrs_out.csv", "w") as fo:
        for k in range(len(s["t"])):
            has_mag = k % 3 == 0                       # ~35 Hz, like a 40 Hz magnetometer
            if has_mag:
                mag = s["mag"][k]
            g, a = s["gyro"][k], s["acc"][k]
            m = mag if has_mag else (math.nan,) * 3
            fi.write(",".join(f"{v:.9g}" for v in (*g, *a, *m)) + "\n")
            if f.q is None:
                f.init(a)
            psi = None
            if mag is not None:
                r, p, _ = f.euler()
                psi = magcal.heading(cal, mag, p, r)
            f.update(g, a, 1 / 104, psi)
            if k % 10 == 9:
                fo.write(",".join(f"{v:.9g}" for v in (k, *f.euler(), f.rot_rate)) + "\n")
    (OUT / "ahrs_cal.csv").write_text(",".join(f"{v:.9g}" for v in (*A.ravel(), *B, math.radians(72))) + "\n")


def magcal_vectors():
    s = sim.boat(600, seed=12, A=A, b=B)
    rng = np.random.default_rng(13)
    bins = magcal.Bins()
    with open(OUT / "magcal_in.csv", "w") as fi:
        for k in range(0, len(s["t"]), 104):
            row = (*s["mag"][k], s["psi"][k] % (2 * math.pi), s["pitch"][k] + rng.normal(0, 0.003),
                   s["roll"][k] + rng.normal(0, 0.003))
            row = tuple(float(f"{v:.9g}") for v in row)   # what C will read
            fi.write(",".join(f"{v:.9g}" for v in row) + "\n")
            bins.add(row[:3], *row[3:])
    cal = magcal.fit(bins)
    rms = magcal.rms_deg(cal, bins.samples())
    (OUT / "magcal_out.csv").write_text(
        ",".join(f"{v:.12g}" for v in (*cal["A"].ravel(), *cal["b"], cal["dip"], rms)) + "\n")


def frame_vectors():
    fr = [frames.encode(frames.INERTIAL, 1_400_000_000_123_456, 1, 1, -2, 3, -4, 5, -6),
          frames.encode(frames.MAGNETIC, 7, 0, 1000, -2000, 3000),
          frames.encode(frames.PRESSURE, -8, 1, 4_150_000, -1234),
          frames.encode(frames.TIME, 9, 2, 3612, -15, -12400, 3)]
    (OUT / "frames.txt").write_text("".join(f.hex() + "\n" for f in fr))


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    ahrs_vectors()
    magcal_vectors()
    frame_vectors()
    print("wrote", sorted(p.name for p in OUT.iterdir()))
