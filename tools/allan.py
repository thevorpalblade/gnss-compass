"""Gyro noise from a still recording of the relay's raw IMU stream (TCP 2103 bytes, one or more files).

Usage: python3 tools/allan.py imu-1.bin [imu-2.bin ...]
Uses the longest stretch without gaps. Prints, per axis: mean offset, noise density (angle random walk),
bias instability, and the offset's temperature slope."""
import math, pathlib, sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from compass.fusion import allan  # noqa: E402
from compass.fusion.imu_stream import ImuStream  # noqa: E402


def load(paths):
    st = ImuStream()
    t, g, temp = [], [], []
    for p in paths:
        data = pathlib.Path(p).read_bytes()
        for i in range(0, len(data), 65536):
            for s in st.feed(data[i:i + 65536]):
                t.append(s.t)
                g.append(s.gyro)
                temp.append(st.temp_c if st.temp_c is not None else math.nan)
    return np.array(t), np.array(g), np.array(temp)


def longest_run(t, max_gap=0.1):
    cut = np.nonzero(np.diff(t) > max_gap)[0]
    edges = np.concatenate([[0], cut + 1, [len(t)]])
    i = int(np.argmax(np.diff(edges)))
    return edges[i], edges[i + 1]


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    t, g, temp = load(argv)
    if len(t) < 1000:
        print(f"only {len(t)} samples")
        return 1
    a, b = longest_run(t)
    t, g, temp = t[a:b], g[a:b], temp[a:b]
    fs = (len(t) - 1) / (t[-1] - t[0])
    print(f"{len(t)} samples over {(t[-1] - t[0]) / 3600:.2f} h at {fs:.2f} Hz; "
          f"temperature {np.nanmin(temp):.1f}..{np.nanmax(temp):.1f} C")
    print(f"{'axis':4s} {'offset deg/s':>12s} {'ARW deg/sqrt(h)':>16s} {'noise deg/s/sqrt(Hz)':>21s} "
          f"{'bias inst. deg/h':>16s} {'temp slope deg/s/C':>19s}")
    for k, name in enumerate("xyz"):
        r = np.degrees(g[:, k])
        taus, ad = allan.adev(r, fs)
        n = allan.noise_density(taus, ad)
        bi = allan.bias_instability(taus, ad) * 3600
        ok = ~np.isnan(temp)
        sl = allan.temperature_slope(t[ok], r[ok], temp[ok]) if ok.sum() > 1000 else None
        print(f"{name:4s} {r.mean():12.3f} {n * 60:16.3f} {n:21.4f} {bi:16.1f} "
              f"{'-' if sl is None else f'{sl:19.4f}'}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
