#!/usr/bin/env python3
"""The heading the relay computed on core 1 against the host C's replay of the same recording.

A capture made with `tools/capture.py ... --imu tcp://relay:2103 --sk tcp://relay:2104` holds the receivers' bytes,
the IMU and the relay's SignalK lines with their arrival times (sk.log). This replays the bytes and the IMU through
the same C chain on the host (tools/make_chain_vectors.py, firmware/tests/test_chain.c --dump), takes the relay's
navigation.headingTrue from $source gnss-relay.compass, and matches each with the host's heading nearest in time.
The bytes are the same; the IMU differs only by the relay's float conversion, and the relay's timing (when the IMU
and each epoch arrive) differs from the replay's, so the two should agree closely but not exactly.

Usage: compare_pico.py <capture dir> [--rover-side starboard] [--heading-offset 0]
Writes its intermediate files under build/fx-vectors/ (they hold the recording's sky).
"""
import argparse, json, math, pathlib, subprocess, sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import vcache  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
GPS_UNIX_S = 315964800      # 1980-01-06 in unix seconds
LEAP_S = 18                 # GPS - UTC (as firmware/apps/gnss_relay/receiver.c)
SOURCE = "gnss-relay.compass"
MATCH_S = 0.5               # a relay heading with no host heading this close in time is unmatched


def relay_headings(path: pathlib.Path):
    """(GPS us of arrival, deg) for each headingTrue from the relay's core 1."""
    out = []
    for line in path.read_text().splitlines():
        t, _, msg = line.partition(" ")
        try:
            d = json.loads(msg)
        except json.JSONDecodeError:
            continue
        for u in d.get("updates", []):
            if u.get("$source") != SOURCE:
                continue
            for v in u.get("values", []):
                if v.get("path") == "navigation.headingTrue" and v.get("value") is not None:
                    gps_us = round((float(t) - GPS_UNIX_S + LEAP_S) * 1e6)
                    out.append((gps_us, math.degrees(v["value"]) % 360.0))
    return out


def host_headings(path: pathlib.Path):
    out = []
    for line in path.read_text().splitlines():
        kind, t, h, _ = line.split(",")
        out.append((int(t), float(h), kind))
    out.sort()
    return out


def angdiff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", type=pathlib.Path)
    ap.add_argument("--rover-side", default="starboard", choices=("port", "starboard"),
                    help="the mount the relay was built with (firmware/config.h)")
    ap.add_argument("--heading-offset", type=float, default=0.0)
    ap.add_argument("--max-epochs", type=int, help="replay only the first epochs (tests)")
    a = ap.parse_args()
    d = a.capture.resolve()
    if not (d / "sk.log").exists():
        ap.error(f"{d} has no sk.log: capture with --sk tcp://<relay>:2104")
    work = ROOT / "build/fx-vectors"
    vec, dump = work / f"pico_{d.name}.csv", work / f"pico_{d.name}.dump"
    vcache.run_cached(vec, [ROOT / "tools/make_chain_vectors.py", "--dataset", d, "--out", vec, "--rover-side",
                            a.rover_side, "--heading-offset", a.heading_offset]
                      + (["--max-epochs", a.max_epochs] if a.max_epochs else []),
                      vcache.dataset_files(d), also=[vec.with_name(vec.name + ".imu")])
    exe = vcache.firmware_tests() / "test_chain"           # built from the current sources
    subprocess.run([str(exe), str(vec), "--dump", str(dump)], capture_output=True)   # its own checks need a truth

    relay, host = relay_headings(d / "sk.log"), host_headings(dump)
    if not relay or not host:
        print(f"relay headings {len(relay)}, host headings {len(host)}: nothing to compare")
        return 1
    ht = np.array([t for t, _, _ in host])
    diffs, lags, unmatched = [], [], 0
    for t, h in relay:
        # the relay sends a heading after its tick or epoch: the host heading just before the arrival
        i = int(np.searchsorted(ht, t, side="right")) - 1
        if i < 0 or (t - ht[i]) > MATCH_S * 1e6:
            unmatched += 1
            continue
        diffs.append(angdiff(h, host[i][1]))
        lags.append((t - ht[i]) / 1e3)
    diffs, lags = np.array(diffs), np.array(lags)
    print(f"relay headings {len(relay)}, host {len(host)} ({sum(k == 'fused' for _, _, k in host)} fused); "
          f"matched {len(diffs)}, unmatched {unmatched}")
    if len(diffs):
        print(f"  |relay - host| deg: median {np.median(diffs):.3f}  p95 {np.percentile(diffs, 95):.3f}  "
              f"max {diffs.max():.3f}")
        print(f"  arrival after the host's tick, ms: median {np.median(lags):.0f}  p95 {np.percentile(lags, 95):.0f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
