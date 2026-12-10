#!/usr/bin/env python3
"""Turn a dataset's raw logs into RINEX for RTKLIB.

For each of base.rtcm3 / rover.rtcm3 in DATASET:
  1. drop everything before the first time-valid MSM epoch. A receiver that has just
     started reports MSM with a bogus time-of-week (seen: TOW=49 s), which makes RTKLIB
     place the whole file in the wrong GPS week;
  2. convert with convbin, using the log's own RMC date as the approximate time.
Outputs OUT/{base,rover}.{rtcm3,obs,nav}.

Usage: prepare.py DATASET OUT
"""
import pathlib, statistics, subprocess, sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import gnsslog  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
CONVBIN = ROOT / "third_party/RTKLIB/app/consapp/convbin/gcc/convbin"


def trim(buf: bytes) -> bytes:
    tows = [(off, gnsslog.msm_gps_tow(fr)) for off, mt, fr in gnsslog.iter_frames(buf) if mt == 1077]
    if not tows:
        raise SystemExit("no GPS MSM7 (1077) frames")
    med = statistics.median(t for _, t in tows)
    for off, t in tows:
        d = abs(t - med) % gnsslog.GPS_WEEK_S
        if min(d, gnsslog.GPS_WEEK_S - d) < 6 * 3600:
            return buf[off:]
    raise SystemExit("no time-valid MSM epoch")


def main():
    ds, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    if not CONVBIN.exists():
        raise SystemExit(f"missing {CONVBIN}; run scripts/build_rtklib.sh")
    for role in ("base", "rover"):
        raw = (ds / f"{role}.rtcm3").read_bytes()
        utc = gnsslog.first_valid_utc(raw)
        if not utc:
            raise SystemExit(f"{role}: no valid RMC date in log")
        trimmed = trim(raw)
        (out / f"{role}.rtcm3").write_bytes(trimmed)
        tr = "%04d/%02d/%02d %02d:%02d:%02d" % utc
        subprocess.run([str(CONVBIN), "-r", "rtcm3", "-tr", *tr.split(), "-od", "-os",
                        "-o", str(out / f"{role}.obs"), "-n", str(out / f"{role}.nav"),
                        str(out / f"{role}.rtcm3")], check=True, capture_output=True)
        span = [l[:44].split() for l in open(out / f"{role}.obs") if "TIME OF" in l]
        print(f"{role:5s} trimmed {len(raw) - len(trimmed):6d} B  obs "
              + " .. ".join(":".join(s[3:6]).split(".")[0] for s in span))


main()
