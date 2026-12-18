#!/usr/bin/env python3
"""Record a new dataset from two LC29H receivers.

Enables MSM7 + ephemeris on both ($PAIR432,1 / $PAIR436,1, not saved to flash: the
receivers forget them at power-off), then logs each raw stream (RTCM3 + NMEA) to
OUT/base.rtcm3 and OUT/rover.rtcm3, writes a meta.json stub, and prints status every 10 s.

Usage: capture.py OUT SECONDS --base PORT --rover PORT [--baseline 0.893] [--imu PORT] [--sk PORT]
       PORT is a device (/dev/ttyACM1), serial:///dev/ttyACM1, or tcp://gnss-compass.local:2101
       --sk tcp://gnss-compass.local:2104 records the relay's SignalK lines to OUT/sk.log, each as
       "<unix time> <line>" with the time it arrived (the heading the relay computes: tools/compare_pico.py)
"""
import argparse, datetime, json, pathlib, re, select, sys, threading, time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT))
import gnsslog  # noqa: E402
from compass import io as cio  # noqa: E402

GGA = re.compile(rb"\$GNGGA,[^,]*,[^,]*,[^,]*,[^,]*,[^,]*,(\d),(\d+)")
ACK = re.compile(rb"\$PAIR001,(43[26]),(\d)")


def open_port(port):
    return cio.open_stream(port if "://" in port else f"serial://{port}")


def enable_msm(s):
    for body in ("PAIR432,1", "PAIR436,1"):
        s.write(gnsslog.nmea(body))
        time.sleep(0.3)


def worker(port, path, secs, st, enable=True):
    s = open_port(port)
    with open(path, "wb", buffering=0) as f:
        if enable:
            enable_msm(s)
        end, tail = time.time() + secs, b""
        while time.time() < end:
            select.select([s.fileno()], [], [], 0.2)
            try:
                chunk = s.read_some()
            except ConnectionError:
                break
            if not chunk:
                continue
            f.write(chunk)
            tail = (tail + chunk)[-8192:]
            for m in ACK.finditer(tail):
                st["acks"][m.group(1).decode()] = m.group(2).decode()
            g = GGA.findall(tail)
            if g:
                st["fix"], st["sats"] = g[-1][0].decode(), int(g[-1][1])
            st["bytes"] += len(chunk)


def sk_worker(port, path, secs, st):
    """Whole lines only, each with its arrival time."""
    s = open_port(port)
    with open(path, "w", buffering=1) as f:
        end, part = time.time() + secs, b""
        while time.time() < end:
            select.select([s.fileno()], [], [], 0.2)
            try:
                chunk = s.read_some()
            except ConnectionError:
                break
            if not chunk:
                continue
            now = time.time()
            part += chunk
            *lines, part = part.split(b"\n")
            for ln in lines:
                if ln.strip():
                    f.write(f"{now:.3f} {ln.decode(errors='replace').strip()}\n")
            st["bytes"] += len(chunk)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("seconds", type=float)
    ap.add_argument("--base", required=True)
    ap.add_argument("--rover", required=True)
    ap.add_argument("--baseline", type=float, default=0.893)
    ap.add_argument("--imu", help="tcp://relay:2103 raw IMU stream (optional)")
    ap.add_argument("--sk", help="tcp://relay:2104 SignalK lines, with arrival times (optional)")
    ap.add_argument("--note", default="", help="free text for meta.json (environment, heading truth, ...)")
    a = ap.parse_args()
    out = pathlib.Path(a.out)
    out.mkdir(parents=True, exist_ok=False)
    started = datetime.datetime.now(datetime.timezone.utc)
    states, threads = [], []
    for role, port in (("base", a.base), ("rover", a.rover)):
        st = {"acks": {}, "fix": "?", "sats": 0, "bytes": 0}
        t = threading.Thread(target=worker, args=(port, out / f"{role}.rtcm3", a.seconds, st), daemon=True)
        t.start()
        states.append((role, port, st))
        threads.append(t)
    if a.imu:
        st = {"acks": {}, "fix": "-", "sats": 0, "bytes": 0}
        t = threading.Thread(target=worker, args=(a.imu, out / "imu.bin", a.seconds, st, False), daemon=True)
        t.start()
        states.append(("imu", a.imu, st))
        threads.append(t)
    if a.sk:
        st = {"acks": {}, "fix": "-", "sats": 0, "bytes": 0}
        t = threading.Thread(target=sk_worker, args=(a.sk, out / "sk.log", a.seconds, st), daemon=True)
        t.start()
        states.append(("sk", a.sk, st))
        threads.append(t)
    try:
        t0 = time.time()
        while any(t.is_alive() for t in threads):
            time.sleep(10)
            print(f"t={time.time() - t0:5.0f}s" + "".join(
                f" | {role}({port}): fix {st['fix']} sats {st['sats']:2d} {st['bytes'] // 1024}KB"
                for role, port, st in states), flush=True)
    except KeyboardInterrupt:
        print("stopped early")
    meta = {"date": started.date().isoformat(), "utc_start": started.strftime("%H:%M:%S"),
            "baseline_m": a.baseline, "environment": a.note, "truth": {"heading_deg": None},
            "files": {"base.rtcm3": f"receiver on {a.base}", "rover.rtcm3": f"receiver on {a.rover}",
                      **({"imu.bin": f"raw IMU frames from {a.imu}"} if a.imu else {}),
                      **({"sk.log": f"SignalK lines from {a.sk}, each after its unix arrival time"} if a.sk else {})},
            "heading_convention": "direction from base antenna to rover antenna, degrees true"}
    (out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(f"wrote {out}; edit meta.json (truth, environment) before moving it under data/")


if __name__ == "__main__":
    main()
