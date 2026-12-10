"""Dataset recordings on request: base/rover bytes, the relay's IMU stream, solutions, meta.json."""
import asyncio
import datetime
import json
import logging
import pathlib
import shutil
import time

log = logging.getLogger("gnss-compass")


class Recorder:
    def __init__(self, root, max_min, imu=None, min_free_bytes=10**9):
        self.root = pathlib.Path(root)
        self.max_min, self.imu, self.min_free_bytes = max_min, imu, min_free_bytes
        self.active = False
        self.path = self.last_path = None
        self.files = {}
        self.imu_task = None
        self.imu_note = "not recorded"
        self.meta = {}
        self.started = 0.0
        self.minutes = 0

    def start(self, minutes: int, meta: dict) -> str:
        if self.active:
            return f"refused: already recording to {self.path}"
        if not 1 <= minutes <= self.max_min:
            return f"refused: minutes must be 1 to at most {self.max_min}"
        self.root.mkdir(parents=True, exist_ok=True)
        free = shutil.disk_usage(self.root).free
        if free < self.min_free_bytes:
            return f"refused: only {free / 1e9:.1f} GB free"
        now = datetime.datetime.now(datetime.timezone.utc)
        self.path = self.root / now.strftime("%Y-%m-%dT%H%M%S")
        self.path.mkdir()
        self.files = {"base": open(self.path / "base.rtcm3", "wb"), "rover": open(self.path / "rover.rtcm3", "wb"),
                      "solution": open(self.path / "solution.jsonl", "w")}
        self.meta = {"date": now.date().isoformat(), "utc_start": now.strftime("%H:%M:%S"), **meta}
        self.started, self.minutes, self.active = time.monotonic(), minutes, True
        self.imu_note = "not recorded"
        if self.imu is not None:
            self.imu_note = "connecting"
            self.imu_task = asyncio.get_running_loop().create_task(self._imu(*self.imu, self.path / "imu.bin"))
        log.info("recording %d min to %s", minutes, self.path)
        return f"recording {minutes} min to {self.path}"

    async def _imu(self, host, port, path):
        try:
            reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), 5)
        except (OSError, TimeoutError):
            self.imu_note = "relay IMU port unreachable"
            return
        self.imu_note = "recorded"
        try:
            with open(path, "wb") as f:
                while data := await reader.read(65536):
                    f.write(data)
                    f.flush()
        except (OSError, ConnectionError):
            self.imu_note = "IMU connection lost"
        finally:
            writer.close()

    def write(self, role: str, data: bytes):
        if self.active:
            self.files[role].write(data)

    def solution(self, sol):
        if self.active:
            self.files["solution"].write(json.dumps(sol.as_dict()) + "\n")

    def poll(self) -> bool:
        if self.active and time.monotonic() - self.started >= self.minutes * 60:
            self.stop()
            return True
        return False

    def stop(self) -> str:
        if not self.active:
            return "not recording"
        if self.imu_task is not None:
            self.imu_task.cancel()
            self.imu_task = None
        for f in self.files.values():
            f.close()
        elapsed = time.monotonic() - self.started
        files = {"base.rtcm3": "base receiver (relay port)", "rover.rtcm3": "rover receiver (relay port)",
                 "solution.jsonl": "service solutions per epoch (bow heading: rover_side/offset applied)"}
        if self.imu_note == "recorded":
            files["imu.bin"] = "raw IMU frames from the relay (compass/imu/frames.py)"
        self.meta.update({"source": "pi-service", "duration_s": round(elapsed), "imu": self.imu_note, "files": files,
                          "truth": {"heading_deg": None},
                          "heading_convention": "direction from base antenna to rover antenna, degrees true"})
        (self.path / "meta.json").write_text(json.dumps(self.meta, indent=2) + "\n")
        self.active, self.last_path = False, self.path
        size = sum(p.stat().st_size for p in self.path.iterdir()) / 1e6
        log.info("recording stopped: %s (%.1f MB)", self.path, size)
        return f"stopped {self.path} ({size:.1f} MB, {elapsed / 60:.1f} min)"

    def status(self) -> str:
        if not self.active:
            return "recording off" + (f" (last: {self.last_path})" if self.last_path else "")
        size = sum(f.tell() for f in self.files.values()) / 1e6
        return (f"recording {self.path}  {(time.monotonic() - self.started) / 60:.1f}/{self.minutes} min"
                f"  {size:.1f} MB  imu {self.imu_note}")
