"""The service: relay streams in -> solver -> SignalK deltas, NMEA pass-through, truth lines; status port."""
import asyncio
import collections
import datetime
import logging
import pathlib
import time

from compass.io import Pairer
from compass.orbits import EphStore
from compass.receiver import ReceiverDecoder, gnsslog
from compass.service import nmea, signalk, truth, variation
from compass.service.outputs import LineServer
from compass.service.recorder import Recorder
from compass.solver import Solver

log = logging.getLogger("gnss-compass")
ENABLE_RAW = gnsslog.nmea("PAIR432,1") + gnsslog.nmea("PAIR436,1")
HELP = "commands: status | record MINUTES | record stop\n"


class Service:
    def __init__(self, cfg):
        self.cfg = cfg
        self.state_dir = pathlib.Path(cfg.state_dir)
        self.eph_path = self.state_dir / "eph.json"
        self.store = EphStore.load(self.eph_path)
        self.solver = Solver(cfg.solver_config(), self.store)
        self.var = variation.Variation()
        self.sk = LineServer("signalk")
        self.nmea_out = LineServer("nmea")
        self.status = LineServer("status", on_line=self.command)
        self.truth = truth.TruthLink(cfg.relay_host, cfg.relay_status_port)
        self.rec = Recorder(self.state_dir / "recordings", cfg.max_record_min,
                            imu=(cfg.relay_host, cfg.relay_imu_port))
        self.started = self.relay_since = time.monotonic()
        self.relay_up = False
        self.reconnects = 0
        self.recent = collections.deque(maxlen=600)      # solver states over the last ~10 min
        self.last = None
        self._stop = None
        self._new_session()

    # --- pipeline -----------------------------------------------------------------------------------------
    def _new_session(self):
        self.dec = {r: ReceiverDecoder(self.store.add) for r in ("base", "rover")}
        self.pairer = Pairer()
        self.nmea_x = nmea.NmeaExtractor()
        self.solver.reset()

    def on_bytes(self, role: str, data: bytes):
        self.rec.write(role, data)
        if role == "base":
            for s in self.nmea_x.feed(data):
                self.nmea_out.broadcast(nmea.with_variation(s, self.var.deg))
        for ep in self.dec[role].feed(data):
            for b, r in self.pairer.add(role, ep):
                self.on_epoch(b, r)

    def on_epoch(self, base, rover):
        sol = self.solver.step(base, rover)
        prev = self.last.state if self.last is not None else None
        self.last = sol
        self.recent.append(sol.state)
        if sol.state != prev:
            log.info("solver %s -> %s", prev, sol.state)
        if self.var.update(self.solver.llh, datetime.datetime.now(datetime.timezone.utc)):
            log.info("magnetic variation %.2f deg", self.var.deg)
            self.sk.broadcast(signalk.magnetic_variation(self.var.deg))
        if sol.state == "TRACK" and sol.heading_deg is not None:
            self.sk.broadcast(signalk.heading_true(sol.heading_deg))
        line = truth.truth_line(sol, self.var.deg, self.cfg.truth_max_sigma_deg)
        if line is not None:
            self.truth.send(line)
        self.rec.solution(sol)

    # --- relay link ---------------------------------------------------------------------------------------
    async def _relay_loop(self):
        backoff = 1.0
        host = self.cfg.relay_host
        while True:
            try:
                (br, bw), (rr, rw) = await self._connect()
            except (OSError, TimeoutError) as e:
                log.warning("relay %s unreachable (%s); retry in %.0f s", host, e, backoff)
                await asyncio.sleep(backoff)
                backoff = min(30.0, backoff * 2)
                continue
            for w in (bw, rw):
                w.write(ENABLE_RAW)
            self._new_session()
            self.relay_up, self.relay_since = True, time.monotonic()
            log.info("relay %s connected", host)
            try:
                await self._pump({"base": br, "rover": rr})
            except (ConnectionError, OSError, TimeoutError) as e:
                log.warning("relay link lost: %s", e)
            finally:
                for w in (bw, rw):
                    w.close()
                up_for = time.monotonic() - self.relay_since
                self.relay_up, self.relay_since = False, time.monotonic()
                self.reconnects += 1
            if up_for > 60:
                backoff = 1.0
            await asyncio.sleep(backoff)
            backoff = min(30.0, backoff * 2)

    async def _connect(self):
        """Both receiver ports, or neither: if one fails, close the other, or each retry would hold one of the
        relay's 3 client slots on that port."""
        host = self.cfg.relay_host
        results = await asyncio.gather(
            *(asyncio.wait_for(asyncio.open_connection(host, port), 10)
              for port in (self.cfg.relay_base_port, self.cfg.relay_rover_port)),
            return_exceptions=True)
        errors = [r for r in results if isinstance(r, BaseException)]
        if errors:
            for r in results:
                if not isinstance(r, BaseException):
                    r[1].close()
            raise errors[0]
        return results

    async def _pump(self, readers: dict):
        tasks = {asyncio.ensure_future(r.read(65536)): role for role, r in readers.items()}
        last = {role: time.monotonic() for role in readers}
        try:
            while True:
                done, _ = await asyncio.wait(tasks, timeout=1.0, return_when=asyncio.FIRST_COMPLETED)
                for t in done:
                    role = tasks.pop(t)
                    data = t.result()
                    if not data:
                        raise ConnectionError(f"relay closed the {role} port")
                    last[role] = time.monotonic()
                    self.on_bytes(role, data)
                    tasks[asyncio.ensure_future(readers[role].read(65536))] = role
                now = time.monotonic()
                for role, t in last.items():
                    if now - t > self.cfg.silence_s:
                        raise TimeoutError(f"no data from {role} for {self.cfg.silence_s:.0f} s")
        finally:
            for t in tasks:
                t.cancel()

    # --- periodic jobs, status ----------------------------------------------------------------------------
    async def _periodic(self):
        n = 0
        while True:
            await asyncio.sleep(1)
            n += 1
            self.rec.poll()
            if n % 60 == 0:
                if self.var.deg is not None:
                    self.sk.broadcast(signalk.magnetic_variation(self.var.deg))
                log.info("%s", self.summary())
            if n % 300 == 0:
                self.save_eph()

    def save_eph(self):
        try:
            self.store.save(self.eph_path)
        except OSError as e:
            log.warning("cannot save ephemerides: %s", e)

    def summary(self) -> str:
        s = self.last
        track = self.recent.count("TRACK") / len(self.recent) if self.recent else 0.0
        hd = f"{s.heading_deg:.1f}" if s is not None and s.heading_deg is not None else "-"
        sg = f"{s.sigma_heading_deg:.2f}" if s is not None and s.sigma_heading_deg is not None else "-"
        return (f"solver {s.state if s else '-'}  track {100 * track:.0f}% of last {len(self.recent)} epochs"
                f"  heading {hd} sigma {sg}  n_dd {s.n_dd if s else '-'}")

    def status_text(self) -> str:
        now = time.monotonic()
        var = f"{self.var.deg:.2f} deg" if self.var.deg is not None else "unknown"
        return (f"uptime {now - self.started:.0f} s  relay {'up' if self.relay_up else 'down'} "
                f"{now - self.relay_since:.0f} s  reconnects {self.reconnects}\n"
                f"{self.summary()}\n"
                f"truth sent {self.truth.sent} ok {self.truth.accepted} rejected {self.truth.rejected}"
                f"  variation {var}\n"
                f"clients signalk {self.sk.count()} nmea {self.nmea_out.count()} status {self.status.count()}\n"
                f"{self.rec.status()}\n")

    def command(self, line: str) -> str:
        parts = line.split()
        if parts == ["status"]:
            return self.status_text()
        if len(parts) == 2 and parts[0] == "record":
            if parts[1] == "stop":
                return self.rec.stop() + "\n"
            if parts[1].isdigit():
                meta = {"relay": self.cfg.relay_host, "rover_side": self.cfg.rover_side,
                        "heading_offset_deg": self.cfg.heading_offset_deg,
                        "baseline_m": self.solver.cfg.baseline_m}
                return self.rec.start(int(parts[1]), meta) + "\n"
        return HELP

    # --- lifecycle ----------------------------------------------------------------------------------------
    async def run(self, ready: asyncio.Event | None = None):
        self._stop = asyncio.Event()
        self.state_dir.mkdir(parents=True, exist_ok=True)
        c = self.cfg
        await self.sk.start(c.bind, c.signalk_port)
        await self.nmea_out.start(c.bind, c.nmea_port)
        await self.status.start(c.bind, c.status_port)
        log.info("serving signalk :%d  nmea :%d  status :%d; relay %s", self.sk.port, self.nmea_out.port,
                 self.status.port, c.relay_host)
        if ready is not None:
            ready.set()
        tasks = [asyncio.create_task(self._relay_loop()), asyncio.create_task(self.truth.run()),
                 asyncio.create_task(self._periodic())]
        stop_wait = asyncio.create_task(self._stop.wait())
        done, _ = await asyncio.wait([stop_wait, *tasks], return_when=asyncio.FIRST_COMPLETED)
        error = next((t.exception() for t in done if t is not stop_wait and not t.cancelled() and t.exception()),
                     None)
        for t in [stop_wait, *tasks]:
            t.cancel()
        await asyncio.gather(stop_wait, *tasks, return_exceptions=True)
        if self.rec.active:
            self.rec.stop()
        self.save_eph()
        for s in (self.sk, self.nmea_out, self.status):
            await s.close()
        if error is not None:
            raise error

    def stop(self):
        if self._stop is not None:
            self._stop.set()
