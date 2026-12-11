"""The fusion as the service uses it: raw IMU bytes and solver solutions in, bow heading out."""
import math

from .aid import StackAid
from .filter import AttitudeFilter, Params
from .imu_stream import ImuStream
from .rot import baseline_body
from .screen import WindowCheck, fix_problem


class Fusion:
    def __init__(self, rover_side, heading_offset_deg=0.0, coast_out_sigma_deg=2.0, params: Params = Params()):
        self.imu = ImuStream()
        self.filter = AttitudeFilter(baseline_body(rover_side, heading_offset_deg), params)
        self.stack_aid = StackAid(self.filter)
        self.window = WindowCheck()
        self.coast_out = coast_out_sigma_deg
        self.counts = {"fixes": 0, "accepted": 0, "gated": 0, "unusable": 0, "resets": 0, "aid_resets": 0,
                       "unconfirmed": 0}

    def feed_imu(self, data: bytes):
        for smp in self.imu.feed(data):
            self.filter.step(smp)

    @property
    def aid(self):
        """The solver's aid, or None while there is no IMU data."""
        return self.stack_aid if self.filter.state != "off" else None

    def set_speed(self, mps: float):
        self.filter.speed = mps

    def on_solution(self, sol):
        """Screen a solver Solution and give it to the filter. Returns the FixResult, or None if unused."""
        why = fix_problem(sol)
        if why is not None:
            if why != "no-fix":
                self.counts["unusable"] += 1
            return None
        if "unconfirmed" in sol.flags:
            # made with the filter's own prediction: feeding it back would let the window creep (lock-in)
            self.counts["unconfirmed"] += 1
            return None
        self.counts["fixes"] += 1
        if "aid-disagree" in sol.flags and self.filter.state == "heading":
            # a strong unaided fix outside the gyro's window: doubt the heading rather than refuse the fix
            self.filter.reset_heading()
            self.counts["aid_resets"] += 1
        r = self.filter.update_fix(sol.tow_ms, sol.baseline_enu, math.radians(sol.sigma_heading_deg),
                                   math.radians(sol.sigma_roll_deg if sol.sigma_roll_deg is not None
                                                else sol.sigma_heading_deg))
        if r.accepted:
            self.counts["accepted"] += 1
            self.stack_aid.confirmed_t = self.filter.last_fix_t
            if self.window.add(r.nis):
                self.filter.reset_heading()
                self.counts["resets"] += 1
        elif r.reason == "gate":
            self.counts["gated"] += 1
        return r

    def heading(self):
        """(bow heading deg, 1-sigma deg) while the filter knows it to coast_out_sigma_deg, else None."""
        f = self.filter
        if f.state != "heading":
            return None
        sg = f.sigma_heading_deg()
        if sg > self.coast_out:
            return None
        return f.attitude_deg()[2], sg

    def status(self) -> str:
        f = self.filter
        c = self.counts
        head = ""
        if f.state == "heading":
            r, p, h = f.attitude_deg()
            age = f"{f.t - f.last_fix_t:.0f} s" if f.t is not None and f.last_fix_t is not None else "-"
            head = (f"  heading {h:.1f} sigma {f.sigma_heading_deg():.2f}  roll {r:.1f} pitch {p:.1f}"
                    f"  last fix {age} ago")
        bias = " ".join(f"{math.degrees(x):.3f}" for x in f.bg)
        return (f"fusion {f.state}{head}  gyro bias {bias} deg/s  "
                f"fixes {c['fixes']} accepted {c['accepted']} gated {c['gated']} unusable {c['unusable']} "
                f"resets {c['resets']} aid resets {c['aid_resets']} unconfirmed {c['unconfirmed']}  imu dropped {self.imu.dropped_pico_time + self.imu.dropped_no_config}")
