"""Error-state Kalman filter: attitude from the gyro, the GNSS baseline and gravity.

Nominal state: q (body FRD -> NED), gyro bias bg (rad/s), z-gyro scale error s, mount elevation e (rad).
Error state (8): dtheta (body frame, q_true = q * exp(dtheta)), dbg (3), ds (1), de (1).
e tilts the baseline out of the IMU's frame about the body axis across it: antennas at different heights, or
an IMU not quite square to the rod. Gravity holds roll, so e is observable; it is kept across restarts.
A GNSS fix measures the baseline direction (2 dof: heading and heel). Rotation about the baseline (pitch,
for an athwartships rod) is invisible to GNSS, so pitch comes from gravity. Fixes arrive late, so each is
applied at its own time: rewind to the stored state, update, re-propagate the stored samples.
States: "off" (no IMU yet) -> "tilt" (gravity only, heading unknown) -> "heading" (after acq_n fixes that
agree with each other through the gyro: a single fix is never taken on trust)."""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .rot import azimuth, enu_to_ned, euler, q_from_euler, qexp, qmat, qmul, qnorm, rz, skew

G0 = 9.80665
WEEK_S = 604800.0
DOWN = np.array([0.0, 0.0, 1.0])


@dataclass
class Params:
    # Measured on the relay's LSM6DSO, 1.37 h still (docs/findings.md): noise 0.0025-0.0032 deg/s/sqrt(Hz), bias
    # instability 2-4 deg/h, but offsets move 0.013-0.022 deg/s per deg C. Noise is set at 2x; the bias random walk
    # is sized for temperature (10 C/h over ~10 min: 0.0014 deg/s/sqrt(s)), not for the much smaller instability.
    gyro_noise: float = math.radians(0.0064)        # rad/s/sqrt(Hz)
    bias_rw: float = math.radians(0.0014)           # rad/s/sqrt(s)
    scale_rw: float = 1e-5                          # 1/sqrt(s)
    bias0: float = math.radians(1.0)                # rad/s, initial 1-sigma (raw offsets ~0.8 deg/s)
    bias0_still: float = math.radians(0.05)         # ... when the start-up window was still
    still_max: float = math.radians(0.2)            # gyro std (rad/s) below which a window is still
    scale0: float = 0.02
    tilt0: float = math.radians(5.0)
    acc_sigma: float = 0.5                          # m/s^2 per axis, gravity measurement
    acc_gate: float = 0.5                           # skip gravity when | |f| - g | exceeds this
    gravity_every: float = 1.0                      # s, averaging window for the gravity measurement
    fix_sigma_floor: float = math.radians(1.0)      # the solver's sigma is optimistic: multipath wander
    fix_tilt_floor: float = math.radians(2.0)       # GNSS elevation wanders more than azimuth
    mount0: float = math.radians(10.0)              # prior 1-sigma of the mount elevation
    mount_rw: float = math.radians(0.01)            # rad/sqrt(s): lets a knocked rod be relearnt
    acq_n: int = 3                                  # agreeing fixes needed to take a heading from scratch
    acq_agree: float = math.radians(3.0)            # ... their innovations within this of each other
    acq_window: float = 10.0                        # ... all within this many seconds
    reset_sigma: float = math.radians(15.0)         # heading 1-sigma after reset_heading()
    gap_hold: float = 5.0                           # s: shorter IMU gaps keep the attitude ...
    gap_rate: float = math.radians(3.0)             # ... with this 1-sigma rate (rad/s) of unseen rotation
    fix_gate: float = 13.82                         # chi-square, 2 dof, p = 1e-3
    keep_s: float = 8.0                             # stored samples and states
    max_gap: float = 0.5                            # s without samples -> a gap (see gap_hold)


@dataclass
class FixResult:
    accepted: bool
    nis: float = float("nan")
    reason: str = ""


class AttitudeFilter:
    def __init__(self, b_body, params: Params = Params()):
        self.b0 = np.asarray(b_body, float) / np.linalg.norm(b_body)
        self.p = params
        self.speed = 0.0          # m/s over ground, for the centripetal term; set by the caller
        self.e, self.e_var = 0.0, params.mount0 ** 2
        x = np.cross(self.b0, DOWN)                # the body axis across the baseline (forward, for a rod)
        self.across = x / np.linalg.norm(x)
        self.c = np.cross(self.across, self.b0)    # b0 tilted by +90 deg about it
        self._off()

    # -- state -------------------------------------------------------------------------------------
    def _off(self):
        self.state = "off"
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bg = np.zeros(3)
        self.s = 0.0
        self.P = np.zeros((8, 8))
        self.t = None
        self.acq: list = []             # (time, innovation azimuth) of recent fixes while in "tilt"
        self.w = np.zeros(3)
        self.hist: deque = deque()      # [sample, q, bg, s, e, P, gravity] after each propagation; gravity: the
                                        # (res, fp) update applied after that sample, if any (replayed on rewind)
        self.last_fix_t = None
        self._win_reset()

    def _win_reset(self):
        self.win_t0, self.win_n = None, 0
        self.win_g, self.win_g2 = np.zeros(3), np.zeros(3)
        self.win_a, self.win_res, self.win_fp = np.zeros(3), np.zeros(3), np.zeros(3)
        self.win_rt = np.zeros((3, 3))           # sum of the samples' R^T: the update's Jacobian (_gravity)

    @property
    def b(self):
        """The baseline direction in the body frame, tilted by the mount elevation."""
        return math.cos(self.e) * self.b0 + math.sin(self.e) * self.c

    @b.setter
    def b(self, v):
        self.b0 = np.asarray(v, float)

    def _db(self):
        return -math.sin(self.e) * self.b0 + math.cos(self.e) * self.c

    def _world_cov(self):
        R = qmat(self.q)
        return R, R @ self.P[0:3, 0:3] @ R.T, R @ self.P[0:3, 3:]

    def _set_world_cov(self, R, Cw, Cwb):
        self.P[0:3, 0:3] = R.T @ Cw @ R
        self.P[0:3, 3:] = R.T @ Cwb
        self.P[3:, 0:3] = self.P[0:3, 3:].T

    def _set_yaw_var(self, var):
        R, Cw, Cwb = self._world_cov()
        Cw[2, :] = Cw[:, 2] = 0.0
        Cw[2, 2] = var
        Cwb[2, :] = 0.0
        self._set_world_cov(R, Cw, Cwb)

    def reset_heading(self):
        """Doubt the heading (an inconsistent run of fixes): widen it to reset_sigma, keeping the gyro's
        estimate. Fixes that disagree by more than a few reset_sigma are still refused."""
        if self.state == "heading" and self.sigma_heading_deg() < math.degrees(self.p.reset_sigma):
            self._set_yaw_var(self.p.reset_sigma ** 2)

    def _init_tilt(self, f, g_mean, g_std):
        pitch = math.atan2(f[0], math.hypot(f[1], f[2]))
        roll = math.atan2(-f[1], -f[2])
        self.q = q_from_euler(roll, pitch, 0.0)
        still = float(np.max(g_std)) < self.p.still_max
        self.bg = g_mean.copy() if still else np.zeros(3)
        b0 = self.p.bias0_still if still else self.p.bias0
        self.P = np.diag([0, 0, 0, b0 ** 2, b0 ** 2, b0 ** 2, self.p.scale0 ** 2, self.e_var]).astype(float)
        R = qmat(self.q)
        self._set_world_cov(R, np.diag([self.p.tilt0 ** 2, self.p.tilt0 ** 2, math.pi ** 2]),
                            np.zeros((3, 5)))
        self.acq = []
        self.state = "tilt"

    # -- propagation -------------------------------------------------------------------------------
    def _propagate(self, smp, dt):
        m = smp.gyro - self.bg
        w = m.copy()
        w[2] *= 1.0 - self.s
        self.w = w
        self.q = qnorm(qmul(self.q, qexp(w * dt)))
        F = np.eye(8)
        F[0:3, 0:3] -= skew(w) * dt
        F[0:3, 3:6] = -np.eye(3) * dt
        F[2, 6] = -m[2] * dt
        p = self.p
        Q = np.array([p.gyro_noise ** 2] * 3 + [p.bias_rw ** 2] * 3 + [p.scale_rw ** 2, p.mount_rw ** 2]) * dt
        self.P = F @ self.P @ F.T + np.diag(Q)
        self.e_var = self.P[7, 7]

    def _record(self, smp):
        self.hist.append([smp, self.q.copy(), self.bg.copy(), self.s, self.e, self.P.copy(), None])
        while self.hist and self.hist[0][0].t < smp.t - self.p.keep_s:
            self.hist.popleft()

    def step(self, smp):
        """One inertial sample (compass.fusion.imu_stream.Sample)."""
        if self.t is not None:
            dt = smp.t - self.t
            if dt <= 0:
                return
            if dt > self.p.gap_hold:
                self._off()
            elif dt > self.p.max_gap and self.state != "off":
                self._bridge_gap(dt)
            elif self.state != "off":
                self._propagate(smp, dt)
        self.t = smp.t
        if self.state != "off":
            self._record(smp)
        self._window(smp)

    def _bridge_gap(self, dt):
        """Samples missing for dt s (a dropped link): keep the attitude, allow for unseen rotation. The
        history cannot be rewound across the gap, so fixes from before it are refused as stale."""
        self.P[0:3, 0:3] += np.eye(3) * (self.p.gap_rate * dt) ** 2
        self.hist.clear()

    def _window(self, smp):
        if self.win_t0 is None:
            self.win_t0 = smp.t
        self.win_n += 1
        self.win_g += smp.gyro
        self.win_g2 += smp.gyro ** 2
        self.win_a += smp.acc
        if self.state != "off":
            w = smp.gyro - self.bg
            f = smp.acc - np.cross(w, [self.speed, 0.0, 0.0])
            Rt = qmat(self.q).T
            fp = Rt @ np.array([0.0, 0.0, -G0])
            self.win_res += f - fp
            self.win_fp += fp
            self.win_rt += Rt
        if smp.t - self.win_t0 < self.p.gravity_every:
            return
        n = self.win_n
        if self.state == "off":
            g_mean = self.win_g / n
            g_std = np.sqrt(np.maximum(self.win_g2 / n - g_mean ** 2, 0.0))
            f = self.win_a / n
            if abs(np.linalg.norm(f) - G0) < self.p.acc_gate:
                self._init_tilt(f, g_mean, g_std)
        else:
            self._gravity(self.win_res / n, self.win_fp / n, self.win_rt / n)
        self._win_reset()

    def _update(self, z, H, Rm):
        S = H @ self.P @ H.T + Rm
        Si = np.linalg.inv(S)
        nis = float(z @ Si @ z)
        return nis, S, Si

    def _correct(self, z, H, Rm, Si):
        K = self.P @ H.T @ Si
        if self.state == "tilt":
            # heading unknown: no update may turn world yaw. Gravity cannot see it, but the yaw's correlations with
            # tilt and gyro bias, linearized across +-180 deg, would (a Schmidt / consider update; the Joseph form
            # below keeps P consistent for this gain)
            v = qmat(self.q).T @ DOWN
            K[0:3] -= np.outer(v, v @ K[0:3])
        dx = K @ z
        IKH = np.eye(8) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T
        self.q = qnorm(qmul(self.q, qexp(dx[0:3])))
        self.bg = self.bg + dx[3:6]
        self.s += dx[6]
        self.e += dx[7]
        self.e_var = self.P[7, 7]

    def _gravity(self, res, fp, rt):
        """res, fp: the window's mean residual and predicted specific force; rt: the mean of its samples' R^T.
        Sample k's residual responds to the attitude error at the window's end (body frame, as the state holds it)
        through skew(fp_k) R_k^T R = R_k^T skew(-g) R, so the mean's Jacobian is rt skew(-g) R: exact for a boat
        that rolls within the window, and blind to world yaw (skew(fp) alone leaked yaw in, by up to tens of
        degrees per update in the tilt state)."""
        if abs(np.linalg.norm(res + fp) - G0) > self.p.acc_gate:
            return
        H = np.zeros((3, 8))
        H[:, 0:3] = rt @ skew(np.array([0.0, 0.0, -G0])) @ qmat(self.q)
        Rm = np.eye(3) * self.p.acc_sigma ** 2
        _, _, Si = self._update(res, H, Rm)
        self._correct(res, H, Rm, Si)
        if self.hist:                   # after the newest sample: a rewind past it applies it again
            self.hist[-1][6] = (res, fp, rt)

    # -- GNSS fixes --------------------------------------------------------------------------------
    def abs_time(self, tow_ms) -> float:
        """GPS time of week (ms) -> GPS seconds, in the IMU's week."""
        assert self.t is not None, "no IMU time yet"
        ws = math.floor(self.t / WEEK_S) * WEEK_S
        t = ws + tow_ms / 1000.0
        if t - self.t > WEEK_S / 2:
            t -= WEEK_S
        elif self.t - t > WEEK_S / 2:
            t += WEEK_S
        return t

    def _apply_fix(self, u_meas, sa, st, gate):
        p = self.p
        R = qmat(self.q)
        u = R @ self.b
        if self.state == "tilt":
            d = math.remainder(azimuth(u_meas) - azimuth(u), 2 * math.pi)
            self.acq = [(t, x) for t, x in self.acq if self.t - t <= p.acq_window] + [(self.t, d)]
            ds = [x for _, x in self.acq[-p.acq_n:]]
            if len(ds) < p.acq_n or max(abs(math.remainder(x - d, 2 * math.pi)) for x in ds) > p.acq_agree:
                return FixResult(False, reason="acquire")
            self.q = qmul(q_from_euler(0.0, 0.0, d), self.q)
            self._set_yaw_var(max(sa, p.fix_sigma_floor) ** 2 + p.fix_sigma_floor ** 2)
            self.state = "heading"
            self.acq = []
            gate = False
            R = qmat(self.q)
            u = R @ self.b
        e1 = np.cross(DOWN, u)
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(u, e1)
        E = np.vstack([e1, e2])
        z = E @ u_meas
        H = np.zeros((2, 8))
        H[:, 0:3] = E @ (-R @ skew(self.b))
        H[:, 7] = E @ (R @ self._db())
        cos_t = math.hypot(u[0], u[1])
        Rm = np.diag([(max(sa, p.fix_sigma_floor) * cos_t) ** 2, max(st, p.fix_tilt_floor) ** 2])
        nis, _, Si = self._update(z, H, Rm)
        if gate and nis > p.fix_gate:
            return FixResult(False, nis, "gate")
        self._correct(z, H, Rm, Si)
        return FixResult(True, nis)

    def update_fix(self, tow_ms, b_enu, sigma_az, sigma_tilt, gate=True) -> FixResult:
        """A GNSS baseline (ENU, any length) at its epoch time, with 1-sigma azimuth and tilt (rad)."""
        if self.state == "off" or not self.hist:
            return FixResult(False, reason="no-imu")
        t = self.abs_time(tow_ms)
        assert self.t is not None
        u_meas = enu_to_ned(b_enu)
        u_meas = u_meas / np.linalg.norm(u_meas)
        if t >= self.t:
            if t - self.t > 0.2:
                return FixResult(False, reason="no-imu")
            res = self._apply_fix(u_meas, sigma_az, sigma_tilt, gate)
        else:
            if t < self.hist[0][0].t:
                return FixResult(False, reason="stale")
            k = max(i for i, h in enumerate(self.hist) if h[0].t <= t)
            saved = (self.q, self.bg, self.s, self.e, self.P, self.t, self.w, self.state, list(self.hist))
            later = [(h[0], h[6]) for h in list(self.hist)[k + 1:]]
            smp, q, bg, s, e, P, grav = self.hist[k]
            self.q, self.bg, self.s, self.e, self.P, self.t = q.copy(), bg.copy(), s, e, P.copy(), smp.t
            for _ in later:
                self.hist.pop()
            if grav is not None:        # the gravity update that followed sample k, before the fix's time
                self._gravity(*grav)
            if later and t > self.t:
                self._propagate(later[0][0], t - self.t)
                self.t = t
            res = self._apply_fix(u_meas, sigma_az, sigma_tilt, gate)
            if not res.accepted:
                (self.q, self.bg, self.s, self.e, self.P, self.t, self.w, self.state, h) = saved
                self.e_var = self.P[7, 7]
                self.hist = deque(h)
                return res
            for smp, grav in later:     # re-propagate, with the gravity updates made meanwhile
                self._propagate(smp, smp.t - self.t)
                self.t = smp.t
                self._record(smp)
                if grav is not None:
                    self._gravity(*grav)
        if res.accepted:
            self.last_fix_t = t
        return res

    # -- outputs -----------------------------------------------------------------------------------
    def attitude_deg(self):
        """(roll, pitch, heading) of the bow, degrees; heading 0..360."""
        r, p, y = euler(qmat(self.q))
        return math.degrees(r), math.degrees(p), math.degrees(y) % 360.0

    def sigma_heading_deg(self) -> float:
        _, Cw, _ = self._world_cov()
        return math.degrees(math.sqrt(max(Cw[2, 2], 0.0)))

    def baseline_azimuth_deg(self) -> float:
        return math.degrees(azimuth(qmat(self.q) @ self.b)) % 360.0

    def rate_of_turn(self) -> float:
        """Yaw rate about the vertical, rad/s, positive turning to starboard."""
        return float((qmat(self.q) @ self.w)[2])

    def predict_baseline(self, t):
        """(u, sigma_az, sigma_tilt): the baseline direction (NED unit vector) at GPS time t, carried back
        from the newest sample with the gyro, and its 1-sigma azimuth and tilt (rad). None unless the
        filter has a heading and samples cover t."""
        if self.state != "heading" or self.t is None:
            return None
        r = self.relative_world(min(t, self.t), self.t)
        if r is None:
            return None
        M, u1 = r
        R = qmat(self.q)
        e1 = np.cross(DOWN, u1)
        e1 /= np.linalg.norm(e1)
        E = np.vstack([e1, np.cross(u1, e1)])
        H = np.zeros((2, 8))
        H[:, 0:3] = E @ (-R @ skew(self.b))
        H[:, 7] = E @ (R @ self._db())
        C = H @ self.P @ H.T
        cos_t = max(math.hypot(u1[0], u1[1]), 1e-6)
        return M @ u1, math.sqrt(max(C[0, 0], 0.0)) / cos_t, math.sqrt(max(C[1, 1], 0.0))

    def bias_sigma(self) -> np.ndarray:
        return np.sqrt(np.maximum(np.diag(self.P)[3:6], 0.0))

    def relative_world(self, t0, t1):
        """(M, u1): M maps world baseline directions at t1 to t0 (gyro only, current bias), u1 the
        filter's baseline direction at t1 (NED). None when the samples do not cover [t0, t1]."""
        if self.state == "off" or self.t is None or not self.hist or t0 < self.hist[0][0].t or t1 > self.t + 0.05:
            return None
        qd = np.array([1.0, 0.0, 0.0, 0.0])
        prev, R1 = None, None
        for smp, q, *_ in self.hist:
            if prev is not None:
                a, b = max(prev, t0), min(smp.t, t1)
                if b > a:
                    w = smp.gyro - self.bg
                    w[2] *= 1.0 - self.s
                    qd = qmul(qd, qexp(w * (b - a)))
            if smp.t <= t1 or R1 is None:
                R1 = qmat(q)
            prev = smp.t
            if smp.t >= t1:
                break
        assert R1 is not None
        D = qmat(qd)
        return R1 @ D.T @ R1.T, R1 @ self.b
