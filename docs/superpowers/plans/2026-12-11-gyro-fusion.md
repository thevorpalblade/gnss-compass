# Gyro fusion, phases 1-3: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fuse the relay's raw gyro and accelerometer with the GNSS baseline on the Pi: a pitch- and
heel-corrected bow heading at 10 Hz that coasts through gaps and ignores false fixes, plus gyro-rotated
search stacking so the solver acquires while the boat turns.

**Architecture:** A new package `compass/fusion/` holds an error-state Kalman filter (attitude quaternion,
gyro bias, z scale factor) fed at 105.7 Hz from the relay's raw IMU stream (TCP 2103) and corrected by
screened solver fixes (baseline direction) and weak gravity. A `StackAid` gives the solver gyro-rotated
candidates for its search stack and agreement check; with `aid=None` the solver is unchanged. The Pi
service runs it all, publishing the fused heading at 10 Hz and falling back to today's per-fix output.

**Tech Stack:** Python 3.11+, numpy (no new dependencies); pytest; the uv venv in `.venv/`.

**Spec:** `docs/superpowers/specs/2026-12-11-gyro-fusion-design.md` (phases 1-3 of 5; phase 4, aided search
with independent confirmation, gets its own plan once the gyro noise numbers and phase-3 results exist).

## Global Constraints

- Public repo: never commit `data/` recordings, the noise recording, coordinates or WiFi details.
- Body frame FRD, world NED inside `compass/fusion/` (the solver's baselines are ENU; convert with
  `compass.fusion.rot.enu_to_ned`). Quaternions (w, x, y, z) rotate body vectors into NED.
- `Solver.step(..., aid=None)` must behave exactly as before: every existing test passes unchanged.
- Without IMU data the service's output is identical to today's.
- Tests: `.venv/bin/python -m pytest -q -p no:asyncio` (the uv venv). Tests needing `data/` skip without it.
- Commit messages end with the two attribution lines used in every step below.

## Deviations from the spec, decided while planning (tested in a scratch checkout)

- **Fix noise floor 1°** (`Params.fix_sigma_floor`). The solver reports heading sigma of about 0.1°, but on the
  outdoor 12-min set its true fixes wander 348-352° with multipath. With a 0.5° floor the windowed check
  reset the heading twice on true fixes, and the wander was learned as gyro bias (16° of drift after 9 min
  of coasting); with 1° there are no resets and coasting drift stays inside the filter's own sigma.
- **Rate of turn is not published by the service.** The relay already publishes `navigation.rateOfTurn`
  from the same gyro; a second source would only compete in SignalK. `AttitudeFilter.rate_of_turn()` exists
  for phase 4 and later use.
- **Truth lines are unchanged** until phase 4's independent confirmation exists.
- **The stacking aid needs a known gyro bias** (1-sigma <= 0.1°/s): a still start-up window, or a few fixes.
  A boat already turning when the system starts acquires as today, then the aid takes over.
- **Starting filter noise stays at Yoder's consumer values** (gyro 0.05°/s/√Hz) until Task 6 replaces them
  with the overnight noise recording. The first 11 minutes of it show about 0.003°/s/√Hz.

## Files

| File | Responsibility |
|---|---|
| `compass/fusion/__init__.py` | Package marker |
| `compass/fusion/imu_stream.py` | Relay frames -> body-frame samples with GPS time (orientation and level trim from CONFIG) |
| `compass/fusion/allan.py`, `tools/allan.py` | Allan deviation, noise density, bias instability, temperature slope; the CLI for a recording |
| `compass/fusion/rot.py` | Quaternion and frame helpers, `baseline_body` (mounting -> body baseline) |
| `compass/fusion/filter.py` | `AttitudeFilter`: the error-state Kalman filter, late fixes, outputs, gyro relative rotation |
| `compass/fusion/screen.py` | `fix_problem`, `chi2_threshold`, `WindowCheck` |
| `compass/fusion/aid.py` | `StackAid`: candidate baselines carried between epochs by the gyro |
| `compass/fusion/fusion.py` | `Fusion`: what the service uses (IMU bytes in, solutions in, heading out, status) |
| `compass/search.py`, `compass/solver.py` | `surface_b`; `Solver.step(..., aid=None)` with rotated stacking and agreement |
| `compass/service/{config,nmea,app}.py` | `fusion`, `coast_out_sigma_deg`; RMC speed; IMU loop, 10 Hz publisher, status |
| `tests/fusion_sim.py` | Simulated boat: attitude, IMU samples, GNSS fixes, receiver epochs |
| `tests/test_fusion_{imu,filter,aid,dataset,service}.py` | The tests, one file per task |

---

### Task 1: IMU stream decoding and the gyro noise tool

**Files:**
- Create: `compass/fusion/__init__.py`, `compass/fusion/imu_stream.py`, `compass/fusion/allan.py`, `tools/allan.py`
- Test: `tests/test_fusion_imu.py`

**Interfaces:**
- Consumes: `compass.imu.frames` (`Decoder`, `encode`, `INERTIAL`, `PRESSURE`, `CONFIG`, `FLAG_PICO_TIME`, scales).
- Produces: `Sample(t: float GPS s, gyro: ndarray rad/s FRD, acc: ndarray m/s² FRD)`; `ImuStream().feed(bytes) -> list[Sample]`,
  attributes `temp_c`, `dropped_pico_time`, `dropped_no_config`; `allan.adev(rate, fs) -> (taus, adev)`,
  `allan.noise_density`, `allan.bias_instability`, `allan.temperature_slope(t, rate, temp) -> float | None`.

- [ ] **Step 1: Write the failing tests**

`tests/test_fusion_imu.py`:

```python
"""Raw IMU stream decoding and the gyro noise analysis."""
import math

import numpy as np
import pytest

from compass.fusion import allan
from compass.fusion.imu_stream import ImuStream
from compass.imu import frames


def test_imu_stream_applies_orientation_and_skips_unusable_samples():
    st = ImuStream()
    raw = (100, 0, 0, 0, 0, -8192)                       # gyro +x, accelerometer -z (chip frame)
    data = frames.encode(frames.INERTIAL, 1_000_000, 0, *raw)            # before CONFIG: dropped
    flip = (1, 0, 0, 0, -1, 0, 0, 0, -1)                                  # chips facing down
    data += frames.encode(frames.CONFIG, frames.GYRO_SCALE, frames.ACC_SCALE, frames.MAG_SCALE, *flip,
                          0.0, 0.0, *([0.0] * 9), 0.0, 0.0, 0.0, 0.0, 0)
    data += frames.encode(frames.INERTIAL, 2_000_000, frames.FLAG_PICO_TIME, *raw)  # Pico time: dropped
    data += frames.encode(frames.INERTIAL, 3_000_000, 0, *raw)
    data += frames.encode(frames.PRESSURE, 3_000_000, 0, 4_000_000, 1234)
    s = st.feed(data)
    assert len(s) == 1 and st.dropped_no_config == 1 and st.dropped_pico_time == 1
    assert s[0].t == 3.0 and st.temp_c == pytest.approx(12.34)
    assert s[0].gyro == pytest.approx([100 * frames.GYRO_SCALE, 0, 0])
    assert s[0].acc == pytest.approx([0, 0, 8192 * frames.ACC_SCALE])


def test_white_noise_density_is_recovered():
    fs, n = 105.7, 0.003                       # deg/s/sqrt(Hz), about the LSM6DSO on the relay
    x = np.random.default_rng(0).normal(0.0, n * math.sqrt(fs), int(fs * 3600))
    taus, ad = allan.adev(x, fs)
    assert allan.noise_density(taus, ad) == pytest.approx(n, rel=0.05)
    assert ad[-1] < ad[0]


def test_temperature_slope():
    t = np.arange(0, 3600, 0.01)
    temp = 15.0 + 5.0 * t / 3600
    rate = 0.4 + 0.02 * (temp - 15.0) + np.random.default_rng(1).normal(0, 0.03, len(t))
    assert allan.temperature_slope(t, rate, temp) == pytest.approx(0.02, rel=0.05)
    assert allan.temperature_slope(t, rate, np.full(len(t), 15.0)) is None
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_imu.py`
Expected: FAIL, `ModuleNotFoundError: No module named 'compass.fusion'`

- [ ] **Step 3: Write the package marker, the stream decoder and the Allan module**

`compass/fusion/__init__.py`:

```python
"""Gyro / GNSS-baseline fusion (sub-project 5). See docs/superpowers/specs/2026-12-11-gyro-fusion-design.md."""
```

`compass/fusion/imu_stream.py`:

```python
"""Relay raw IMU stream (TCP 2103) -> body-frame (FRD) inertial samples with GPS time."""
import math
from dataclasses import dataclass

import numpy as np

from compass.imu import frames


@dataclass
class Sample:
    t: float            # GPS seconds since the GPS epoch
    gyro: np.ndarray    # rad/s, body FRD
    acc: np.ndarray     # specific force, m/s^2, body FRD (about (0, 0, -g) when level)


def level_matrix(pitch, roll):
    """Ry(pitch) Rx(roll): the relay's level trim (imu_app.c to_boat)."""
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    return np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]) @ \
        np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])


class ImuStream:
    """Feed raw bytes; get samples. Samples timed on the Pico clock (no PPS) are dropped and counted,
    and so is everything before the first CONFIG frame (the mounting is unknown until then)."""

    def __init__(self):
        self.dec = frames.Decoder()
        self.M = None                    # chip -> body, scales folded in per sensor
        self.gyro_scale = frames.GYRO_SCALE
        self.acc_scale = frames.ACC_SCALE
        self.temp_c = None
        self.dropped_pico_time = 0
        self.dropped_no_config = 0

    def _config(self, v):
        self.gyro_scale, self.acc_scale = v[0], v[1]
        orient = np.array(v[3:12], float).reshape(3, 3)
        self.M = level_matrix(v[12], v[13]) @ orient

    def feed(self, data: bytes) -> list:
        out = []
        for ftype, v in self.dec.feed(data):
            if ftype == frames.CONFIG:
                self._config(v)
            elif ftype == frames.PRESSURE:
                self.temp_c = v[3] / 100.0
            elif ftype == frames.INERTIAL:
                if v[1] & frames.FLAG_PICO_TIME:
                    self.dropped_pico_time += 1
                elif self.M is None:
                    self.dropped_no_config += 1
                else:
                    g = self.M @ (np.array(v[2:5], float) * self.gyro_scale)
                    a = self.M @ (np.array(v[5:8], float) * self.acc_scale)
                    out.append(Sample(v[0] / 1e6, g, a))
        return out
```

`compass/fusion/allan.py`:

```python
"""Allan deviation of gyro rates, and the numbers the filter needs from it (IEEE Std 952 conventions)."""
import math

import numpy as np


def adev(rate, fs, n_taus=40):
    """Overlapping Allan deviation of a rate series sampled at fs (Hz): (taus s, adev in rate units)."""
    x = np.asarray(rate, float)
    theta = np.concatenate([[0.0], np.cumsum(x)]) / fs
    n = len(theta)
    ms = np.unique(np.logspace(0, math.log10(max(1, (n - 1) // 3)), n_taus).astype(int))
    taus, out = [], []
    for m in ms:
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        tau = m / fs
        taus.append(tau)
        out.append(math.sqrt(float(np.mean(d ** 2)) / (2 * tau ** 2)))
    return np.array(taus), np.array(out)


def at_tau(taus, ad, tau):
    """Log-log interpolation of the Allan deviation at tau."""
    return float(np.exp(np.interp(math.log(tau), np.log(taus), np.log(ad))))


def noise_density(taus, ad):
    """Angle random walk as a rate noise density (rate units / sqrt(Hz)): the white-noise line at tau = 1 s."""
    return at_tau(taus, ad, 1.0)


def bias_instability(taus, ad):
    """Flicker floor: the minimum of the Allan deviation / 0.664."""
    return float(np.min(ad)) / 0.664


def temperature_slope(t, rate, temp, bin_s=60.0):
    """Least-squares slope of the per-bin mean rate against per-bin mean temperature (rate units / degC),
    or None when the temperature hardly changed."""
    t, rate, temp = (np.asarray(a, float) for a in (t, rate, temp))
    k = ((t - t[0]) // bin_s).astype(int)
    mr = np.array([rate[k == i].mean() for i in np.unique(k)])
    mt = np.array([temp[k == i].mean() for i in np.unique(k)])
    if len(mt) < 3 or np.ptp(mt) < 0.5:
        return None
    return float(np.polyfit(mt, mr, 1)[0])
```

- [ ] **Step 4: Run the tests**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_imu.py`
Expected: 3 passed

- [ ] **Step 5: Write the CLI**

`tools/allan.py`:

```python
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
```

- [ ] **Step 6: Run it on the noise recording so far** (the files stay in the scratch folder, never in git)

Run: `.venv/bin/python tools/allan.py "$(cat /tmp/claude-1000/s/862861199018/scratchpad/ALLAN_DIR)"/imu-*.bin`
Expected: a header line with the sample count and about 105.7 Hz, then one row per axis; noise density
around 0.002-0.004 deg/s/sqrt(Hz).

- [ ] **Step 7: Commit**

```bash
git add compass/fusion/__init__.py compass/fusion/imu_stream.py compass/fusion/allan.py tools/allan.py tests/test_fusion_imu.py
git commit -m "Fusion: relay IMU stream decoding and gyro noise (Allan) tool

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 2: The attitude filter, fix screening and the simulated boat

**Files:**
- Create: `compass/fusion/rot.py`, `compass/fusion/filter.py`, `compass/fusion/screen.py`, `tests/fusion_sim.py`
- Test: `tests/test_fusion_filter.py`

**Interfaces:**
- Consumes: `Sample` (Task 1); `compass.solver.Solution`, `heading_roll`; `tests.synth.epochs`, `synth.sky`.
- Produces:
  - `rot`: `skew, qmul, qexp, qnorm, qmat, q_from_euler, euler(R) -> (roll, pitch, yaw), rz, enu_to_ned, ned_to_enu, azimuth(u_ned), baseline_body(rover_side, heading_offset_deg=0, tilt_offset_deg=0)`.
  - `filter`: `Params` (dataclass, fields as in the code), `FixResult(accepted, nis, reason)`, `AttitudeFilter(b_body, params)` with
    `step(sample)`, `update_fix(tow_ms, b_enu, sigma_az_rad, sigma_tilt_rad, gate=True) -> FixResult`, `reset_heading()`,
    `abs_time(tow_ms) -> float`, `attitude_deg() -> (roll, pitch, heading)`, `sigma_heading_deg()`, `baseline_azimuth_deg()`,
    `rate_of_turn()`, `bias_sigma()`, `relative_world(t0, t1) -> (M, u1) | None`; attributes `state` ("off" | "tilt" | "heading"),
    `bg`, `s`, `t`, `last_fix_t`, `speed`.
  - `screen`: `chi2_threshold(dof, p)`, `fix_problem(sol, max_sigma_deg=4.0, max_len_err_m=0.06) -> str | None`, `WindowCheck(n=10, p=1e-4)` with `add(nis) -> bool`, `clear()`, `nis`.
  - `tests/fusion_sim.py`: `T0, RATE, motion(...) -> (t, R)`, `imu(t, R, ...) -> list[Sample]`, `tow_ms(t_rel)`, `fix(R, b_body, sigma_deg, seed, length, error_deg)`, `epochs(R, b_body, t_rel, sky, noise_cyc, seed)`.

- [ ] **Step 1: Write the simulator** (test support, used by this task's and later tasks' tests)

`tests/fusion_sim.py`:

```python
"""Simulated boat for the fusion tests: true attitude, IMU samples, GNSS fixes and receiver epochs."""
import math

import numpy as np

from compass.fusion.imu_stream import Sample
from compass.fusion.rot import ned_to_enu, q_from_euler, qexp, qmat
from tests import synth

G0 = 9.80665
WEEK_S = 604800.0
T0 = 2448 * WEEK_S + 345600.0        # GPS seconds: some week, Thursday 00:00 of it
RATE = 105.7                          # the LSM6DSO's real output rate on the relay


def motion(seconds, rate=RATE, yaw0=100.0, turn_dps=0.0, heel_deg=0.0, roll_amp=0.0, roll_period=6.0,
           pitch_deg=0.0, pitch_amp=0.0, pitch_period=4.5, start_s=0.0):
    """Times (s from T0) and body -> NED rotation matrices. Turning and waves begin at start_s."""
    t = np.arange(0.0, seconds, 1.0 / rate)
    tm = np.maximum(t - start_s, 0.0)
    yaw = math.radians(yaw0) + math.radians(turn_dps) * tm
    roll = math.radians(heel_deg) + math.radians(roll_amp) * np.sin(2 * math.pi * tm / roll_period)
    pitch = math.radians(pitch_deg) + math.radians(pitch_amp) * np.sin(2 * math.pi * tm / pitch_period)
    R = np.array([qmat(q_from_euler(r, p, y)) for r, p, y in zip(roll, pitch, yaw)])
    return t, R


def imu(t, R, bias_dps=(0.0, 0.0, 0.0), scale_z=0.0, noise=math.radians(0.05), acc_noise=0.02,
        acc_world=None, seed=0):
    """Inertial samples. Gyro: true rate + bias, z rate scaled by 1/(1 - scale_z), white noise
    `noise` rad/s/sqrt(Hz). acc_world(t) -> (n, 3) kinematic acceleration in NED, if given."""
    rng = np.random.default_rng(seed)
    dt = t[1] - t[0]
    A = np.einsum("nji,njk->nik", R[:-1], R[1:])                 # R_k^T R_k+1
    w = np.stack([A[:, 2, 1] - A[:, 1, 2], A[:, 0, 2] - A[:, 2, 0], A[:, 1, 0] - A[:, 0, 1]], 1) / (2 * dt)
    w = np.vstack([w[:1], w])
    w[:, 2] /= 1.0 - scale_z
    gyro = w + np.radians(bias_dps) + rng.normal(0.0, noise * math.sqrt(1.0 / dt), w.shape)
    aw = np.zeros((len(t), 3)) if acc_world is None else np.asarray(acc_world(t))
    f_world = aw - np.array([0.0, 0.0, G0])
    acc = np.einsum("nji,nj->ni", R, f_world) + rng.normal(0.0, acc_noise, (len(t), 3))
    return [Sample(T0 + t[k], gyro[k], acc[k]) for k in range(len(t))]


def tow_ms(t_rel) -> int:
    return int(round(((T0 + t_rel) % WEEK_S) * 1000))


def fix(R, b_body, sigma_deg=0.2, seed=0, length=0.893, error_deg=0.0):
    """Baseline ENU vector for attitude R, with a random rotation of sigma_deg per axis plus a fixed
    azimuth error (a false fix)."""
    rng = np.random.default_rng(seed)
    u = R @ b_body
    u = qmat(qexp(np.radians(rng.normal(0.0, sigma_deg, 3)))) @ u
    u = qmat(q_from_euler(0.0, 0.0, math.radians(error_deg))) @ u
    return ned_to_enu(u) * length


def epochs(R, b_body, t_rel, sky, noise_cyc=0.01, seed=0, length=0.893):
    """Receiver epochs (base, rover, geom) for the true attitude R at time t_rel."""
    b_enu = ned_to_enu(R @ b_body) * length
    return synth.epochs(b_enu, sky, tow_ms(t_rel), noise_cyc=noise_cyc, seed=seed)
```

- [ ] **Step 2: Write the failing tests**

`tests/test_fusion_filter.py`:

```python
"""The attitude filter, IMU decoding and fix screening, on the simulated boat (tests/fusion_sim.py)."""
import math

import numpy as np
import pytest

from compass import geo
from compass.config import Config
from compass.fusion.filter import AttitudeFilter
from compass.fusion.rot import baseline_body, euler, ned_to_enu, q_from_euler, qmat
from compass.fusion.screen import WindowCheck, chi2_threshold, fix_problem
from compass.solver import Solution, heading_roll
from tests import fusion_sim as fs

BB = baseline_body("starboard")


def run(seconds, mot, imu_kw=None, fix_until=None, late=0.0, sigma=0.2, error=None):
    """Drive a filter with simulated IMU samples and 1 Hz fixes (from t = 2 s). error(t) -> false-fix
    azimuth error in degrees. Returns (filter, true (roll, pitch, heading) at the end, fix results)."""
    t, R = fs.motion(seconds, **mot)
    f = AttitudeFilter(BB)
    pending, results, nxt = [], [], 2.0
    for k, smp in enumerate(fs.imu(t, R, **(imu_kw or {}))):
        f.step(smp)
        if t[k] >= nxt - 1e-9:
            nxt += 1.0
            if fix_until is None or t[k] <= fix_until:
                e = error(t[k]) if error else 0.0
                pending.append((t[k] + late, fs.tow_ms(t[k]), fs.fix(R[k], BB, sigma, seed=k, error_deg=e)))
        while pending and pending[0][0] <= t[k]:
            _, tow, b = pending.pop(0)
            results.append((t[k], f.update_fix(tow, b, math.radians(sigma), math.radians(sigma))))
    r, p, y = euler(R[-1])
    return f, (math.degrees(r), math.degrees(p), math.degrees(y) % 360.0), results


def test_heading_is_corrected_for_pitch_and_heel():
    f, truth, _ = run(60, dict(yaw0=100.0, heel_deg=20.0, pitch_deg=5.0))
    roll, pitch, heading = f.attitude_deg()
    assert f.state == "heading"
    assert geo.angdiff(heading, truth[2]) < 0.2
    assert abs(roll - truth[0]) < 0.5 and abs(pitch - truth[1]) < 0.5
    R = qmat(q_from_euler(*np.radians([20.0, 5.0, 100.0])))
    naive, _ = heading_roll(ned_to_enu(R @ BB), Config(rover_side="starboard"))
    assert geo.angdiff(naive, 100.0) > 1.5            # what the service publishes today


MOVING = dict(yaw0=10.0, turn_dps=3.0, roll_amp=8.0, pitch_amp=3.0)
BIASED = dict(bias_dps=(0.8, -0.5, 0.6), scale_z=0.01)


def test_learns_gyro_bias_and_coasts():
    f, truth, res = run(240, MOVING, BIASED, fix_until=180)
    assert all(r.accepted for _, r in res)
    assert math.degrees(f.bg[2]) == pytest.approx(0.6, abs=0.05)
    err = geo.angdiff(f.attitude_deg()[2], truth[2])          # after 60 s without fixes
    assert err < 1.0 and err < 3 * f.sigma_heading_deg()


def test_late_fixes_give_the_on_time_answer():
    f1, _, _ = run(120, MOVING, BIASED)
    f2, _, res = run(120, MOVING, BIASED, late=0.6)
    assert all(r.accepted for _, r in res)
    assert geo.angdiff(f1.attitude_deg()[2], f2.attitude_deg()[2]) < 0.05


def test_false_fix_is_rejected_and_ignored():
    f, truth, res = run(60, MOVING, error=lambda t: 30.0 if 40 <= t < 50 else 0.0)
    gated = [r for t, r in res if 40 <= t < 50]
    assert gated and all(not r.accepted and r.reason == "gate" for r in gated)
    assert geo.angdiff(f.attitude_deg()[2], truth[2]) < 0.5


def test_reset_heading_takes_the_next_fix():
    f, truth, _ = run(20, MOVING)
    f.reset_heading()
    assert f.state == "tilt"
    t, R = fs.motion(20.5, **MOVING)
    for k in range(len(t)):
        if t[k] > 20.0:
            f.step(fs.imu(t[k - 1:k + 1], R[k - 1:k + 1])[1])
    r = f.update_fix(fs.tow_ms(t[-1]), fs.fix(R[-1], BB, error_deg=40.0), math.radians(0.2), math.radians(0.2))
    assert r.accepted and f.state == "heading"
    assert geo.angdiff(f.attitude_deg()[2], (math.degrees(euler(R[-1])[2]) + 40.0) % 360) < 0.5


def test_fix_too_old_or_without_imu():
    f = AttitudeFilter(BB)
    assert f.update_fix(0, [0.893, 0, 0], 0.01, 0.01).reason == "no-imu"
    f, _, _ = run(20, MOVING)
    assert f.update_fix(fs.tow_ms(5.0), [0.893, 0, 0], 0.01, 0.01).reason == "stale"


def test_chi2_threshold():
    assert chi2_threshold(2, 1e-3) == pytest.approx(13.8155, abs=1e-3)
    assert chi2_threshold(20, 1e-3) == pytest.approx(45.315, rel=0.01)       # table value


def test_window_check_flags_a_run_of_large_innovations():
    w = WindowCheck(n=10, p=1e-4)
    assert not any(w.add(2.0) for _ in range(30))           # chi-square(2) has mean 2
    flags = [w.add(8.0) for _ in range(10)]                # flagged once the sum passes about 52 ...
    assert flags.index(True) == 5 and len(w.nis) == 4       # ... then the window starts again


def test_fix_problem():
    ok = Solution(0, "TRACK", 10.0, 0.0, 0.3, 0.5, [0.0, 0.893, 0.0], 0.01)
    assert fix_problem(ok) is None
    assert fix_problem(Solution(0, "SEARCH")) == "no-fix"
    assert fix_problem(Solution(0, "TRACK", 10.0, 0.0, 5.0, 0.5, [0.0, 0.893, 0.0], 0.01)) == "sigma"
    assert fix_problem(Solution(0, "TRACK", 10.0, 0.0, 0.3, 0.5, [0.0, 0.893, 0.0], 0.08)) == "length"
```

- [ ] **Step 3: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_filter.py`
Expected: FAIL, `ModuleNotFoundError: No module named 'compass.fusion.rot'`

- [ ] **Step 4: Write the rotation helpers**

`compass/fusion/rot.py`:

```python
"""Rotation helpers. Body frame FRD, world NED, quaternions (w, x, y, z) rotate body vectors into NED."""
import math

import numpy as np


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw])


def qexp(v):
    """Quaternion of the rotation vector v (rad)."""
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.array([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    s = math.sin(a / 2) / a
    return np.array([math.cos(a / 2), s * v[0], s * v[1], s * v[2]])


def qnorm(q):
    return q / np.linalg.norm(q)


def qmat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def q_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def euler(R):
    """(roll, pitch, yaw) of a body -> NED rotation matrix, ZYX convention."""
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
            math.atan2(R[1, 0], R[0, 0]))


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def enu_to_ned(v):
    v = np.asarray(v, float)
    return np.stack([v[..., 1], v[..., 0], -v[..., 2]], -1)


ned_to_enu = enu_to_ned        # the same swap both ways


def azimuth(u_ned) -> float:
    return math.atan2(u_ned[1], u_ned[0])


def baseline_body(rover_side: str, heading_offset_deg: float = 0.0, tilt_offset_deg: float = 0.0):
    """Unit baseline (base -> rover) in the body frame, matching compass.solver.heading_roll:
    starboard rover: bow heading = baseline azimuth - 90 - offset; port: + 90 - offset."""
    a = math.radians((90.0 if rover_side == "starboard" else -90.0) + heading_offset_deg)
    t = math.radians(tilt_offset_deg)
    return np.array([math.cos(t) * math.cos(a), math.cos(t) * math.sin(a), -math.sin(t)])
```

- [ ] **Step 5: Write the filter**

`compass/fusion/filter.py`:

```python
"""Error-state Kalman filter: attitude from the gyro, the GNSS baseline and gravity.

Nominal state: q (body FRD -> NED), gyro bias bg (rad/s), z-gyro scale error s.
Error state (7): dtheta (body frame, q_true = q * exp(dtheta)), dbg (3), ds (1).
A GNSS fix measures the baseline direction (2 dof: heading and heel). Rotation about the baseline (pitch,
for an athwartships rod) is invisible to GNSS, so pitch comes from gravity. Fixes arrive late, so each is
applied at its own time: rewind to the stored state, update, re-propagate the stored samples.
States: "off" (no IMU yet) -> "tilt" (gravity only, heading unknown) -> "heading" (after a fix)."""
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
    gyro_noise: float = math.radians(0.05)          # rad/s/sqrt(Hz), Yoder 2022 Table II
    bias_rw: float = math.radians(30 / 3600) / 10   # rad/s/sqrt(s): about 30 deg/h per 100 s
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
    fix_gate: float = 13.82                         # chi-square, 2 dof, p = 1e-3
    keep_s: float = 8.0                             # stored samples and states
    max_gap: float = 0.5                            # s without samples -> start again


@dataclass
class FixResult:
    accepted: bool
    nis: float = float("nan")
    reason: str = ""


class AttitudeFilter:
    def __init__(self, b_body, params: Params = Params()):
        self.b = np.asarray(b_body, float) / np.linalg.norm(b_body)
        self.p = params
        self.speed = 0.0          # m/s over ground, for the centripetal term; set by the caller
        self._off()

    # -- state -------------------------------------------------------------------------------------
    def _off(self):
        self.state = "off"
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.bg = np.zeros(3)
        self.s = 0.0
        self.P = np.zeros((7, 7))
        self.t = None
        self.w = np.zeros(3)
        self.hist: deque = deque()      # (sample, q, bg, s, P) after each propagation
        self.last_fix_t = None
        self._win_reset()

    def _win_reset(self):
        self.win_t0, self.win_n = None, 0
        self.win_g, self.win_g2 = np.zeros(3), np.zeros(3)
        self.win_a, self.win_res, self.win_fp = np.zeros(3), np.zeros(3), np.zeros(3)

    def _world_cov(self):
        R = qmat(self.q)
        return R, R @ self.P[0:3, 0:3] @ R.T, R @ self.P[0:3, 3:7]

    def _set_world_cov(self, R, Cw, Cwb):
        self.P[0:3, 0:3] = R.T @ Cw @ R
        self.P[0:3, 3:7] = R.T @ Cwb
        self.P[3:7, 0:3] = self.P[0:3, 3:7].T

    def _set_yaw_var(self, var):
        R, Cw, Cwb = self._world_cov()
        Cw[2, :] = Cw[:, 2] = 0.0
        Cw[2, 2] = var
        Cwb[2, :] = 0.0
        self._set_world_cov(R, Cw, Cwb)

    def reset_heading(self):
        """Forget the heading (e.g. after an inconsistent run of fixes); the next fix sets it again."""
        if self.state == "heading":
            self.state = "tilt"
            self._set_yaw_var(math.pi ** 2)

    def _init_tilt(self, f, g_mean, g_std):
        pitch = math.atan2(f[0], math.hypot(f[1], f[2]))
        roll = math.atan2(-f[1], -f[2])
        self.q = q_from_euler(roll, pitch, 0.0)
        still = float(np.max(g_std)) < self.p.still_max
        self.bg = g_mean.copy() if still else np.zeros(3)
        b0 = self.p.bias0_still if still else self.p.bias0
        self.P = np.diag([0, 0, 0, b0 ** 2, b0 ** 2, b0 ** 2, self.p.scale0 ** 2]).astype(float)
        R = qmat(self.q)
        self._set_world_cov(R, np.diag([self.p.tilt0 ** 2, self.p.tilt0 ** 2, math.pi ** 2]),
                            np.zeros((3, 4)))
        self.state = "tilt"

    # -- propagation -------------------------------------------------------------------------------
    def _propagate(self, smp, dt):
        m = smp.gyro - self.bg
        w = m.copy()
        w[2] *= 1.0 - self.s
        self.w = w
        self.q = qnorm(qmul(self.q, qexp(w * dt)))
        F = np.eye(7)
        F[0:3, 0:3] -= skew(w) * dt
        F[0:3, 3:6] = -np.eye(3) * dt
        F[2, 6] = -m[2] * dt
        p = self.p
        Q = np.array([p.gyro_noise ** 2] * 3 + [p.bias_rw ** 2] * 3 + [p.scale_rw ** 2]) * dt
        self.P = F @ self.P @ F.T + np.diag(Q)

    def _record(self, smp):
        self.hist.append((smp, self.q.copy(), self.bg.copy(), self.s, self.P.copy()))
        while self.hist and self.hist[0][0].t < smp.t - self.p.keep_s:
            self.hist.popleft()

    def step(self, smp):
        """One inertial sample (compass.fusion.imu_stream.Sample)."""
        if self.t is not None:
            dt = smp.t - self.t
            if dt <= 0:
                return
            if dt > self.p.max_gap:
                self._off()
            elif self.state != "off":
                self._propagate(smp, dt)
        self.t = smp.t
        if self.state != "off":
            self._record(smp)
        self._window(smp)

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
            fp = qmat(self.q).T @ np.array([0.0, 0.0, -G0])
            self.win_res += f - fp
            self.win_fp += fp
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
            self._gravity(self.win_res / n, self.win_fp / n)
        self._win_reset()

    def _update(self, z, H, Rm):
        S = H @ self.P @ H.T + Rm
        Si = np.linalg.inv(S)
        nis = float(z @ Si @ z)
        return nis, S, Si

    def _correct(self, z, H, Rm, Si):
        K = self.P @ H.T @ Si
        dx = K @ z
        IKH = np.eye(7) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T
        self.q = qnorm(qmul(self.q, qexp(dx[0:3])))
        self.bg = self.bg + dx[3:6]
        self.s += dx[6]

    def _gravity(self, res, fp):
        if abs(np.linalg.norm(res + fp) - G0) > self.p.acc_gate:
            return
        H = np.zeros((3, 7))
        H[:, 0:3] = skew(fp)
        Rm = np.eye(3) * self.p.acc_sigma ** 2
        _, _, Si = self._update(res, H, Rm)
        self._correct(res, H, Rm, Si)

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
            self.q = qmul(q_from_euler(0.0, 0.0, azimuth(u_meas) - azimuth(u)), self.q)
            self._set_yaw_var(max(sa, p.fix_sigma_floor) ** 2 + p.fix_sigma_floor ** 2)
            self.state = "heading"
            gate = False
            R = qmat(self.q)
            u = R @ self.b
        e1 = np.cross(DOWN, u)
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(u, e1)
        E = np.vstack([e1, e2])
        z = E @ u_meas
        H = np.zeros((2, 7))
        H[:, 0:3] = E @ (-R @ skew(self.b))
        cos_t = math.hypot(u[0], u[1])
        Rm = np.diag([(max(sa, p.fix_sigma_floor) * cos_t) ** 2, max(st, p.fix_sigma_floor) ** 2])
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
            saved = (self.q, self.bg, self.s, self.P, self.t, self.w, self.state, list(self.hist))
            later = [h[0] for h in list(self.hist)[k + 1:]]
            smp, q, bg, s, P = self.hist[k]
            self.q, self.bg, self.s, self.P, self.t = q.copy(), bg.copy(), s, P.copy(), smp.t
            for _ in later:
                self.hist.pop()
            if later and t > self.t:
                self._propagate(later[0], t - self.t)
                self.t = t
            res = self._apply_fix(u_meas, sigma_az, sigma_tilt, gate)
            if not res.accepted:
                (self.q, self.bg, self.s, self.P, self.t, self.w, self.state, h) = saved
                self.hist = deque(h)
                return res
            for smp in later:
                self._propagate(smp, smp.t - self.t)
                self.t = smp.t
                self._record(smp)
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
```

- [ ] **Step 6: Write the screening**

`compass/fusion/screen.py`:

```python
"""Screening of GNSS fixes before they reach the filter, and a windowed consistency check.

Gates after Zhu et al. 2019 (Table IV: heading sigma, baseline length); the per-fix chi-square gate lives in
the filter. The windowed check after Yoder & Humphreys 2022 (section IV-D): a run of accepted fixes whose
normalised innovations are jointly too large means the filter has taken a wrong turn, so its heading is reset."""
from collections import deque
from statistics import NormalDist


def chi2_threshold(dof: int, p: float) -> float:
    """Upper p-quantile of chi-square with dof degrees of freedom (Wilson-Hilferty; exact for 2 dof)."""
    if dof == 2:
        import math
        return -2.0 * math.log(p)
    z = NormalDist().inv_cdf(1.0 - p)
    a = 2.0 / (9.0 * dof)
    return dof * (1.0 - a + z * a ** 0.5) ** 3


def fix_problem(sol, max_sigma_deg=4.0, max_len_err_m=0.06):
    """Why a solver Solution may not be used as a filter measurement, or None if it may."""
    if sol.state != "TRACK" or sol.baseline_enu is None or sol.sigma_heading_deg is None:
        return "no-fix"
    if sol.sigma_heading_deg > max_sigma_deg or (sol.sigma_roll_deg or 0.0) > max_sigma_deg:
        return "sigma"
    if sol.length_err_m is not None and abs(sol.length_err_m) > max_len_err_m:
        return "length"
    return None


class WindowCheck:
    """Sum of the last n accepted fixes' NIS (2 dof each) against chi-square(2n) at probability p."""

    def __init__(self, n=10, p=1e-4):
        self.n = n
        self.limit = chi2_threshold(2 * n, p)
        self.nis: deque = deque(maxlen=n)

    def add(self, nis: float) -> bool:
        """Record an accepted fix; True when the window is full and inconsistent (then it clears)."""
        self.nis.append(nis)
        if len(self.nis) == self.n and sum(self.nis) > self.limit:
            self.nis.clear()
            return True
        return False

    def clear(self):
        self.nis.clear()
```

- [ ] **Step 7: Run the tests**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_filter.py`
Expected: 9 passed (about 5 s). If `test_learns_gyro_bias_and_coasts` fails, check the sign conventions first:
`F[0:3, 3:6] = -I dt` and `F[2, 6] = -(m_z - b_z) dt`; the fix Jacobian is `E @ (-R @ skew(b_body))`.

- [ ] **Step 8: Commit**

```bash
git add compass/fusion/rot.py compass/fusion/filter.py compass/fusion/screen.py tests/fusion_sim.py tests/test_fusion_filter.py
git commit -m "Fusion: error-state attitude filter, fix screening, simulated boat

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 3: Gyro-rotated search stacking in the solver

**Files:**
- Create: `compass/fusion/aid.py`
- Modify: `compass/search.py` (`surface` -> `surface_b`), `compass/solver.py` (`step(..., aid=None)`, `_stacked`, `_agreeing`, agreement entries become `(tow_ms, b)`)
- Test: `tests/test_fusion_aid.py`

**Interfaces:**
- Consumes: `AttitudeFilter` (Task 2): `state`, `bias_sigma()`, `abs_time()`, `relative_world()`.
- Produces: `StackAid(filt, bias_max=radians(0.1))` with `ready() -> bool` and `rotate(tow_from_ms, tow_to_ms, B_enu) -> ndarray | None`;
  `search.surface_b(dd, B) -> ndarray`; `Solver.step(base, rover, geom=None, aid=None)`.

- [ ] **Step 1: Write the failing tests**

`tests/test_fusion_aid.py`:

```python
"""Gyro-aided stacking: the solver acquires while turning and heeling, and is unchanged when still."""
import math

import numpy as np

from compass.config import Config
from compass.fusion.aid import StackAid
from compass.fusion.filter import AttitudeFilter, Params
from compass.fusion.rot import baseline_body
from compass.solver import Solver
from tests import fusion_sim as fs, synth

BB = baseline_body("starboard")


def acquire(use_aid, turn_dps, roll_amp, params=Params()):
    """10 s still (so the filter learns the gyro offsets), then 30 s of motion with 1 Hz epochs.
    Returns the solver states as letters and the first TRACK solution with the true heading."""
    t, R = fs.motion(40, yaw0=30.0, turn_dps=turn_dps, roll_amp=roll_amp, pitch_amp=3.0, start_s=10.0)
    f = AttitudeFilter(BB, params)
    aid = StackAid(f)
    sky = synth.sky(3, seed=3)
    sv = Solver(Config(rover_side="starboard"))
    states, first, nxt = "", None, 10.0
    for k, smp in enumerate(fs.imu(t, R, bias_dps=(0.3, -0.2, 0.4), noise=math.radians(0.01))):
        f.step(smp)
        if t[k] >= nxt - 1e-9:
            nxt += 1.0
            base, rover, geom = fs.epochs(R[k], BB, t[k], sky, noise_cyc=0.03, seed=k)
            sol = sv.step(base, rover, geom, aid=aid if use_aid else None)
            states += sol.state[0]
            if sol.state == "TRACK" and first is None:
                first = (sol, math.degrees(math.atan2(R[k][1, 0], R[k][0, 0])) % 360.0)
    return states, first


def test_turning_boat_is_acquired_only_with_the_aid():
    states, _ = acquire(False, 6.0, 10.0)
    assert "T" not in states
    states, (sol, truth) = acquire(True, 6.0, 10.0)
    assert states.index("T") <= 4
    assert abs((sol.heading_deg - truth + 180) % 360 - 180) < 2.0


def test_still_boat_is_unchanged_by_the_aid():
    assert acquire(True, 0.0, 0.0)[0] == acquire(False, 0.0, 0.0)[0]


def test_aid_waits_for_the_gyro_bias():
    f = AttitudeFilter(BB, Params(still_max=0.0))          # never "still": bias stays unknown
    t, R = fs.motion(3, yaw0=30.0)
    for smp in fs.imu(t, R):
        f.step(smp)
    aid = StackAid(f)
    assert f.state == "tilt" and not aid.ready()
    assert aid.rotate(fs.tow_ms(1.0), fs.tow_ms(2.0), np.array([[0.0, 0.893, 0.0]])) is None


def test_rotation_follows_the_turn():
    t, R = fs.motion(12, yaw0=30.0, turn_dps=10.0, start_s=5.0)
    f = AttitudeFilter(BB)
    for smp in fs.imu(t, R, noise=math.radians(0.01)):
        f.step(smp)
    aid = StackAid(f)
    k1, k0 = len(t) - 1, int(np.searchsorted(t, t[-1] - 3.0))
    b1 = fs.ned_to_enu(R[k1] @ BB)
    b0 = aid.rotate(fs.tow_ms(t[k0]), fs.tow_ms(t[k1]), b1[None, :])[0]
    want = fs.ned_to_enu(R[k0] @ BB)
    assert math.degrees(math.acos(min(1.0, float(b0 @ want)))) < 0.3     # 30 deg of turn undone
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_aid.py`
Expected: FAIL, `ModuleNotFoundError: No module named 'compass.fusion.aid'`

- [ ] **Step 3: Write the aid**

`compass/fusion/aid.py`:

```python
"""Gyro aid for the solver's search (phase 3): stacking and agreement while the boat turns and heels."""
import math

import numpy as np

from .rot import enu_to_ned, ned_to_enu


class StackAid:
    """Maps candidate baselines at one epoch to another with the gyro. Uses only gyro rotation and the
    filter's tilt, never its heading: each candidate's own azimuth sets the heading the rotation is
    expressed in, so a wrong filter heading cannot steer the search."""

    def __init__(self, filt, bias_max=math.radians(0.1)):
        self.f = filt
        self.bias_max = bias_max

    def ready(self) -> bool:
        return self.f.state != "off" and float(np.max(self.f.bias_sigma())) <= self.bias_max

    def rotate(self, tow_from_ms, tow_to_ms, B_enu):
        """Candidate baselines (n x 3, ENU) at tow_to -> the same antenna pair at tow_from, or None."""
        if not self.ready():
            return None
        r = self.f.relative_world(self.f.abs_time(tow_from_ms), self.f.abs_time(tow_to_ms))
        if r is None:
            return None
        M, u1 = r
        U = enu_to_ned(np.atleast_2d(B_enu))
        d = np.arctan2(U[:, 1], U[:, 0]) - math.atan2(u1[1], u1[0])
        c, s = np.cos(d), np.sin(d)
        X = np.stack([c * U[:, 0] + s * U[:, 1], -s * U[:, 0] + c * U[:, 1], U[:, 2]], 1)
        Y = X @ M.T
        Z = np.stack([c * Y[:, 0] - s * Y[:, 1], s * Y[:, 0] + c * Y[:, 1], Y[:, 2]], 1)
        return ned_to_enu(Z)
```

- [ ] **Step 4: Give the search and the solver the optional aid**

```bash
git apply <<'PATCH'
diff --git a/compass/search.py b/compass/search.py
index a38be80..257ab7b 100644
--- a/compass/search.py
+++ b/compass/search.py
@@ -24,9 +24,14 @@ class Grid:
 
 
 def surface(dd, grid) -> np.ndarray:
+    return surface_b(dd, grid.B)
+
+
+def surface_b(dd, B) -> np.ndarray:
+    """Mean squared fractional residual for each candidate baseline in B (n x 3, ENU)."""
     if len(dd) == 0:
-        return np.zeros(len(grid.B))
-    x = dd.phi[None, :] - grid.B @ (dd.u / dd.lam[:, None]).T
+        return np.zeros(len(B))
+    x = dd.phi[None, :] - B @ (dd.u / dd.lam[:, None]).T
     rem = x - np.round(x)
     return np.mean(rem ** 2, axis=1)
 
diff --git a/compass/solver.py b/compass/solver.py
index 2673399..09bad65 100644
--- a/compass/solver.py
+++ b/compass/solver.py
@@ -10,7 +10,7 @@ from compass.config import Config
 from compass.epochs import LockMonitor, form_dd
 from compass.orbits import EphStore, geometry
 from compass.rtcm import WEEK_MS
-from compass.search import Grid, search, surface
+from compass.search import Grid, search, surface, surface_b
 from compass.track import Tracker
 
 
@@ -82,7 +82,8 @@ class Solver:
         return Solution(t, state, h, r, sh, sr, [float(x) for x in fit.b],
                         float(fit.free_len - self.cfg.baseline_m), n_dd, list(systems), ratio, list(flags))
 
-    def step(self, base, rover, geom=None) -> Solution:
+    def step(self, base, rover, geom=None, aid=None) -> Solution:
+        """aid: optional compass.fusion.aid.StackAid; None keeps the unaided behaviour exactly."""
         t = base.tow_ms
         slipped = self.locks.update("base", base) | self.locks.update("rover", rover)
         if geom is None:
@@ -93,21 +94,51 @@ class Solver:
         dd = form_dd(base, rover, geom, self.cfg, slipped)
         if self.state in ("TRACK", "HOLD"):
             return self._track(dd, t)
-        return self._search(dd, t)
-
-    def _search(self, dd, t):
+        return self._search(dd, t, aid)
+
+    def _stacked(self, dd, t, aid):
+        """The stack, with older epochs' surfaces re-evaluated on gyro-rotated candidates."""
+        stack = list(self.stack)
+        if aid is None or len(stack) < 2:
+            return stack
+        out = []
+        for d, s in stack:
+            if d is dd:
+                out.append((d, s))
+                continue
+            B = aid.rotate(d.tow_ms, t, self.grid.B)
+            if B is not None:
+                out.append((d, surface_b(d, B)))
+        return out
+
+    def _agreeing(self, t, aid) -> bool:
+        c = self.cfg
+        if aid is not None:
+            b_now = self.agree[-1][1]
+            az = [geo.azimuth_deg(b_now)]
+            for tk, bk in self.agree[:-1]:
+                m = aid.rotate(tk, t, b_now[None, :])
+                if m is None:
+                    break
+                # the current fix carried back to tk, compared with the fix found at tk
+                az.append((geo.azimuth_deg(b_now) + geo.azimuth_deg(bk) - geo.azimuth_deg(m[0])) % 360.0)
+            else:
+                return geo.circ_spread(az) <= c.agree_deg
+        return geo.circ_spread([geo.azimuth_deg(b) for _, b in self.agree]) <= c.agree_deg
+
+    def _search(self, dd, t, aid=None):
         c = self.cfg
         if len(dd) == 0:
             self.agree.clear()
             return Solution(t, "SEARCH", flags=["no-dd"])
         self.stack.append((dd, surface(dd, self.grid)))
-        sr = search(list(self.stack), c, self.grid)
+        sr = search(self._stacked(dd, t, aid), c, self.grid)
         if not sr.accepted:
             self.agree.clear()
             return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems,
                             ratio=sr.ratio, flags=list(sr.reasons))
-        self.agree = (self.agree + [geo.azimuth_deg(sr.fit.b)])[-c.agree_n:]
-        if len(self.agree) == c.agree_n and geo.circ_spread(self.agree) <= c.agree_deg:
+        self.agree = (self.agree + [(t, sr.fit.b)])[-c.agree_n:]
+        if len(self.agree) == c.agree_n and self._agreeing(t, aid):
             self.tracker.init(dd, sr.N)
             self.tracker.b = sr.fit.b
             self.state, self.n_track = "TRACK", 0
PATCH
```

- [ ] **Step 5: Run the new tests and the whole suite** (the unaided solver must be unchanged)

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_aid.py && .venv/bin/python -m pytest -q -p no:asyncio`
Expected: 4 passed; then the whole suite passes (dataset tests skip without `data/`).

- [ ] **Step 6: Commit**

```bash
git add compass/fusion/aid.py compass/search.py compass/solver.py tests/test_fusion_aid.py
git commit -m "Fusion: gyro-rotated search stacking and agreement (optional solver aid)

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 4: The Fusion glue and the real false-fix regression

**Files:**
- Create: `compass/fusion/fusion.py`
- Test: `tests/test_fusion_dataset.py`

**Interfaces:**
- Consumes: Tasks 1-3.
- Produces: `Fusion(rover_side, heading_offset_deg=0.0, coast_out_sigma_deg=2.0, params=Params())` with
  `feed_imu(bytes)`, `aid` (property: `StackAid` or None), `set_speed(mps)`, `on_solution(sol) -> FixResult | None`,
  `heading() -> (deg, sigma_deg) | None`, `status() -> str`; attributes `filter`, `imu`, `counts`.

- [ ] **Step 1: Write the failing test** (needs the local recordings; it skips without them)

`tests/test_fusion_dataset.py`:

```python
"""The real false fix (outdoor 12-min set, old settings) against the filter, with a still synthetic IMU:
the recording was made with the antennas standing still."""
import math, pathlib

import numpy as np
import pytest

from compass import geo, io
from compass.config import Config
from compass.fusion.fusion import Fusion
from compass.fusion.imu_stream import Sample
from compass.orbits import EphStore
from compass.solver import Solver

OUT12 = pathlib.Path(__file__).resolve().parent.parent / "data/outdoor/2026-12-09_static-north_12min"
G0 = 9.80665
WEEK0 = 2448 * 604800.0


def utc_sod(tow_ms):
    return (tow_ms // 1000 - 18) % 86400


@pytest.mark.skipif(not OUT12.exists(), reason="recordings are not in the public repo")
def test_false_fix_does_not_reach_the_fused_heading():
    cfg = Config(ratio_min=1.3, elev_mask_deg=15, rover_side="starboard")   # docs/findings.md
    store = EphStore()
    pairs = io.replay(OUT12, store)
    sv, fu = Solver(cfg, store), Fusion("starboard")
    rng = np.random.default_rng(1)
    t_imu, seen = None, []
    for base, rover in pairs:
        t_ep = WEEK0 + base.tow_ms / 1000.0
        start = t_ep - 1.0 if t_imu is None else t_imu
        for ts in np.arange(start + 1 / 105.7, t_ep + 0.3, 1 / 105.7):        # IMU 0.3 s ahead
            fu.filter.step(Sample(ts, rng.normal(0, 0.003, 3), np.array([0, 0, -G0]) + rng.normal(0, 0.02, 3)))
            t_imu = ts
        sol = sv.step(base, rover)
        r = fu.on_solution(sol)
        if r is not None:
            seen.append((utc_sod(sol.tow_ms), geo.azimuth_deg(sol.baseline_enu), r.accepted))
        if fu.filter.state == "heading" and utc_sod(base.tow_ms) <= 62400:
            # the true fixes wander 348-352 deg with multipath; the false fix is at 23 deg
            assert geo.angdiff(fu.filter.baseline_azimuth_deg(), 351.0) < 4.0, utc_sod(base.tow_ms)
    false = [s for s in seen if geo.angdiff(s[1], 23.0) < 5.0]
    true = [s for s in seen if geo.angdiff(s[1], 351.0) < 5.0]
    assert len(false) >= 20 and not any(a for *_, a in false)          # 17:19:20 UTC onwards
    assert len(true) >= 80 and all(a for *_, a in true)
    assert fu.counts["resets"] == 0
```

- [ ] **Step 2: Run it to see it fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_dataset.py`
Expected: FAIL, `ModuleNotFoundError: No module named 'compass.fusion.fusion'` (or SKIPPED where `data/` is absent: then
check Step 4 on a machine with the recordings before committing).

- [ ] **Step 3: Write the glue**

`compass/fusion/fusion.py`:

```python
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
        self.counts = {"fixes": 0, "accepted": 0, "gated": 0, "unusable": 0, "resets": 0}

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
        self.counts["fixes"] += 1
        r = self.filter.update_fix(sol.tow_ms, sol.baseline_enu, math.radians(sol.sigma_heading_deg),
                                   math.radians(sol.sigma_roll_deg if sol.sigma_roll_deg is not None
                                                else sol.sigma_heading_deg))
        if r.accepted:
            self.counts["accepted"] += 1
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
                f"resets {c['resets']}  imu dropped {self.imu.dropped_pico_time + self.imu.dropped_no_config}")
```

- [ ] **Step 4: Run the test**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_dataset.py`
Expected: 1 passed (about 5 s): all 22 false-fix epochs gated, all true fixes accepted, no resets.

- [ ] **Step 5: Commit**

```bash
git add compass/fusion/fusion.py tests/test_fusion_dataset.py
git commit -m "Fusion: service-facing glue; real false-fix regression

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 5: The fusion in the Pi service

**Files:**
- Modify: `compass/service/config.py` (`fusion`, `coast_out_sigma_deg`), `compass/service/nmea.py` (`rmc_speed_mps`),
  `compass/service/app.py` (IMU loop, 10 Hz publisher, aid to the solver, status), `deploy/gnss-compass.example.toml`, `docs/pi-service.md`
- Test: `tests/test_fusion_service.py`

**Interfaces:**
- Consumes: `Fusion` (Task 4); `Solver.step(..., aid=)` (Task 3).
- Produces: `Service.fused() -> (deg, sigma) | None`, `Service.publish_fused()`, `Service.fusion` (None when `fusion = false`),
  `Service.imu_up`; `nmea.rmc_speed_mps(sentence) -> float | None`.

- [ ] **Step 1: Write the failing tests**

`tests/test_fusion_service.py`:

```python
"""The fusion inside the service: fused heading published at 10 Hz, and per-fix publishing as before when
there is no fused heading."""
import json, math

import numpy as np

from compass.fusion.rot import baseline_body
from compass.imu import frames
from compass.service import config as scfg, nmea
from compass.service.app import Service
from compass.solver import Solution
from tests import fusion_sim as fs

BB = baseline_body("starboard")


def frames_for(samples):
    def raw(v, scale):
        return [int(np.clip(round(x / scale), -32768, 32767)) for x in v]
    out = frames.encode(frames.CONFIG, frames.GYRO_SCALE, frames.ACC_SCALE, frames.MAG_SCALE,
                        1, 0, 0, 0, 1, 0, 0, 0, 1, 0.0, 0.0, *([0.0] * 9), 0.0, 0.0, 0.0, 0.0, 0)
    for s in samples:
        out += frames.encode(frames.INERTIAL, int(round(s.t * 1e6)), 0, *raw(s.gyro, frames.GYRO_SCALE),
                             *raw(s.acc, frames.ACC_SCALE))
    return out


def headings(lines):
    return [math.degrees(v["value"]) for ln in lines for v in json.loads(ln)["updates"][0]["values"]
            if v["path"] == "navigation.headingTrue"]


def make(tmp_path, **kw):
    cfg = scfg.parse({"relay_host": "127.0.0.1", "rover_side": "starboard", "state_dir": str(tmp_path), **kw})
    svc = Service(cfg)
    sent = []
    svc.sk.broadcast = sent.append
    return svc, sent


def test_fused_heading_replaces_per_fix_heading(tmp_path):
    svc, sent = make(tmp_path)
    t, R = fs.motion(12, yaw0=100.0, heel_deg=15.0, pitch_deg=4.0)
    S = fs.imu(t, R, noise=math.radians(0.003))
    k = len(t) - 1
    svc.fusion.feed_imu(frames_for(S))
    b = fs.fix(R[k - 30], BB, sigma_deg=0.0)
    sol = Solution(fs.tow_ms(t[k - 30]), "TRACK", 0.0, 0.0, 0.2, 0.3, list(b), 0.0)
    svc.solver.step = lambda base, rover, aid=None: sol
    svc.on_epoch(None, None)                     # the fix initialises the fused heading ...
    assert headings(sent) == []                  # ... so the per-fix heading is not published
    svc.publish_fused()
    h = headings(sent)
    assert len(h) == 1 and abs((h[0] - 100.0 + 180) % 360 - 180) < 0.3
    assert "fusion heading" in svc.status_text()


def test_without_imu_the_per_fix_heading_is_published(tmp_path):
    svc, sent = make(tmp_path)
    sol = Solution(1000, "TRACK", 42.0, 0.0, 0.2, 0.3, [0.0, 0.893, 0.0], 0.0)
    svc.solver.step = lambda base, rover, aid=None: sol
    svc.on_epoch(None, None)
    svc.publish_fused()
    assert len(headings(sent)) == 1 and abs(headings(sent)[0] - 42.0) < 1e-4


def test_fusion_can_be_switched_off(tmp_path):
    svc, _ = make(tmp_path, fusion=False)
    assert svc.fusion is None and "fusion" not in svc.status_text()


def test_rmc_speed():
    rmc = b"$GNRMC,123519,A,4807.0380,N,01131.0000,E,10.0,084.4,230394,,,A*5A\r\n"
    assert abs(nmea.rmc_speed_mps(rmc) - 10.0 * 1852 / 3600) < 1e-9
    assert nmea.rmc_speed_mps(rmc.replace(b",A,48", b",V,48")) is None
    assert nmea.rmc_speed_mps(b"$GNGGA,123519,4807.038,N*47\r\n") is None
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_service.py`
Expected: FAIL (`unknown keys: fusion`, `no attribute 'fusion'`, `no attribute 'rmc_speed_mps'`)

- [ ] **Step 3: Apply the service changes**

```bash
git apply <<'PATCH'
diff --git a/compass/service/app.py b/compass/service/app.py
index 2f92e29..3552559 100644
--- a/compass/service/app.py
+++ b/compass/service/app.py
@@ -6,6 +6,7 @@ import logging
 import pathlib
 import time
 
+from compass.fusion.fusion import Fusion
 from compass.io import Pairer
 from compass.orbits import EphStore
 from compass.receiver import ReceiverDecoder, gnsslog
@@ -38,6 +39,9 @@ class Service:
         self.reconnects = 0
         self.recent = collections.deque(maxlen=600)      # solver states over the last ~10 min
         self.last = None
+        self.fusion = Fusion(cfg.rover_side, cfg.heading_offset_deg, cfg.coast_out_sigma_deg) \
+            if cfg.fusion else None
+        self.imu_up = False
         self._stop = None
         self._new_session()
 
@@ -53,12 +57,17 @@ class Service:
         if role == "base":
             for s in self.nmea_x.feed(data):
                 self.nmea_out.broadcast(nmea.with_variation(s, self.var.deg))
+                v = nmea.rmc_speed_mps(s)
+                if v is not None and self.fusion is not None:
+                    self.fusion.set_speed(v)
         for ep in self.dec[role].feed(data):
             for b, r in self.pairer.add(role, ep):
                 self.on_epoch(b, r)
 
     def on_epoch(self, base, rover):
-        sol = self.solver.step(base, rover)
+        sol = self.solver.step(base, rover, aid=self.fusion.aid if self.fusion is not None else None)
+        if self.fusion is not None:
+            self.fusion.on_solution(sol)
         prev = self.last.state if self.last is not None else None
         self.last = sol
         self.recent.append(sol.state)
@@ -67,13 +76,55 @@ class Service:
         if self.var.update(self.solver.llh, datetime.datetime.now(datetime.timezone.utc)):
             log.info("magnetic variation %.2f deg", self.var.deg)
             self.sk.broadcast(signalk.magnetic_variation(self.var.deg))
-        if sol.state == "TRACK" and sol.heading_deg is not None:
-            self.sk.broadcast(signalk.heading_true(sol.heading_deg))
+        if sol.state == "TRACK" and sol.heading_deg is not None and self.fused() is None:
+            self.sk.broadcast(signalk.heading_true(sol.heading_deg))      # no fused heading: as before
         line = truth.truth_line(sol, self.var.deg, self.cfg.truth_max_sigma_deg)
         if line is not None:
             self.truth.send(line)
         self.rec.solution(sol)
 
+    def fused(self):
+        return self.fusion.heading() if self.fusion is not None else None
+
+    def publish_fused(self):
+        """Called at 10 Hz: the fused bow heading, while it is good enough."""
+        h = self.fused()
+        if h is not None:
+            self.sk.broadcast(signalk.heading_true(h[0]))
+
+    async def _fast(self):
+        while True:
+            await asyncio.sleep(0.1)
+            self.publish_fused()
+
+    async def _imu_loop(self):
+        """The relay's raw IMU stream, reconnecting; the fusion simply stays off while it is down."""
+        fusion = self.fusion
+        assert fusion is not None
+        backoff = 1.0
+        while True:
+            try:
+                r, w = await asyncio.wait_for(
+                    asyncio.open_connection(self.cfg.relay_host, self.cfg.relay_imu_port), 10)
+            except (OSError, TimeoutError):
+                await asyncio.sleep(backoff)
+                backoff = min(30.0, backoff * 2)
+                continue
+            self.imu_up, backoff = True, 1.0
+            log.info("relay IMU stream connected")
+            try:
+                while True:
+                    data = await asyncio.wait_for(r.read(65536), self.cfg.silence_s)
+                    if not data:
+                        break
+                    fusion.feed_imu(data)
+            except (ConnectionError, OSError, TimeoutError) as e:
+                log.warning("relay IMU stream lost: %s", e)
+            finally:
+                w.close()
+                self.imu_up = False
+            await asyncio.sleep(backoff)
+
     # --- relay link ---------------------------------------------------------------------------------------
     async def _relay_loop(self):
         backoff = 1.0
@@ -181,7 +232,8 @@ class Service:
                 f"truth sent {self.truth.sent} ok {self.truth.accepted} rejected {self.truth.rejected}"
                 f"  variation {var}\n"
                 f"clients signalk {self.sk.count()} nmea {self.nmea_out.count()} status {self.status.count()}\n"
-                f"{self.rec.status()}\n")
+                f"{self.rec.status()}\n"
+                + (f"imu {'up' if self.imu_up else 'down'}  {self.fusion.status()}\n" if self.fusion else ""))
 
     def command(self, line: str) -> str:
         parts = line.split()
@@ -211,6 +263,8 @@ class Service:
             ready.set()
         tasks = [asyncio.create_task(self._relay_loop()), asyncio.create_task(self.truth.run()),
                  asyncio.create_task(self._periodic())]
+        if self.fusion is not None:
+            tasks += [asyncio.create_task(self._imu_loop()), asyncio.create_task(self._fast())]
         stop_wait = asyncio.create_task(self._stop.wait())
         done, _ = await asyncio.wait([stop_wait, *tasks], return_when=asyncio.FIRST_COMPLETED)
         error = next((t.exception() for t in done if t is not stop_wait and not t.cancelled() and t.exception()),
diff --git a/compass/service/config.py b/compass/service/config.py
index 03c1e1a..c70ef40 100644
--- a/compass/service/config.py
+++ b/compass/service/config.py
@@ -27,6 +27,8 @@ class ServiceConfig:
     max_record_min: int = 120
     truth_max_sigma_deg: float = 1.0
     silence_s: float = 5.0
+    fusion: bool = True                 # gyro fusion from the relay's raw IMU stream
+    coast_out_sigma_deg: float = 2.0    # publish fused heading while its 1-sigma is below this
     solver: dict = field(default_factory=dict)
 
     def solver_config(self) -> Config:
diff --git a/compass/service/nmea.py b/compass/service/nmea.py
index ba79c54..d414ccd 100644
--- a/compass/service/nmea.py
+++ b/compass/service/nmea.py
@@ -29,6 +29,19 @@ class NmeaExtractor:
         return out
 
 
+def rmc_speed_mps(sentence: bytes):
+    """Speed over ground from a valid RMC sentence, m/s; None for other sentences or no fix."""
+    if sentence[3:6] != b"RMC" or b"*" not in sentence:
+        return None
+    f = sentence[1:sentence.index(b"*")].decode(errors="replace").split(",")
+    if len(f) < 8 or f[2] != "A" or not f[7]:
+        return None
+    try:
+        return float(f[7]) * 1852.0 / 3600.0
+    except ValueError:
+        return None
+
+
 def with_variation(sentence: bytes, deg) -> bytes:
     """Fill an RMC sentence's empty magnetic-variation fields with `deg` (east positive), as a marine GPS would.
     The LC29H leaves them empty, and SignalK would otherwise publish navigation.magneticVariation = null
PATCH
```

- [ ] **Step 4: Document the new settings**

```bash
git apply <<'PATCH'
diff --git a/deploy/gnss-compass.example.toml b/deploy/gnss-compass.example.toml
index 1a96f70..6d466c5 100644
--- a/deploy/gnss-compass.example.toml
+++ b/deploy/gnss-compass.example.toml
@@ -14,6 +14,8 @@ heading_offset_deg = 0.0          # mounting correction: rod not exactly athwart
 # state_dir = "/var/lib/gnss-compass"
 # max_record_min = 120
 # truth_max_sigma_deg = 1.0
+# fusion = true                   # gyro fusion from the relay's raw IMU stream (port 2103)
+# coast_out_sigma_deg = 2.0       # publish the fused heading while its 1-sigma is below this
 
 # [solver]                        # any compass.config.Config field, e.g.
 # baseline_m = 0.893
diff --git a/docs/pi-service.md b/docs/pi-service.md
index 3f176d7..f261934 100644
--- a/docs/pi-service.md
+++ b/docs/pi-service.md
@@ -37,7 +37,13 @@ never commit them to the public repo.
 
 - `journalctl -u gnss-compass -f`: once a minute a summary line, plus state changes and relay reconnects.
 - `relay ... unreachable`: check `relay_host`; the relay's own status is `printf 'status\n' | nc RELAY 2100`.
-- No heading in SignalK: it is only sent in TRACK. `status` shows the solver state and the share of TRACK.
+- No heading in SignalK: without a fused heading it is only sent in TRACK. `status` shows the solver state
+  and the share of TRACK.
+- Gyro fusion: `status` has an `imu up|down` line with the filter state (`off`: no IMU data, `tilt`: no fix
+  yet, `heading`: fused). While it is `heading` with sigma under `coast_out_sigma_deg`, headingTrue is
+  sent at 10 Hz from the filter, corrected for pitch and heel, and keeps coming through short GNSS gaps.
+  `gated` counts fixes the filter refused as inconsistent with the gyro; `resets` counts runs of fixes
+  that were jointly inconsistent, after which the next fix sets the heading again.
 - The Pi has no clock battery. The variation uses the system date, which only needs to be right to the month.
 
 ## First run on the Pi (checklist)
PATCH
```

- [ ] **Step 5: Run the new tests and the service end-to-end tests** (no IMU there: output must be as before)

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_service.py tests/test_service_units.py tests/test_service_io.py tests/test_service_e2e.py`
Expected: all pass (the e2e tests skip without `data/`).

- [ ] **Step 6: Try it against the real relay** (indoors the solver stays in SEARCH; this checks the IMU path)

```bash
D=$(mktemp -d /tmp/claude-1000/s/862861199018/scratchpad/svc-XXXX)
printf 'relay_host = "192.168.1.129"\nrover_side = "starboard"\nstate_dir = "%s"\nbind = "127.0.0.1"\n' "$D" > "$D/svc.toml"
timeout 40 .venv/bin/python -m compass.service --config "$D/svc.toml" & sleep 30; printf 'status\n' | nc 127.0.0.1 2110; wait
```
Expected: the status shows `imu up  fusion tilt ... gyro bias ...` with biases near the offsets the relay
measures at rest (about -0.84, -0.46, +0.44 deg/s on the desk), and `dropped` not growing.

- [ ] **Step 7: Commit**

```bash
git add compass/service/config.py compass/service/nmea.py compass/service/app.py deploy/gnss-compass.example.toml docs/pi-service.md tests/test_fusion_service.py
git commit -m "Service: gyro fusion, 10 Hz fused heading with per-fix fallback

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

---

### Task 6: Gyro noise numbers into the filter, and the docs

**Files:**
- Modify: `compass/fusion/filter.py` (`Params` noise values), `docs/findings.md`, `docs/decisions.md`
- Test: the whole suite

**Interfaces:**
- Consumes: `tools/allan.py` (Task 1) on the finished overnight recording (the recorder stops itself after 12 h).

- [ ] **Step 1: Run the noise tool on the whole recording**

Run: `.venv/bin/python tools/allan.py "$(cat /tmp/claude-1000/s/862861199018/scratchpad/ALLAN_DIR)"/imu-*.bin`
Expected: one row per axis over 10+ hours, with a temperature range and, if it changed by 0.5 °C or more, a slope.

- [ ] **Step 2: Set the filter's noise from it**, with margin for a boat (vibration, temperature swings):
  - `gyro_noise = math.radians(2 * N)`, N = the largest axis noise density in deg/s/sqrt(Hz), but no lower than
    `math.radians(0.005)`;
  - `bias_rw = math.radians(2 * BI / 3600) / 10`, BI = the largest bias instability in deg/h (the bias wanders about
    BI over 100 s);
  - a temperature slope above 0.005 deg/s/°C goes in findings as a reason for a temperature state in phase 4.

  Edit the two `Params` lines in `compass/fusion/filter.py` and keep the comments saying where the numbers come from.

- [ ] **Step 3: Run the whole suite** (the filter tests were written with the conservative noise, and must still pass)

Run: `.venv/bin/python -m pytest -q -p no:asyncio`
Expected: all pass. If a filter test fails, the new noise is too optimistic for the simulator's default noise of
0.05 deg/s/sqrt(Hz): pass `noise=math.radians(N)` to `fs.imu` in that test rather than loosening an assertion.

- [ ] **Step 4: Write the findings** — append to `docs/findings.md`:

```markdown
## Gyro noise (LSM6DSO on the relay, still, overnight 2026-12-11)

| Axis | Offset deg/s | Noise deg/s/sqrt(Hz) | ARW deg/sqrt(h) | Bias instability deg/h | Temp slope deg/s/C |
|---|---|---|---|---|---|
| x | ... | ... | ... | ... | ... |
| y | ... | ... | ... | ... | ... |
| z | ... | ... | ... | ... | ... |

Recording: N h at 105.7 Hz, temperature A..B C. Filter: gyro_noise and bias_rw set from this (2x margin).

## Gyro fusion, phases 1-3 (simulation and the outdoor 12-min set)

- Pitch 5 deg with heel 20 deg: fused bow heading within 0.2 deg; the per-fix heading is 1.8 deg off.
- Real false fix (ratio_min 1.3, elev 15): all 22 epochs at 23 deg gated, all true fixes accepted, no resets.
- Fix noise floor 1 deg: the solver's sigma (~0.1 deg) is optimistic; true fixes wander 348-352 deg with multipath.
- Turning 6 deg/s with 10 deg rolling: acquired in 3 epochs with the stacking aid, never without it.
```

Fill the table from Step 1.

- [ ] **Step 5: Mark the phases in `docs/decisions.md`**: in the sub-project table, row 5 becomes
  `Phases 1-3 done (laptop-tested): [spec](superpowers/specs/2026-12-11-gyro-fusion-design.md); phase 4 next, then outdoor validation`.

- [ ] **Step 6: Commit**

```bash
git add compass/fusion/filter.py docs/findings.md docs/decisions.md
git commit -m "Fusion: filter noise from the overnight gyro recording; findings

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

