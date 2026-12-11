# Gyro fusion, phase 4 (aided search): implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Let the gyro help the solver: a narrow search window around the filter's predicted baseline,
screening of double differences and carried integers against that prediction, and a veto on weak unaided
solutions the gyro disagrees with, without ever letting the filter's own prediction feed back into it.

**Architecture:** The filter predicts the baseline at each epoch (`AttitudeFilter.predict_baseline`), which
`StackAid.predict` wraps in a `Prediction` that is *usable* only while its 1-sigma is under 1 deg and the
filter took a confirmed fix in the last 60 s. The solver always runs the unaided full search first; with a
usable prediction it refuses weak unaided solutions outside the window and, when the unaided search fails,
tries the windowed search. Fixes the window produced are "unconfirmed": they never reach the filter, the
truth link or the per-fix heading, until the unaided search agrees (to `agree_deg`) or the solver drops
them after `aid_confirm_s`. With `aid=None`, or no heading in the filter, the solver is unchanged.

**Tech Stack:** Python 3.11+, numpy; pytest; the uv venv in `.venv/`.

**Spec:** `docs/superpowers/specs/2026-12-11-gyro-fusion-design.md`, phase 4 (and its "Tests that must exist").

## Global Constraints

- Public repo: never commit `data/` recordings, coordinates or WiFi details.
- `Solver.step(..., aid=None)` behaves exactly as before; so does a solver given an aid whose filter has no
  heading. Every existing test passes unchanged.
- A fix produced with the filter's prediction never updates the filter (no feedback lock-in).
- Tests: `.venv/bin/python -m pytest -q -p no:asyncio`. Tests needing `data/` skip without it.
- Commit messages end with the two attribution lines used in every step below.

## Deviations from the spec, decided while planning (tested in a scratch checkout)

1. **Unconfirmed fixes never reach the filter.** The spec fed aided fixes to the filter and relied on the
   independent search and `aid_max_s` to bound the damage. On the 12-minute outdoor set that let a wrong
   integer set 4-5 deg from the truth drag the filter, which moved the window, which admitted the next
   wrong fix: the filter crept from 352 deg to 21 deg over 8 minutes. Now the prediction depends only on
   confirmed fixes and the gyro, so it cannot feed on itself.
2. **Window floor 3 deg in azimuth, not 5 deg** (and not "at least 10 deg wide", Eling): on a 0.893 m
   baseline wrong integer sets sit 4-5 deg from the truth, and a 5 deg window admitted them. On the snow-bank
   set every accepted real fix was within 2.6 deg of a usable prediction (p99 1.5 deg). **In tilt the floor is
   6 deg** (3 x the filter's 2 deg GNSS tilt floor): real fixes wander up to 6.2 deg in tilt (p99 3.3), and a
   3 deg tilt floor wrongly refused 1.5 % of good fixes. Aided fits whose least-squares refinement leaves the
   window are refused too: the refinement can walk from an in-window grid cell to a neighbouring integer set.
3. **Confirmation is agreement to `agree_deg` (2 deg)** with any accepted unaided search, not `xcheck_deg`
   (5 deg): the wrong integer sets are 4-5 deg away. Any accepted unaided search that disagrees drops an
   unconfirmed track at once (it was never trusted).
4. **The veto applies only to usable predictions** (within 60 s of a confirmed fix): a stale, wrong heading
   would otherwise block the true fix for as long as its sigma stays small.
5. **"aid-disagree" (reset the filter's heading) needs a strong unaided fix** (ratio >= `xcheck_ratio`): the
   known false fix on the 12-minute set had ratio 1.4 and would otherwise have reset the filter onto itself.
6. **Screening needs two thirds to agree.** With a wrong prediction about half of the double differences
   pass by chance (the 0.25-cycle floor is half of the 0.5-cycle range), so "half" detects nothing.
7. **No Eling 90 % short list:** the ratio test within the window does the same job.

## Evidence (scratch checkout, before writing this plan)

12-minute outdoor set (old settings, `ratio_min` 1.3, elevation mask 15 deg), still simulated gyro:

| | true fixes tracked | false fixes tracked | false fixes reaching the filter | gyro vetoes |
|---|---|---|---|---|
| unaided | 86 | 22 | 0 (gated) | - |
| aided, gyro seeds 2, 3, 4 | 91, 91, 91 | 0, 0, 0 | 0 | 9-11 |
| aided, gyro seed 1 | 3 | 50 | 47 | 1 |

Seed 1 is the case no prior can catch: a few hundredths of a degree of simulated gyro noise flip marginal
ratio tests early on, the first true tracks fail, and the false fix comes before the filter has any heading.
The same happens on `main` today with phase-3 stacking alone (seed 1: 3 true, 22 false; seeds 2-4 exactly
as unaided).

Snow-bank set (2 h outdoors, real relay IMU, 2026-12-11), solver rerun on the recorded receivers:

| | true fixes | false fixes reaching the filter | epochs with a published heading | error median / p95 / max |
|---|---|---|---|---|
| unaided | 2138 | 0 (151 gated) | 4200 | 0.52 / 1.96 / 3.8 deg |
| aided | 2759 (+185 unconfirmed) | 0 (68 gated) | 4831 | 0.49 / 1.96 / 5.0 deg |

Both maxima come at the end of long coasts with too few satellites (85-93 min) as the box cooled: heading
sigma near the 2 deg publishing limit, real drift 2.5 sigma. That is the coasting model under fast
temperature change (phase 2 tuning), not the aid; the aided run publishes more of those epochs.

## Files

| File | Change |
|---|---|
| `compass/config.py` | `aid_window_deg`, `aid_window_tilt_deg`, `aid_window_sigmas`, `aid_screen_sigmas`, `aid_confirm_s` |
| `compass/fusion/filter.py` | `predict_baseline(t)` |
| `compass/fusion/aid.py` | `Prediction`, `screen_dd`, `off_carried`, `window`, `outside`; `StackAid.predict`, `confirmed_t` |
| `compass/search.py` | `search(..., window=None)`, `window_mask` |
| `compass/track.py` | `Tracker.step(dd, pred=None)`: per-epoch slip check; `TrackResult.aid_mismatch` |
| `compass/solver.py` | the aided search, the veto, confirmation, flags `unconfirmed`, `confirmed`, `aid-disagree`, ... |
| `compass/fusion/fusion.py` | unconfirmed fixes not fed; `confirmed_t`; "aid-disagree" resets the heading |
| `compass/service/app.py` | unconfirmed fixes: no per-fix heading, no truth line |
| `tests/test_fusion_search_aid.py` | new |
| `tests/test_fusion_service.py`, `tests/test_fusion_dataset.py` | one test each |
| `docs/findings.md`, `docs/decisions.md` | results |

---

### Task 1: The prediction and double-difference screening

**Files:**
- Modify: `compass/config.py`, `compass/fusion/filter.py`, `compass/fusion/aid.py`, `compass/fusion/fusion.py`
- Test: `tests/test_fusion_search_aid.py` (new)

**Interfaces:**
- Produces: `AttitudeFilter.predict_baseline(t: float) -> (u_ned, sigma_az_rad, sigma_tilt_rad) | None`;
  `compass.fusion.aid.Prediction(b_enu, az_deg, tilt_deg, sig_az_deg, sig_tilt_deg, usable)`;
  `StackAid.predict(tow_ms) -> Prediction | None`, `StackAid.confirmed_t` (GPS s, set by the caller);
  `screen_dd(dd, pred, cfg) -> DDSet | None`; `off_carried(x, pred, cfg, lam) -> bool array | None`;
  `window(pred, cfg) -> (az, tilt, half_az, half_tilt)`; `outside(b_enu, pred, cfg) -> bool`;
  Config fields `aid_window_deg=3.0`, `aid_window_tilt_deg=6.0`, `aid_window_sigmas=3.0`, `aid_screen_sigmas=3.0`,
  `aid_confirm_s=60.0`;
  `Fusion.on_solution`: sets `stack_aid.confirmed_t` on each accepted fix, returns None for a solution flagged
  `unconfirmed` (never fed to the filter), resets the heading on `aid-disagree`; `Fusion.counts["aid_resets"]`,
  `["unconfirmed"]`. (The solver starts producing those flags in Task 3.)
- Note: the test file's helpers already import `compass.search.search` and `compass.track.Tracker`, which
  exist; the tests of this task use only the prediction and the screening.

- [ ] **Step 1: Write the failing tests**

```bash
cat > tests/test_fusion_search_aid.py <<'EOF'
"""Gyro-aided search (phase 4): the predicted window, double-difference screening, the per-epoch slip check,
confirmation by the unaided search, and the guards against a wrong prediction."""
import math
from dataclasses import replace

import numpy as np

from compass import geo
from compass.config import Config
from compass.epochs import form_dd
from compass.fusion import aid as gyro
from compass.fusion.fusion import Fusion
from compass.fusion.rot import baseline_body
from compass.search import Grid, search, surface
from compass.solver import Solution, Solver
from compass.track import Tracker
from tests import fusion_sim as fs, synth

BB = baseline_body("starboard")
YAW0 = 30.0                       # bow heading; the starboard baseline points to 120 deg
B_TRUE = np.array([math.sin(math.radians(120.0)), math.cos(math.radians(120.0)), 0.0])


def headed_fusion(error_deg=0.0, seconds=60):
    """A still boat and a Fusion whose filter took its heading from 4 fixes error_deg off the truth.
    Returns (fusion, times, rotations, IMU samples, index of the first sample after those fixes)."""
    t, R = fs.motion(seconds, yaw0=YAW0)
    S = fs.imu(t, R, noise=math.radians(0.01))
    fu = Fusion("starboard")
    k0, nxt, n = None, 5.0, 0
    for k, smp in enumerate(S):
        fu.filter.step(smp)
        if t[k] >= nxt - 1e-9 and n < 4:
            nxt += 1.0
            n += 1
            fu.on_solution(Solution(fs.tow_ms(t[k]), "TRACK", 0.0, 0.0, 0.2, 0.3,
                                    list(fs.fix(R[k], BB, seed=k, error_deg=error_deg)), 0.0, 10))
            if n == 4:
                k0 = k + 1
                break
    return fu, t, R, S, k0


def prediction(az=120.0, tilt=0.0, sig=0.3, usable=True):
    b = np.array([math.sin(math.radians(az)) * math.cos(math.radians(tilt)),
                  math.cos(math.radians(az)) * math.cos(math.radians(tilt)), math.sin(math.radians(tilt))])
    return gyro.Prediction(b, az, tilt, sig, sig, usable)


def dd_for(sky, extra=None, noise=0.01, seed=0, b=B_TRUE):
    base, rover, geom = synth.epochs(b * 0.893, sky, 100000, noise_cyc=noise, seed=seed, extra_cycles=extra)
    return form_dd(base, rover, geom, Config(), set())


# -- the prediction and the screening ------------------------------------------------------------------
def test_prediction_is_the_filters_baseline_and_expires():
    fu, t, R, S, k0 = headed_fusion()
    p = fu.stack_aid.predict(fs.tow_ms(t[k0 - 1]))
    assert p is not None and p.usable
    assert geo.angdiff(p.az_deg, 120.0) < 1.0 and abs(p.tilt_deg) < 1.0
    assert p.sig_az_deg < 1.0
    fu.stack_aid.confirmed_t -= 61.0                       # last confirmed fix over aid_max_s ago
    assert not fu.stack_aid.predict(fs.tow_ms(t[k0 - 1])).usable
    assert Fusion("starboard").stack_aid.predict(fs.tow_ms(1.0)) is None     # no heading, no prediction


def test_screening_drops_a_half_cycle_and_refuses_a_wrong_prediction():
    sky = synth.sky(6, seed=1)
    dd = dd_for(sky, extra={("G07", "1C"): 0.5})
    kept = gyro.screen_dd(dd, prediction(), Config())
    assert kept is not None and len(kept) < len(dd)
    assert ("G07", 1575.42e6) not in set(zip(kept.sat, kept.freq))      # the slipped L1 row
    assert gyro.screen_dd(dd, prediction(az=150.0), Config()) is None     # half pass by chance: refused
EOF
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_search_aid.py`
Expected: FAIL, `AttributeError: module 'compass.fusion.aid' has no attribute 'Prediction'` (and no `predict`).

- [ ] **Step 3: Implement**

```bash
git apply <<'EOF'
diff --git a/compass/config.py b/compass/config.py
index 8dc5c46..377d45c 100644
--- a/compass/config.py
+++ b/compass/config.py
@@ -32,6 +32,15 @@ class Config:
     xcheck_every: int = 10
     xcheck_ratio: float = 2.0
     xcheck_deg: float = 5.0
+    # gyro aid (compass.fusion.aid): used only when the solver is given an aid with a usable prediction
+    aid_window_deg: float = 3.0          # half-width floor of the aided search window in azimuth: wrong integer
+                                         # sets sit 4-5 deg from the truth on a 0.9 m baseline, and real fixes
+                                         # stay within 2.6 deg of a usable prediction
+    aid_window_tilt_deg: float = 6.0     # ... in tilt: GNSS tilt wanders (3 x the filter's 2 deg tilt floor)
+    aid_window_sigmas: float = 3.0       # ... else this many prediction sigmas
+    aid_screen_sigmas: float = 3.0       # double differences / carried integers off the prediction by more
+                                         # than this many combined sigmas (floor res_slip_cyc) are refused
+    aid_confirm_s: float = 60.0          # an aided fix the unaided search has not confirmed by then is dropped
     # mounting: None = report raw baseline azimuth/tilt (dataset convention)
     rover_side: str | None = None        # "port" | "starboard" | None
     heading_offset_deg: float = 0.0
diff --git a/compass/fusion/aid.py b/compass/fusion/aid.py
index f316802..edd53b0 100644
--- a/compass/fusion/aid.py
+++ b/compass/fusion/aid.py
@@ -1,19 +1,93 @@
-"""Gyro aid for the solver's search (phase 3): stacking and agreement while the boat turns and heels."""
+"""Gyro aid for the solver: stacking and agreement while the boat turns and heels (phase 3), and the
+filter's predicted baseline for the aided search window, double-difference screening and the per-epoch
+slip check (phase 4)."""
 import math
+from dataclasses import dataclass
 
 import numpy as np
 
+from compass import geo
+
 from .rot import enu_to_ned, ned_to_enu
 
 
+@dataclass
+class Prediction:
+    b_enu: np.ndarray       # unit baseline direction at the epoch, ENU
+    az_deg: float
+    tilt_deg: float
+    sig_az_deg: float
+    sig_tilt_deg: float
+    usable: bool            # within the aiding limits: may narrow the search and screen observations
+
+
+def _threshold(cfg, sig_deg, lam):
+    """Allowed |phase - predicted| in cycles, per double difference."""
+    sp = cfg.baseline_m * math.radians(sig_deg) / lam
+    return np.maximum(cfg.res_slip_cyc, cfg.aid_screen_sigmas * np.sqrt(cfg.sigma_phase_cyc ** 2 + sp ** 2))
+
+
+def screen_dd(dd, pred: Prediction, cfg):
+    """Drop double differences whose fractional phase disagrees with the prediction (Gao 2021, MAQC).
+    None when fewer than min_dd, or fewer than two thirds, agree: the prediction is not used then (with a
+    wrong prediction about half pass by chance, since the floor is half the 0.5-cycle range)."""
+    x = dd.phi - dd.u @ (pred.b_enu * cfg.baseline_m) / dd.lam
+    keep = np.abs(x - np.round(x)) <= _threshold(cfg, max(pred.sig_az_deg, pred.sig_tilt_deg), dd.lam)
+    n = int(keep.sum())
+    if n < cfg.min_dd or 3 * n < 2 * len(dd):
+        return None
+    return dd.subset(np.nonzero(keep)[0])
+
+
+def off_carried(x, pred: Prediction, cfg, lam):
+    """Which carried-integer residuals x (cycles, phase - N - predicted) are slips, or None when over a
+    third are off: then the prediction, not the satellites, is wrong."""
+    bad = np.abs(x) > _threshold(cfg, max(pred.sig_az_deg, pred.sig_tilt_deg), lam)
+    if 3 * int(bad.sum()) > len(x):
+        return None
+    return bad
+
+
+def window(pred: Prediction, cfg):
+    """(az, tilt, half-width az, half-width tilt), degrees, for compass.search.search."""
+    return (pred.az_deg, pred.tilt_deg,
+            max(cfg.aid_window_deg, cfg.aid_window_sigmas * pred.sig_az_deg),
+            max(cfg.aid_window_tilt_deg, cfg.aid_window_sigmas * pred.sig_tilt_deg))
+
+
+def outside(b_enu, pred: Prediction, cfg) -> bool:
+    az, tl, ha, ht = window(pred, cfg)
+    return geo.angdiff(geo.azimuth_deg(b_enu), az) > ha or abs(geo.tilt_deg(b_enu) - tl) > ht
+
+
 class StackAid:
-    """Maps candidate baselines at one epoch to another with the gyro. Uses only gyro rotation and the
-    filter's tilt, never its heading: each candidate's own azimuth sets the heading the rotation is
-    expressed in, so a wrong filter heading cannot steer the search."""
+    """The solver's aid. rotate() maps candidate baselines at one epoch to another with the gyro, using only
+    gyro rotation and the filter's tilt, never its heading: each candidate's own azimuth sets the heading
+    the rotation is expressed in, so a wrong filter heading cannot steer the stacking. predict() does use
+    the heading, and only fixes no prediction produced ("confirmed") reset its clock (aid_max_s)."""
 
-    def __init__(self, filt, bias_max=math.radians(0.1)):
+    def __init__(self, filt, bias_max=math.radians(0.1), aid_sigma_deg=1.0, aid_max_s=60.0):
         self.f = filt
         self.bias_max = bias_max
+        self.aid_sigma_deg = aid_sigma_deg
+        self.aid_max_s = aid_max_s
+        self.confirmed_t = None     # GPS s of the newest fix the filter took that no prediction produced
+
+    def predict(self, tow_ms):
+        """The filter's baseline at the epoch, or None without a heading. usable is False beyond
+        aid_sigma_deg, or aid_max_s after the last confirmed fix."""
+        if self.f.state != "heading" or self.f.t is None:
+            return None
+        t = self.f.abs_time(tow_ms)
+        p = self.f.predict_baseline(t)
+        if p is None:
+            return None
+        u, sa, st = p
+        b = ned_to_enu(u)
+        sa, st = math.degrees(sa), math.degrees(st)
+        usable = (sa <= self.aid_sigma_deg and self.confirmed_t is not None
+                  and t - self.confirmed_t <= self.aid_max_s)
+        return Prediction(b, geo.azimuth_deg(b), geo.tilt_deg(b), sa, st, usable)
 
     def ready(self) -> bool:
         return self.f.state != "off" and float(np.max(self.f.bias_sigma())) <= self.bias_max
diff --git a/compass/fusion/filter.py b/compass/fusion/filter.py
index 96389b9..8112369 100644
--- a/compass/fusion/filter.py
+++ b/compass/fusion/filter.py
@@ -335,6 +335,27 @@ class AttitudeFilter:
         """Yaw rate about the vertical, rad/s, positive turning to starboard."""
         return float((qmat(self.q) @ self.w)[2])
 
+    def predict_baseline(self, t):
+        """(u, sigma_az, sigma_tilt): the baseline direction (NED unit vector) at GPS time t, carried back
+        from the newest sample with the gyro, and its 1-sigma azimuth and tilt (rad). None unless the
+        filter has a heading and samples cover t."""
+        if self.state != "heading" or self.t is None:
+            return None
+        r = self.relative_world(min(t, self.t), self.t)
+        if r is None:
+            return None
+        M, u1 = r
+        R = qmat(self.q)
+        e1 = np.cross(DOWN, u1)
+        e1 /= np.linalg.norm(e1)
+        E = np.vstack([e1, np.cross(u1, e1)])
+        H = np.zeros((2, 8))
+        H[:, 0:3] = E @ (-R @ skew(self.b))
+        H[:, 7] = E @ (R @ self._db())
+        C = H @ self.P @ H.T
+        cos_t = max(math.hypot(u1[0], u1[1]), 1e-6)
+        return M @ u1, math.sqrt(max(C[0, 0], 0.0)) / cos_t, math.sqrt(max(C[1, 1], 0.0))
+
     def bias_sigma(self) -> np.ndarray:
         return np.sqrt(np.maximum(np.diag(self.P)[3:6], 0.0))
 
diff --git a/compass/fusion/fusion.py b/compass/fusion/fusion.py
index 40c7b73..01ea375 100644
--- a/compass/fusion/fusion.py
+++ b/compass/fusion/fusion.py
@@ -15,7 +15,8 @@ class Fusion:
         self.stack_aid = StackAid(self.filter)
         self.window = WindowCheck()
         self.coast_out = coast_out_sigma_deg
-        self.counts = {"fixes": 0, "accepted": 0, "gated": 0, "unusable": 0, "resets": 0}
+        self.counts = {"fixes": 0, "accepted": 0, "gated": 0, "unusable": 0, "resets": 0, "aid_resets": 0,
+                       "unconfirmed": 0}
 
     def feed_imu(self, data: bytes):
         for smp in self.imu.feed(data):
@@ -36,12 +37,21 @@ class Fusion:
             if why != "no-fix":
                 self.counts["unusable"] += 1
             return None
+        if "unconfirmed" in sol.flags:
+            # made with the filter's own prediction: feeding it back would let the window creep (lock-in)
+            self.counts["unconfirmed"] += 1
+            return None
         self.counts["fixes"] += 1
+        if "aid-disagree" in sol.flags and self.filter.state == "heading":
+            # a strong unaided fix outside the gyro's window: doubt the heading rather than refuse the fix
+            self.filter.reset_heading()
+            self.counts["aid_resets"] += 1
         r = self.filter.update_fix(sol.tow_ms, sol.baseline_enu, math.radians(sol.sigma_heading_deg),
                                    math.radians(sol.sigma_roll_deg if sol.sigma_roll_deg is not None
                                                 else sol.sigma_heading_deg))
         if r.accepted:
             self.counts["accepted"] += 1
+            self.stack_aid.confirmed_t = self.filter.last_fix_t
             if self.window.add(r.nis):
                 self.filter.reset_heading()
                 self.counts["resets"] += 1
@@ -71,4 +81,4 @@ class Fusion:
         bias = " ".join(f"{math.degrees(x):.3f}" for x in f.bg)
         return (f"fusion {f.state}{head}  gyro bias {bias} deg/s  "
                 f"fixes {c['fixes']} accepted {c['accepted']} gated {c['gated']} unusable {c['unusable']} "
-                f"resets {c['resets']}  imu dropped {self.imu.dropped_pico_time + self.imu.dropped_no_config}")
+                f"resets {c['resets']} aid resets {c['aid_resets']} unconfirmed {c['unconfirmed']}  imu dropped {self.imu.dropped_pico_time + self.imu.dropped_no_config}")
EOF
```

- [ ] **Step 4: Run the tests**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_search_aid.py` then `.venv/bin/python -m pytest -q -p no:asyncio`
Expected: 2 passed; then the whole suite passes.

- [ ] **Step 5: Commit**

```bash
git add compass/config.py compass/fusion/filter.py compass/fusion/aid.py compass/fusion/fusion.py tests/test_fusion_search_aid.py
git commit -m "Fusion: predicted baseline, double-difference screening, and no feedback of unconfirmed fixes

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

### Task 2: The search window and the per-epoch slip check

**Files:**
- Modify: `compass/search.py`, `compass/track.py`
- Test: `tests/test_fusion_search_aid.py`

**Interfaces:**
- Consumes: `window`, `off_carried`, `Prediction` (Task 1).
- Produces: `search(stack, cfg, grid, window=None) -> SearchResult` (reason `"window"` when no candidate is
  inside); `Tracker.step(dd, pred=None) -> TrackResult` with `aid_mismatch: bool`.

- [ ] **Step 1: Write the failing tests**

```bash
cat >> tests/test_fusion_search_aid.py <<'EOF'


# -- the search window and the per-epoch slip check -------------------------------------------------
def test_window_restricts_the_search():
    cfg, grid = Config(), Grid(Config())
    dd = dd_for(synth.sky(6, seed=1))
    stack = [(dd, surface(dd, grid))]
    inside = search(stack, cfg, grid, gyro.window(prediction(), cfg))
    assert inside.accepted and geo.angdiff(geo.azimuth_deg(inside.fit.b), 120.0) < 1.0
    away = search(stack, cfg, grid, gyro.window(prediction(az=150.0), cfg))
    assert not away.accepted


def tracking(extra, pred):
    sky = synth.sky(6, seed=1)
    cfg = Config()
    tr = Tracker(cfg)
    dd0 = dd_for(sky)
    tr.init(dd0, np.round(dd0.phi - dd0.u @ (B_TRUE * 0.893) / dd0.lam).astype(int))
    tr.b = B_TRUE * 0.893
    return tr.step(dd_for(sky, extra=extra, seed=1), pred)


def test_slip_check_catches_a_half_cycle_slip():
    res = tracking({("G07", "1C"): 0.5}, prediction())
    assert res.ok and "G07" in res.slipped and not res.aid_mismatch


def test_slip_check_ignores_a_wrong_prediction():
    res = tracking(None, prediction(az=150.0))
    assert res.ok and res.aid_mismatch and not res.slipped
EOF
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_search_aid.py`
Expected: 3 FAIL: `search() takes 3 positional arguments but 4 were given`, `Tracker.step() takes 2 positional
arguments but 3 were given`.

- [ ] **Step 3: Implement**

```bash
git apply <<'EOF'
diff --git a/compass/search.py b/compass/search.py
index 257ab7b..31d8d9a 100644
--- a/compass/search.py
+++ b/compass/search.py
@@ -66,18 +66,33 @@ def _angle(a, b):
     return math.degrees(math.acos(max(-1.0, min(1.0, c))))
 
 
-def search(stack, cfg, grid) -> SearchResult:
+def window_mask(grid, window) -> np.ndarray:
+    """Candidates within (az, tilt, half-width az, half-width tilt), degrees."""
+    az, tl, ha, ht = window
+    da = np.abs((grid.az - az + 180.0) % 360.0 - 180.0) <= ha
+    return np.outer(da, np.abs(grid.tilt - tl) <= ht).ravel()
+
+
+def search(stack, cfg, grid, window=None) -> SearchResult:
+    """window: optional (az, tilt, half-width az, half-width tilt) in degrees; only candidates inside it
+    are considered, and the ratio test is among them."""
     dd = stack[-1][0]
     systems = sorted(set(dd.sys))
     if len(dd) < cfg.min_dd:
         return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["count"])
     surfs = [s for _, s in stack]
+    if window is not None:
+        m = window_mask(grid, window)
+        surfs = [np.where(m, s, np.inf) for s in surfs]
     if len(surfs) > 1:
         bests = [grid.az[np.unravel_index(int(np.argmin(s)), grid.shape)[0]] for s in surfs]
         if geo.circ_spread(bests) > cfg.stack_spread_deg:
             surfs = surfs[-1:]
     s = np.sqrt(np.mean(surfs, axis=0)).reshape(grid.shape)
     mins = minima(s)
+    mins = mins[np.isfinite(s[mins[:, 0], mins[:, 1]])]
+    if len(mins) == 0:
+        return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["window"])
     i1 = tuple(mins[0])
     b1 = grid.B[np.ravel_multi_index(i1, grid.shape)]
     s1, s2 = float(s[i1]), None
diff --git a/compass/track.py b/compass/track.py
index 44f9789..ea863d5 100644
--- a/compass/track.py
+++ b/compass/track.py
@@ -3,6 +3,7 @@ from dataclasses import dataclass, field
 
 import numpy as np
 
+from compass.fusion.aid import off_carried
 from compass.lsq import Fit, solve_baseline
 from compass.rtcm import L5_HZ
 from compass.validate import check
@@ -17,6 +18,7 @@ class TrackResult:
     slipped: list = field(default_factory=list)
     refixed: list = field(default_factory=list)
     reason: str = ""
+    aid_mismatch: bool = False      # most carried integers disagreed with the prediction: it was ignored
 
 
 class Tracker:
@@ -89,13 +91,31 @@ class Tracker:
                               c.sigma_phase_cyc, c.sigma_len_m, b0=self.b)
 
     # -- main --------------------------------------------------------------
-    def step(self, dd) -> TrackResult:
+    def _pred_check(self, dd, pred, slipped) -> bool:
+        """Per-epoch slip check against the gyro's predicted baseline (covers GLONASS and half cycles).
+        Returns True when the prediction disagreed with most integers and was ignored."""
+        rows = [k for k in range(len(dd)) if self._known(dd, k)]
+        if not rows:
+            return False
+        b = pred.b_enu * self.cfg.baseline_m
+        x = np.array([dd.phi[k] - self._N(dd, k) - dd.u[k] @ b / dd.lam[k] for k in rows])
+        bad = off_carried(x, pred, self.cfg, dd.lam[rows])
+        if bad is None:
+            return True
+        for k, is_bad in zip(rows, bad):
+            if is_bad:
+                self._drop(dd, k, slipped)
+        return False
+
+    def step(self, dd, pred=None) -> TrackResult:
+        """pred: optional usable compass.fusion.aid.Prediction for the per-epoch slip check."""
         c = self.cfg
         slipped: list = []
         for k in np.nonzero(dd.slip)[0]:
             self._drop(dd, int(k), slipped)
         self._gf_check(dd, slipped)
         dd = self._rebase(dd)
+        mismatch = self._pred_check(dd, pred, slipped) if pred is not None else False
         rows = [k for k in range(len(dd)) if self._known(dd, k)]
         fit = None
         while len(rows) >= c.hold_min_sats:
@@ -106,7 +126,7 @@ class Tracker:
             self._drop(dd, rows.pop(w), slipped)
             fit = None
         if fit is None:
-            return TrackResult(False, n_used=len(rows), slipped=slipped, reason="few")
+            return TrackResult(False, n_used=len(rows), slipped=slipped, reason="few", aid_mismatch=mismatch)
         refixed = []
         for k in range(len(dd)):
             g = self._g(dd, k)
@@ -123,4 +143,4 @@ class Tracker:
         self.b = fit.b
         systems = sorted({dd.sys[k] for k in rows})
         fails = check(fit, systems, c, c.hold_min_sats)
-        return TrackResult(not fails, fit, len(rows), systems, slipped, refixed, ",".join(fails))
+        return TrackResult(not fails, fit, len(rows), systems, slipped, refixed, ",".join(fails), mismatch)
EOF
```

- [ ] **Step 4: Run the tests**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_search_aid.py` then `.venv/bin/python -m pytest -q -p no:asyncio`
Expected: 5 passed; then the whole suite passes.

- [ ] **Step 5: Commit**

```bash
git add compass/search.py compass/track.py tests/test_fusion_search_aid.py
git commit -m "Search window and per-epoch slip check against the gyro prediction

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

### Task 3: The aided solver, confirmation, and the fusion and service glue

**Files:**
- Modify: `compass/solver.py`, `compass/service/app.py`
- Test: `tests/test_fusion_search_aid.py`, `tests/test_fusion_service.py`

**Interfaces:**
- Consumes: Tasks 1-2.
- Produces: solver flags `fixed` + `unconfirmed` (an aided acquisition), `unconfirmed` (each epoch until
  confirmed), `confirmed`, `confirm-disagree`, `unconfirmed-timeout`, `aid-disagree` (strong unaided fix
  outside the window), `gyro` (weak unaided solution vetoed), `aided`, `aid-mismatch`; `Solver.unconfirmed_since`.

- [ ] **Step 1: Write the failing tests**

```bash
cat >> tests/test_fusion_search_aid.py <<'EOF'


# -- the solver with the aid -----------------------------------------------------------------------
def run_solver(fu, t, R, S, k0, sky, noise, cfg=Config(rover_side="starboard"), use_aid=True, seconds=None):
    sv = Solver(cfg)
    sols, nxt = [], t[k0]
    for k in range(k0, len(t) if seconds is None else k0 + int(seconds * fs.RATE)):
        fu.filter.step(S[k])
        if t[k] >= nxt - 1e-9:
            nxt += 1.0
            base, rover, geom = fs.epochs(R[k], BB, t[k], sky, noise_cyc=noise, seed=k)
            sol = sv.step(base, rover, geom, aid=fu.aid if use_aid else None)
            fu.on_solution(sol)
            sols.append(sol)
    return sols


WEAK = dict(sky=synth.sky(2, seed=3), noise=0.03)      # two satellites per system: unaided never acquires


def test_weak_sky_is_acquired_only_with_the_aid_and_never_fed_back():
    fu, t, R, S, k0 = headed_fusion()
    assert not any(s.state == "TRACK" for s in run_solver(fu, t, R, S, k0, use_aid=False, **WEAK))
    fu, t, R, S, k0 = headed_fusion()
    before = fu.counts["fixes"]
    sols = run_solver(fu, t, R, S, k0, **WEAK)
    fixed = [s for s in sols if "fixed" in s.flags]
    assert fixed and "unconfirmed" in fixed[0].flags
    assert geo.angdiff(fixed[0].heading_deg, YAW0) < 2.0
    assert fu.counts["unconfirmed"] >= 1
    assert fu.counts["fixes"] == before                 # unconfirmed fixes never reach the filter


def test_unconfirmed_track_times_out():
    fu, t, R, S, k0 = headed_fusion()
    sols = run_solver(fu, t, R, S, k0, cfg=Config(rover_side="starboard", aid_confirm_s=0.5), **WEAK)
    assert any("unconfirmed-timeout" in s.flags for s in sols)


def test_wrong_prior_is_recovered_by_the_unaided_search():
    fu, t, R, S, k0 = headed_fusion(error_deg=20.0)
    assert geo.angdiff(fu.filter.baseline_azimuth_deg(), 140.0) < 1.0
    sols = run_solver(fu, t, R, S, k0, synth.sky(6, seed=1), 0.01, seconds=30)
    assert any("aid-disagree" in s.flags for s in sols)
    assert fu.counts["aid_resets"] >= 1
    assert geo.angdiff(fu.filter.baseline_azimuth_deg(), 120.0) < 2.0


def test_no_aid_means_no_change():
    fu, t, R, S, k0 = headed_fusion()
    sky = synth.sky(6, seed=1)
    a = run_solver(fu, t, R, S, k0, sky, 0.01, use_aid=False, seconds=15)
    fu, t, R, S, k0 = headed_fusion()
    b = run_solver(Fusion("starboard"), t, R, S, k0, sky, 0.01, seconds=15)     # no heading: no prediction
    assert [(s.state, s.heading_deg, s.flags) for s in a] == [(s.state, s.heading_deg, s.flags) for s in b]
EOF
```

```bash
git apply <<'EOF'
diff --git a/tests/test_fusion_service.py b/tests/test_fusion_service.py
index 0d92605..809e820 100644
--- a/tests/test_fusion_service.py
+++ b/tests/test_fusion_service.py
@@ -92,3 +92,19 @@ def test_a_fix_the_gyro_rejected_is_never_published(tmp_path):
     assert svc.fusion.counts["gated"] == 1
     assert [round(h) for h in headings(sent)] == [100, 100, 100]
     assert len(truths) == 3                                 # nor does it train the relay's compass
+
+
+def test_an_unconfirmed_fix_is_never_published_or_sent_as_truth(tmp_path):
+    svc, sent = make(tmp_path, coast_out_sigma_deg=0.01)    # never a fused heading: per-fix fallback only
+    t, R = fs.motion(12, yaw0=100.0)
+    svc.fusion.feed_imu(frames_for(fs.imu(t, R, noise=math.radians(0.003))))
+    k = len(t) - 105
+    aided = Solution(fs.tow_ms(t[k]), "TRACK", 100.0, 0.0, 0.2, 0.3, list(fs.fix(R[k], BB, 0.0)), 0.0,
+                     flags=["fixed", "unconfirmed"])
+    svc.var.deg = 7.9
+    truths = []
+    svc.truth.send = truths.append
+    svc.solver.step = lambda base, rover, aid=None, s=aided: s
+    svc.on_epoch(None, None)
+    assert headings(sent) == [] and truths == []
+    assert svc.fusion.counts["unconfirmed"] == 1 and svc.fusion.counts["fixes"] == 0
EOF
```

- [ ] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_search_aid.py tests/test_fusion_service.py`
Expected: 4 FAIL: the weak sky is not acquired with the aid, no `unconfirmed-timeout`, no `aid-disagree`, and the
unconfirmed fix is published (`[99.99...] == []`). `test_no_aid_means_no_change` passes already.

- [ ] **Step 3: Implement**

```bash
git apply <<'EOF'
diff --git a/compass/service/app.py b/compass/service/app.py
index 867872b..cd8a7e3 100644
--- a/compass/service/app.py
+++ b/compass/service/app.py
@@ -68,6 +68,8 @@ class Service:
         sol = self.solver.step(base, rover, aid=self.fusion.aid if self.fusion is not None else None)
         fr = self.fusion.on_solution(sol) if self.fusion is not None else None
         gated = fr is not None and not fr.accepted and fr.reason == "gate"     # disagrees with the gyro
+        # an aided fix the unaided search has not confirmed yet: made with the gyro's own prediction
+        held = gated or "unconfirmed" in sol.flags
         prev = self.last.state if self.last is not None else None
         self.last = sol
         self.recent.append(sol.state)
@@ -76,10 +78,10 @@ class Service:
         if self.var.update(self.solver.llh, datetime.datetime.now(datetime.timezone.utc)):
             log.info("magnetic variation %.2f deg", self.var.deg)
             self.sk.broadcast(signalk.magnetic_variation(self.var.deg))
-        if sol.state == "TRACK" and sol.heading_deg is not None and self.fused() is None and not gated:
+        if sol.state == "TRACK" and sol.heading_deg is not None and self.fused() is None and not held:
             self.sk.broadcast(signalk.heading_true(sol.heading_deg))      # no fused heading: as before
         line = truth.truth_line(sol, self.var.deg, self.cfg.truth_max_sigma_deg)
-        if line is not None and not gated:
+        if line is not None and not held:
             self.truth.send(line)
         self.rec.solution(sol)
 
diff --git a/compass/solver.py b/compass/solver.py
index 3cc08f1..e60b433 100644
--- a/compass/solver.py
+++ b/compass/solver.py
@@ -8,6 +8,7 @@ import numpy as np
 from compass import geo
 from compass.config import Config
 from compass.epochs import LockMonitor, form_dd
+from compass.fusion import aid as gyro
 from compass.orbits import EphStore, geometry
 from compass.rtcm import WEEK_MS
 from compass.search import Grid, search, surface, surface_b
@@ -70,6 +71,7 @@ class Solver:
         self.fail = 0
         self.hold_since = None
         self.n_track = 0
+        self.unconfirmed_since = None   # tow_ms an aided fix began; None once the unaided search agrees
 
     def reset(self):
         """Forget integers and lock history, e.g. after a gap in the data."""
@@ -92,9 +94,10 @@ class Solver:
                 return Solution(t, self.state, flags=["no-position"])
             geom = geometry(self.store, set(base.sats) & set(rover.sats), t, self.llh)
         dd = form_dd(base, rover, geom, self.cfg, slipped)
+        pred = aid.predict(t) if aid is not None and hasattr(aid, "predict") else None
         if self.state in ("TRACK", "HOLD"):
-            return self._track(dd, t)
-        return self._search(dd, t, aid)
+            return self._track(dd, t, aid, pred)
+        return self._search(dd, t, aid, pred)
 
     def _stacked(self, dd, t, aid):
         """The stack, with older epochs' surfaces re-evaluated on gyro-rotated candidates."""
@@ -115,7 +118,7 @@ class Solver:
         if aid is not None:
             b_now = self.agree[-1][1]
             az = [geo.azimuth_deg(b_now)]
-            for tk, bk in self.agree[:-1]:
+            for tk, bk, _ in self.agree[:-1]:
                 m = aid.rotate(tk, t, b_now[None, :])
                 if m is None:
                     break
@@ -123,35 +126,77 @@ class Solver:
                 az.append((geo.azimuth_deg(b_now) + geo.azimuth_deg(bk) - geo.azimuth_deg(m[0])) % 360.0)
             else:
                 return geo.circ_spread(az) <= c.agree_deg
-        return geo.circ_spread([geo.azimuth_deg(b) for _, b in self.agree]) <= c.agree_deg
+        return geo.circ_spread([geo.azimuth_deg(b) for _, b, _ in self.agree]) <= c.agree_deg
 
-    def _search(self, dd, t, aid=None):
+    def _search(self, dd, t, aid=None, pred=None):
+        """The unaided (full-sphere) search first; with a prediction, a weak unaided solution the gyro
+        disagrees with is refused, and with a usable prediction the windowed search is tried next."""
         c = self.cfg
         if len(dd) == 0:
             self.agree.clear()
             return Solution(t, "SEARCH", flags=["no-dd"])
         self.stack.append((dd, surface(dd, self.grid)))
-        sr = search(self._stacked(dd, t, aid), c, self.grid)
+        stacked = self._stacked(dd, t, aid)
+        sr = search(stacked, c, self.grid)
+        aided = False
+        if (pred is not None and pred.usable and sr.accepted and sr.ratio < c.xcheck_ratio
+                and gyro.outside(sr.fit.b, pred, c)):
+            sr.accepted = False
+            sr.reasons.append("gyro")
+        if pred is not None and pred.usable and not sr.accepted:
+            dds = gyro.screen_dd(dd, pred, c)
+            if dds is not None:
+                win = search(stacked[:-1] + [(dds, surface(dds, self.grid))], c, self.grid,
+                             gyro.window(pred, c))
+                if win.accepted and not gyro.outside(win.fit.b, pred, c):   # the fit can leave the window
+                    sr, dd, aided = win, dds, True
         if not sr.accepted:
             self.agree.clear()
             return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems,
                             ratio=sr.ratio, flags=list(sr.reasons))
-        self.agree = (self.agree + [(t, sr.fit.b)])[-c.agree_n:]
+        self.agree = (self.agree + [(t, sr.fit.b, aided)])[-c.agree_n:]
         if len(self.agree) == c.agree_n and self._agreeing(t, aid):
             self.tracker.init(dd, sr.N)
             self.tracker.b = sr.fit.b
             self.state, self.n_track = "TRACK", 0
-            return self._out(t, "TRACK", sr.fit, sr.n_dd, sr.systems, sr.ratio, ["fixed"])
+            flags = ["fixed"]
+            if any(a for *_, a in self.agree):
+                self.unconfirmed_since = t
+                flags.append("unconfirmed")
+            elif pred is not None and sr.ratio >= c.xcheck_ratio and gyro.outside(sr.fit.b, pred, c):
+                flags.append("aid-disagree")      # a strong unaided fix the filter's heading disagrees with
+            return self._out(t, "TRACK", sr.fit, sr.n_dd, sr.systems, sr.ratio, flags)
         return Solution(t, "SEARCH", n_dd=sr.n_dd, systems=sr.systems, ratio=sr.ratio,
-                        flags=["agreeing"])
+                        flags=["agreeing"] + (["aided"] if aided else []))
 
-    def _track(self, dd, t):
+    def _confirm(self, dd, t, aid, fit):
+        """An aided track: the unaided search confirms it, contradicts it, or times out. Returns the flag."""
         c = self.cfg
-        tr = self.tracker.step(dd)
+        self.stack.append((dd, surface(dd, self.grid)))
+        sr = search(self._stacked(dd, t, aid), c, self.grid)
+        if sr.accepted:
+            if geo.angdiff(geo.azimuth_deg(sr.fit.b), geo.azimuth_deg(fit.b)) <= c.agree_deg:
+                self.unconfirmed_since = None
+                return "confirmed"
+            return "confirm-disagree"
+        if (t - self.unconfirmed_since) % WEEK_MS > c.aid_confirm_s * 1000:
+            return "unconfirmed-timeout"
+        return "unconfirmed"
+
+    def _track(self, dd, t, aid=None, pred=None):
+        c = self.cfg
+        tr = self.tracker.step(dd, pred if pred is not None and pred.usable else None)
         if tr.ok:
             self.state, self.fail, self.hold_since = "TRACK", 0, None
             self.n_track += 1
-            if self.n_track % c.xcheck_every == 0:
+            extra = ["aid-mismatch"] if tr.aid_mismatch else []
+            if self.unconfirmed_since is not None:
+                how = self._confirm(dd, t, aid, tr.fit)
+                if how in ("confirm-disagree", "unconfirmed-timeout"):
+                    self._to_search()
+                    return Solution(t, "SEARCH", flags=[how])
+                extra.append(how)
+            elif self.n_track % c.xcheck_every == 0:
                 sr = search([(dd, surface(dd, self.grid))], c, self.grid)
                 if (sr.accepted and sr.ratio >= c.xcheck_ratio and
                         geo.angdiff(geo.azimuth_deg(sr.fit.b), geo.azimuth_deg(tr.fit.b)) > c.xcheck_deg):
@@ -159,7 +204,7 @@ class Solver:
                     return Solution(t, "SEARCH", flags=["xcheck-disagree"])
             flags = (["refixed:" + ",".join(tr.refixed)] if tr.refixed else []) + \
                     (["slipped:" + ",".join(tr.slipped)] if tr.slipped else [])
-            return self._out(t, "TRACK", tr.fit, tr.n_used, tr.systems, flags=flags)
+            return self._out(t, "TRACK", tr.fit, tr.n_used, tr.systems, flags=flags + extra)
         if tr.reason == "few":
             self.state = "HOLD"
             if self.hold_since is None:
EOF
```

- [ ] **Step 4: Run the tests**

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_search_aid.py tests/test_fusion_service.py` then `.venv/bin/python -m pytest -q -p no:asyncio`
Expected: 9 and 6 passed; then the whole suite passes (the static dataset tests run the solver unaided and
are unchanged).

- [ ] **Step 5: Commit**

```bash
git add compass/solver.py compass/service/app.py tests/test_fusion_search_aid.py tests/test_fusion_service.py
git commit -m "Solver: gyro-aided search with a veto and independent confirmation; unconfirmed fixes are never fed back

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```

### Task 4: The real false-fix regression, the snow-bank check and the docs

**Files:**
- Test: `tests/test_fusion_dataset.py`
- Modify: `docs/findings.md`, `docs/decisions.md`

- [ ] **Step 1: Add the regression test** (it passes now; before Task 3 it fails: the false fix is tracked)

```bash
git apply <<'EOF'
diff --git a/tests/test_fusion_dataset.py b/tests/test_fusion_dataset.py
index 29b18af..b7d972b 100644
--- a/tests/test_fusion_dataset.py
+++ b/tests/test_fusion_dataset.py
@@ -47,3 +47,31 @@ def test_false_fix_does_not_reach_the_fused_heading():
     assert len(false) >= 20 and not any(a for *_, a in false)          # 17:19:20 UTC onwards
     assert len(true) >= 80 and all(a for *_, a in true[2:])          # the first two wait for agreement
     assert fu.counts["resets"] == 0
+
+
+@pytest.mark.skipif(not OUT12.exists(), reason="recordings are not in the public repo")
+def test_aided_search_vetoes_the_false_fix():
+    """With the gyro aid the false fix at 23 deg is refused before it is ever tracked (the filter already
+    has a heading), true fixes are not lost, and nothing false reaches the filter. The simulated gyro's
+    seed matters on this marginal recording: with seed 1 the false fix comes before the filter's first
+    heading, and no prior can veto it then (docs/findings.md)."""
+    cfg = Config(ratio_min=1.3, elev_mask_deg=15, rover_side="starboard")
+    store = EphStore()
+    sv, fu = Solver(cfg, store), Fusion("starboard")
+    rng = np.random.default_rng(3)
+    t_imu, true, false, fed_false, vetoed = None, 0, 0, 0, 0
+    for base, rover in io.replay(OUT12, store):
+        t_ep = WEEK0 + base.tow_ms / 1000.0
+        start = t_ep - 1.0 if t_imu is None else t_imu
+        for ts in np.arange(start + 1 / 105.7, t_ep + 0.3, 1 / 105.7):
+            fu.filter.step(Sample(ts, rng.normal(0, 0.003, 3), np.array([0, 0, -G0]) + rng.normal(0, 0.02, 3)))
+            t_imu = ts
+        sol = sv.step(base, rover, aid=fu.aid)
+        r = fu.on_solution(sol)
+        vetoed += "gyro" in sol.flags
+        if sol.state == "TRACK" and sol.baseline_enu:
+            ok = geo.angdiff(geo.azimuth_deg(sol.baseline_enu), 351.0) < 5.0
+            true, false = true + ok, false + (not ok)
+            fed_false += (not ok) and r is not None and r.accepted
+    assert vetoed >= 1 and false == 0 and fed_false == 0
+    assert true >= 86                                   # the unaided solver's count on this set
EOF
```

Run: `.venv/bin/python -m pytest -q -p no:asyncio tests/test_fusion_dataset.py`
Expected: 2 passed (skipped without `data/`).

- [ ] **Step 2: Re-run the snow-bank comparison** (local only, nothing committed from it)

Replay `data/outdoor/2026-12-11_snowbank-imu_2h` through the solver twice, with and without `aid=fu.aid`,
feeding the recorded IMU (decoded with `compass.fusion.imu_stream.ImuStream` from `imu.bin`) up to 0.3 s
past each epoch, and score against the truth segments in its `meta.json` (49.5 deg to 23.5 min, 54.8 deg from
24.5 min). Expected: no false fix reaches the filter in either run, more true fixes with the aid, published
error median about 0.5 deg. If any false fix reaches the filter with the aid, stop and investigate before
going on.

- [ ] **Step 3: Write the results into the docs**

Append to `docs/findings.md` a section "Gyro-aided search (phase 4, 2026-12-11)" with: the two tables from
"Evidence" above (updated with Step 2's numbers), the lock-in finding (deviation 1), wrong integer sets 4-5 deg
from the truth (deviation 2), the half-pass-by-chance screening finding (deviation 6), and the remaining gap:
a false fix that arrives before the filter has any heading cannot be vetoed (seed 1). In `docs/decisions.md`
change sub-project 5's status to "phases 1-4 done; phase 5 (outdoor validation) needs the Q50 antennas".

- [ ] **Step 4: Run everything and commit**

Run: `.venv/bin/python -m pytest -q -p no:asyncio` and `scripts/test_firmware.sh`
Expected: all pass.

```bash
git add tests/test_fusion_dataset.py docs/findings.md docs/decisions.md
git commit -m "Aided search: real false-fix regression and results

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01AgQoQt7D6TJ7hkD2gEFngo"
```
