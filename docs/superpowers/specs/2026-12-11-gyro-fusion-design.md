# Gyro fusion (sub-project 5): design

Fuse the relay's raw IMU stream with the GNSS baseline solutions on the Pi. Goals, in order of value:

1. **Acquire and keep integers while the boat moves**: the solver's SEARCH assumes still antennas today, and
   at sea that is the main obstacle (outdoor static set: TRACK in 28 of 727 epochs).
2. **Correct bow heading for pitch and heel**: the reported heading is the rod azimuth ± 90°, which is wrong
   when the boat pitches and heels at once (about 1.8° at 5° pitch and 20° heel, oscillating with the waves).
3. **Fast, steady heading**: `headingTrue` at 10 Hz, gyro rate of turn, coasting through short GNSS gaps.
4. **Safer fixes**: reject GNSS fixes and double differences that disagree with the gyro, catch false fixes,
   and never let the gyro lock in a wrong answer.

Literature and the independent review behind this design: `docs/research.md`, section "Gyro / GNSS-attitude
fusion". Architecture after Eling et al. 2013 (gyro-aided ambiguity-function search), with screening from
Zhu et al. 2019, double-difference screening from Gao et al. 2021 (MAQC), and false-fix handling after Yoder &
Humphreys 2022.

## Decisions

| Topic | Decision |
|---|---|
| Coupling | Loose coupling on top of the existing solver (AFM search + integer-carrying tracker), plus gyro aiding of that solver. Not a tightly coupled filter: our double-difference code is too noisy (2–4 m) for Gao's float solutions, and Yoder's gains rely on car motion constraints that a boat breaks |
| Filter | Error-state (multiplicative) EKF. Nominal state: attitude quaternion (body → ENU), gyro bias (3), z-axis gyro scale factor (1). Error state: 7 (δθ 3, δb 3, δs 1). Not a UKF: the EKF only fails beyond about 8° of 1σ yaw uncertainty (Yoder Fig. 4), and that never happens while converged |
| GNSS measurement | The fix's baseline **direction** in ENU (2 degrees of freedom: heading and heel), with the fix's own covariance. One baseline cannot observe rotation about itself, so **pitch comes from the IMU only** |
| Accelerometer | Weak, low-passed gravity measurement for pitch and roll, with the centripetal term (speed over ground × yaw rate) removed, and down-weighted when the acceleration magnitude is off 1 g. Never used to seed the search's tilt at sea: wave accelerations make it several degrees wrong |
| Magnetometer | Not used by the fusion. Truth lines to the relay are sent only for fixes the independent search has confirmed, so a false fix cannot train the backup compass |
| Bow heading | Taken from the filter's attitude (body x axis), so it includes pitch and heel correctly. Without IMU data, the service falls back to today's rod azimuth ± 90° |
| Aiding guard | An independent full-sphere search that the filter cannot influence keeps running (the existing cross-check, extended). It can override an aided fix; a disagreement resets the aided path |
| Coasting | Two limits from the filter's own uncertainty: publish heading while 1σ < `coast_out_sigma_deg` (default 2°); use the prediction for aiding only while 1σ < `aid_sigma_deg` (default 1°) and for at most `aid_max_s` (default 60 s) after the last confirmed fix. Defaults are replaced from the gyro noise measurement |
| Timing | Every fix is applied at its epoch's GPS time, by keeping about 3 s of IMU samples and re-propagating. IMU timestamps come from the relay's PPS-disciplined clock; the real sample rate (about 105.7 Hz) is used, not the nominal 104 |
| Frames | Body: x forward, y starboard, z down. Chip → body from the relay's CONFIG frame (`orient` and level trim). Baseline in body: starboard rover → +y, port rover → −y, rotated by boresight angles (yaw offset = existing `heading_offset_deg`, plus a tilt offset) |
| Language / place | Python on the Pi, in the existing service process. New package `compass/fusion/` |

## Components

`compass/fusion/` (new):

| File | Responsibility |
|---|---|
| `imu_stream.py` | Decode relay frames (`compass.imu.frames`), apply chip → body rotation and scales from CONFIG, keep a time-indexed buffer of about 3 s of inertial samples, and track temperature from PRESSURE frames |
| `filter.py` | The error-state EKF: `propagate(sample)`, `update_baseline(t, b_enu, cov)`, `update_gravity(t, acc)`, rewind and re-propagate for late fixes, `predict(t)` → attitude + covariance, `heading()`, `rate_of_turn()`, `delta_rotation(t0, t1)` (gyro-only relative rotation, no absolute state) |
| `screen.py` | Fix gates before a fix reaches the filter: baseline-length error, residual RMS, n_dd and systems minimums (already in the solver's validation), plus a 2-degree-of-freedom χ² innovation gate and a windowed consistency check (normalised innovation squared over the last 10 fixes). A failed window resets the filter's attitude uncertainty and the aided path |
| `aid.py` | The solver aiding (phase 3–4): rotation of stacked search surfaces, the predicted search window, predicted double-difference screening (MAQC), per-epoch slip check |
| `allan.py` | Allan deviation and temperature analysis for the gyro noise recording |
| `sim.py` | Simulator: boat motion (yaw turns, heel, pitch and heave from waves), IMU samples with bias, bias drift with temperature, scale-factor error, noise, timing offset and boresight error, plus matching double differences from real satellite geometry, cycle slips and injected false fixes |

Solver changes (`compass/solver.py`, `search.py`, `track.py`):
- `Solver.step(base, rover, geom=None, aid=None)`. `aid` is optional; with `aid=None` behaviour is unchanged.
- `aid.delta_rotation(t_k, t_now)` rotates each stacked epoch's candidate baselines before summing, so
  stacking works while turning and heeling (phase 2). It uses gyro integration only, so it cannot carry a
  wrong absolute attitude into the search.
- With a valid prediction: the search window is limited to the prediction ± max(3σ, 5°) in heading, and
  heel ± max(3σ, 5°), always at least 10° wide (Eling used 10°). The short list keeps candidates within 90% of
  the best (Eling) before the existing ratio test.
- Predicted double-difference screening: reject a double difference whose phase disagrees with the predicted
  baseline by more than `3·sqrt(σ_φ² + σ_pred²)` cycles (Gao eq. 21–22). Only while the prediction is within
  `aid_max_s`.
- Per-epoch slip check in TRACK: round each satellite's integer against the predicted baseline and compare it
  with the carried one; a mismatch is a slip (covers GLONASS, which has no geometry-free check). At 1σ 0.3°
  over 0.893 m the prediction error is about 0.025 cycles.
- Independent check: the unaided full search runs every `xcheck_every` epochs (as now) **and** on every aided
  acquisition before its result is confirmed. An aided fix is "confirmed" only when the unaided search agrees;
  only confirmed fixes send truth lines.

Service (`compass/service/app.py`): a continuous connection to relay port 2103 feeding `imu_stream`; each GNSS
epoch passes `aid` to the solver and its fix (after screening) to the filter; a 10 Hz task publishes the
filter's heading and rate of turn to SignalK when within the coasting limit. Status shows filter state, 1σ
heading, gyro biases and time since the last confirmed fix.

## Phases

1. **Groundwork**
   - `sim.py` (IMU and double differences from simulated boat motion), with tests that the simulated double
     differences reproduce the solver's results for a static antenna.
   - Gyro noise recording (started 2026-12-11, 12 h, relay still) and `allan.py`: angle random walk, bias
     instability, temperature coefficient. Results go in `docs/findings.md` and set the filter's noise and
     the coasting limits.
2. **Filter and screening** (`imu_stream`, `filter`, `screen`)
   - Tested on simulated motion: heading error with pitch and heel, coasting drift, bias convergence on each
     axis, late-fix re-propagation, χ² and windowed rejection of injected false fixes.
   - Service: 10 Hz heading and rate of turn, falling back to today's output without IMU data.
3. **Gyro-rotated stacking**
   - Tested on simulated turning and heeling: acquisition rate and time to first fix against today's solver.
   - Static recordings: no change in TRACK availability or median heading (352.7° on the 12-minute set).
4. **Aided search**: window, short list, predicted double-difference screening, per-epoch slip check,
   independent confirmation.
   - Tested on simulation and the real false-fix regression (below).
5. **Outdoor validation** (needs the Q50 antennas)
   - Rotating and tilting the rig by hand, with the relay on the rod at first (timing, scale factor, boresight,
     pitch and heel correction), then a car roof, then the boat.
   - Boresight calibration from a dynamic segment (offline tool, results into config).

## Tests that must exist

- **False-fix regression**: replay the outdoor 12-minute set with `ratio_min = 1.3` and `elev_mask_deg = 15`
  (the settings in `docs/findings.md`), which yield a known false fix at 17:19:20 UTC (22 epochs at 23°). Screening or the windowed check must reject it, and the aided window must not
  lock it in.
- **Wrong-prior recovery**: start the filter 10–30° off with a small covariance; the independent search must
  recover within a bounded time (target: 30 s with good geometry).
- **Pitch and heel**: simulated 5° pitch with 20° heel gives bow heading within 0.2° of truth; today's output
  is about 1.8° off, as a contrast.
- **Late fixes**: fixes arriving 0.2–1 s after their epoch give the same result as on-time fixes.
- **No IMU**: with no IMU stream, the service output is identical to today's.
- **Static non-regression** on every local dataset (skipped where `data/` is absent).

## Out of scope

- Heave and wind-instrument motion correction (later).
- Tight coupling (filter over ambiguities), a second baseline, UKF.
- The magnetometer as a fusion input.
- A C port to the relay.

## Open values (set from data)

- Gyro noise and bias parameters: from the noise recording. Starting point until then: Yoder's consumer-grade
  values, gyro noise 0.05 °/s/√Hz, bias σ 30 °/h, τ 100 s (Yoder Table II).
- `coast_out_sigma_deg`, `aid_sigma_deg`, `aid_max_s`: from the noise recording and phase-2 simulation.
- χ² gate probability and windowed-check threshold: start at 1e-3 per fix and a 10-fix window; tune on
  simulation and outdoor data.
- Boresight tilt and yaw: from the outdoor calibration.
