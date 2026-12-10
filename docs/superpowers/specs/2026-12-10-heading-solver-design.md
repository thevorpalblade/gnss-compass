# Heading solver design (sub-project 2)

Date: 2026-12-10. Status: design approved in chat; awaiting review of this document.
Context: `docs/decisions.md` (deployment, mounting, rates), `docs/research.md` (literature),
`docs/findings.md` (hardware and data findings).

## Goal

A Python (numpy) solver that turns the two LC29H(AA) raw streams into **heading and roll once per
GNSS epoch (1 Hz)**, using carrier phase only, and **never outputs a false heading**: when it can't be sure, it outputs
nothing. It runs identically on stored datasets (replay) and on live TCP streams from the
Pico relay, on this laptop and on the Raspberry Pi 4. It is written to be portable (plain
functions, small explicit state) so it can later be ported to Rust with the Python version as reference.

Out of scope here: the Pico relay firmware (sub-project 3), the SignalK service (4), and gyro
fusion (5). This design leaves a defined place for the gyro but does not implement it.

## Approach

A per-epoch state machine: search once, then track (approach A).

- **SEARCH:** a code-free sphere search (Li et al. 2018) finds the baseline and integer ambiguities.
- **TRACK:** each epoch solves the baseline from the satellites whose integers are known, repairs
  satellites that slipped by rounding against that baseline, and validates the result.
- The sphere search doubles as the start-up method and the fallback.

Rejected alternatives:
- **Stateless per-epoch search:** too noisy and too often unusable on single epochs, and it gives the gyro nothing to correct.
- **Float Kalman filter + (C-)LAMBDA, RTKLIB-style:** depends on code measurements, which have 2–4 m of noise on this hardware.

## Components

New package `compass/`. The existing `tools/` stay and use it.

```
TCP (Pico) ─┐                       ┌─> solver state machine ─> Solution
file replay ┴─> frames ─> decode ───┤    SEARCH ⇄ TRACK ⇄ HOLD
                (gnsslog)  MSM7,    │
                           ephem,   └─> NMEA pass-through ──────> position / COG / SOG
                           NMEA
```

| Module | Responsibility | Depends on |
|---|---|---|
| `io.py` | Byte sources with arrival time: dataset file (replay) or `tcp://host:port` (live). One interface for both. | stdlib |
| `rtcm.py` | Frame splitting (reusing `tools/gnsslog.py` CRC/framing) and MSM7 decoding (GPS 1077, Galileo 1097, BeiDou 1127, QZSS 1117) into per-satellite, per-signal carrier phase in cycles, pseudorange, C/N0, lock-time indicator and half-cycle flag. Ephemeris decoding (1019, 1042, 1046; 1020 decoded but unused). | numpy |
| `orbits.py` | Satellite positions from broadcast ephemeris; azimuth, elevation and unit line-of-sight vectors. Approximate receiver position comes from NMEA GGA. **Ephemeris cache** on disk, reloaded at start (valid 2–4 h), so short restarts get a heading at once. | `rtcm` |
| `epochs.py` | Pairs base and rover epochs by GPS time (not arrival time). Applies masks. Selects the reference satellite per system. Forms double differences per frequency within each system. Handles the cold-start bogus time-of-week (logic from `tools/prepare.py`). | `rtcm`, `orbits` |
| `search.py` | Sphere search with refinement and acceptance (below). | numpy |
| `track.py` | Fixed-integer per-epoch baseline solution, slip detection, re-fix by rounding, integer bookkeeping across reference changes. The gyro prediction hook goes here later. | numpy |
| `validate.py` | Per-epoch checks: length, tilt, residuals, satellite count. | |
| `solver.py` | State machine joining the above. Emits `Solution` records. Configuration in one dataclass. | all |

GLONASS is excluded (FDMA inter-frequency biases complicate double differencing). Code measurements are not used
in the solution; pseudorange is decoded only for diagnostics.

## Measurements and masks

- Double differences per frequency: L1/E1/B1 (λ ≈ 0.190 m; B1 is 0.192 m) and, where both receivers track it,
  L5/E5a/B2a (λ ≈ 0.255 m). Each row carries its own wavelength.
- Reference satellite: one per system, the highest-elevation satellite that is clean on both receivers.
- Masks (starting values, tuned on the datasets): elevation ≥ 15°, C/N0 ≥ 33 dB-Hz on both receivers.
  Signals with the half-cycle-ambiguity flag set are excluded.

## SEARCH

1. **Grid** on the sphere of radius L = 0.893 m: 2.5° steps in azimuth and tilt. This is inside Li's
   bound `0.25·λ/L` = 3.05° for L1. Tilt is limited to ±45° (configurable, `max_tilt_deg`), since the baseline lies
   across a boat. That gives about 5,000 candidates; the candidate unit vectors are precomputed once.
2. **Score** each candidate b: for each double-difference row k, `v_k = rem(u_k·b/λ_k − frac(φ_k))`,
   weighted by `‖e^j − e^i‖`. The score is the mean square of the weighted residuals (Li's MSR). Only fractional phase is used,
   so cycle slips do not affect the search.
3. **Separate minima:** find local minima of the score surface (not neighbouring grid points); the best is the candidate.
4. **Refine:** integers `N_k = round(u_k·b/λ_k − φ_k)` at the best point, then weighted least squares
   for b with those integers, plus the length as a pseudo-observation (σ_L = 1 cm).
5. **Stacking:** if no single epoch is accepted, add up the score surfaces over the last K epochs
   (K ≤ 5 without gyro, configurable). Stop stacking if the single-epoch minima disagree by more than 10°.
   With the gyro, surfaces will be rotated before adding (future work).

**Acceptance** (all must hold):
- Ratio of the second-best separate minimum to the best ≥ 1.3.
- After refinement, | ‖b‖ − L | ≤ 3 cm.
- |tilt| ≤ `max_tilt_deg`.
- Post-fit phase residual RMS ≤ 0.1 cycle, using at least 6 double differences from at least 2 systems.

**Entering TRACK:** 3 consecutive accepted epochs whose headings agree within 2°.

## TRACK

Per epoch, with no motion prediction: athwartships roll can move the rod 0.3 m (≈1.5 L1 cycles) between 1 Hz epochs.

1. **Solve** b by weighted least squares on carrier phase, using the satellites with known integers, plus the
   length pseudo-observation.
2. **Residual check:** any satellite with |residual| > 0.25 cycle is marked slipped, excluded, and step 1 repeats.
3. **Re-fix** slipped and newly risen satellites: `N = round(u·b/λ − φ)`. Accept only if the resulting
   residual is ≤ 0.1 cycle.
4. **Validate** as in acceptance (length, tilt, residual RMS, minimum count).

**Slip detection** per satellite, on either receiver:
- The MSM lock-time indicator decreased or reset.
- The half-cycle flag is set.
- A jump in the L1−L5 geometry-free combination (where both frequencies are tracked).
- The residual test in step 2.

**Integer bookkeeping:** integers are stored per satellite relative to its system's reference satellite. When the
reference changes, they are re-expressed by subtraction, with no re-solve.

**Background cross-check:** every 10 epochs, run the single-epoch search. If it is accepted with ratio ≥ 2
and differs from the tracked heading by more than 5°, discard the integers and return to SEARCH.

## States

| State | Entered when | Output |
|---|---|---|
| SEARCH | Start; TRACK failed validation twice in a row; HOLD timed out; cross-check disagreed | none |
| TRACK | 3 consecutive accepted searches agreeing within 2° | heading and roll every epoch |
| HOLD | Fewer than 5 satellites with known integers | none (gyro later). Satellites with unbroken lock keep their integers |

- **HOLD → TRACK:** enough satellites with known integers again.
- **HOLD → SEARCH:** after 30 s.

## Output

`Solution` (one per epoch):
- `gps_time` and `state`.
- `heading_deg` and `roll_deg` (None unless in TRACK), with `sigma_heading_deg` and `sigma_roll_deg`.
- `baseline_enu` and `length_err_m`.
- `n_dd` and `systems`.
- `ratio` (when searched) and `flags`.

Conventions:
- **Baseline** b = rover − base, in local East/North/Up at the base antenna. Azimuth α = atan2(E, N);
  tilt τ = atan2(U, horizontal).
- **Mount configuration:**
  - `rover_side` (port or starboard).
  - `heading_offset_deg` (calibration). Heading = α − 90° (rover to starboard) or α + 90° (rover to port), minus `heading_offset_deg`.
  - Roll = −τ (rover to starboard) or +τ (rover to port), so that positive roll means starboard side down.
    Check against SignalK's convention in sub-project 4.
- **Calibration:** average the heading alongside a straight dock or a known transit, and set `heading_offset_deg`.
- **Uncertainty:** σ_heading ≈ σ_horizontal / (L·cos τ), from the baseline covariance.
- **Pitch** is not observable with one athwartships baseline and is not output.

Datasets recorded so far use `heading_deg` = baseline azimuth α (base → rover); `tools/solve.py` reports α
directly when no mount configuration is given.

## Integration

- **`tools/solve.py SOURCE`:** SOURCE is a dataset folder or `tcp://host:port`. It prints a summary and writes
  per-epoch JSONL to `build/`.
- **`tools/compass_view.py`:** rewired to the new solver; laptop only.
- **`tools/afm.py`:** kept as the reference until the new solver beats it on every dataset, then retired.
- **Downstream** (SignalK service, sub-project 4) depends only on `Solution`.

## Testing

**Unit tests against independent references:**
- MSM7 phases match RTKLIB convbin's RINEX output for the same bytes.
- Satellite positions are within a few metres of RTKLIB's for the same ephemeris.
- Search on synthetic data (known heading, tilt, geometry and noise): recovers the truth. Its acceptance rejects
  degenerate geometry (fewer than 5 satellites, all in one part of the sky).
- Tracker on synthetic data with injected slips and reference changes: integers are repaired, and no output deviates
  from the truth.

**Dataset acceptance tests:**
- Outdoor 12 min, good segment (17:15:52–17:20:59): reaches TRACK, and the median heading is within 3° of 352.7°.
- **No false fixes:** on every dataset, every output heading lies within the truth tolerance in its `meta.json`.
  For indoor sets without truth, any output fails.
- Replaying the 56-minute dataset takes under 60 s on this laptop.

**Tracked, not gated:** availability (the fraction of epochs with output) per dataset.

## Starting values to tune

Masks (15°, 33 dB-Hz), grid step (2.5°), K (5), ratio (1.3), residual limits (0.1 / 0.25 cycle),
length tolerance (3 cm), agreement (3 epochs within 2°), HOLD timeout (30 s), cross-check (every 10 epochs,
ratio 2, 5°). These are tuned on the datasets, with no false fixes taking priority over availability.
