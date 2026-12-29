# Heading solver and gyro fusion on the Pico W (experiment)

**Status:** experiment on branch `feature/pico-fusion`, for fun. The deployment decision (algorithm on the Pi,
docs/decisions.md) is unchanged; nothing here replaces the Python service.

## Goal

Run the GNSS heading solver (`compass/solver.py` and what it uses) and the gyro fusion (`compass/fusion/`) on
the relay's RP2040 (Pico W), next to the existing relay, and get the same answers as the Python.

## Language: C

The relay firmware is C on the Pico SDK (lwIP, cyw43, flash settings, USB), and its host tests already check
the C against Python-generated vectors (`scripts/test_firmware.sh`, `tests/vectors/`). The gains below come
from integer tricks and explicit memory layout, which C expresses directly. Rust was considered: it would mean
rewriting the relay on embassy-rp or a mixed build, and no Rust embedded toolchain is set up here.

## Constraints of the RP2040

- Two Cortex-M0+ cores at 125 MHz, **no FPU**: float and double are software (SDK ROM routines, ~50-100
  cycles per operation). Integer multiply 32x32->32 is single-cycle; there is an 8-cycle hardware divider.
- 264 KB RAM; the relay already uses 138 KB statically, leaving ~120 KB for stacks and everything new. Budget
  for the solver and fusion: **60 KB**.
- Code that must be fast runs from RAM (`.time_critical` sections), not from XIP flash.
- Core 0 keeps WiFi and the relay; the solver and filter run on core 1.

## Design

### Search (`compass/search.py`): fixed-point, separable, recomputed

1. **Separable candidates.** `B = L (cosT sinA, cosT cosA, sinT)`, so for one double difference
   `B.g = L cosT P(A) + L sinT gU` with `P(A) = gE sinA + gN cosA` (144 values per double difference). The inner
   loop is two integer multiplies, a subtract, a mask and a square-accumulate per candidate per double difference.
2. **Phase as a binary fraction of a cycle** (F = 8 bits): the fractional part is a mask, no `round()`.
3. **Recompute instead of storing surfaces:** keep the last `stack_k` epochs' double differences, rebuild the
   stacked sum each epoch (one `uint16` per-epoch surface + one `uint32` sum, ~32 KB).
4. **Gyro-rotated candidates keep the separability** (later phase): the aided rotation depends only on the
   candidate's azimuth, so per azimuth column the double-difference geometry is rotated once
   (`Rz(d) M^T Rz(-d) g`) and the same tilt loop runs.
5. Compare mean squares (ratio squared), no square roots per cell; angles by dot product.

**Measured (2026-12-17, scratch replay):** replacing `surface_b` with an integer emulation of (1)-(2) at F = 8,
6 and 5 bits gave per-epoch identical states and headings to the Python on
`2026-12-09_static-north_12min` (727 epochs) and `2026-12-11_snowbank-imu_2h` (7,194 epochs, 2,289 tracking).
Estimated cost was ~8-15 ms per epoch; measured below.

**Measured on the Pico W (2026-12-17, `search_bench`, 125 MHz, one core, 30 double differences per epoch):**

| Version | 1 epoch | stack of 5 |
|---|---|---|
| first C version (float table setup, `acos` runner-up test, mask-and-subtract fraction) | 68 ms | 318 ms |
| integer table setup, sign-extension fraction (`(int32)(y << 10) >> 24`), dot-product runner-up test | 29.1 ms | 125.7 ms |
| + division-free minima scan in RAM, inner loop unrolled by 2 | **28.7 ms** | **121.7 ms** |

The inner loop compiles to ~13 cycles per candidate per double difference (M0+ loads are 2 cycles; there is no
post-increment `ldrsh`), not the 6-8 estimated: ~17 ms per epoch; the rest is per-cell overhead (the division by
the row count calls a flash helper) and ~5.5 ms fixed per search (minima, runner-up). A stack of 5 is 12% of a
core at 1 Hz. Still available: the second core (~2x), 200 MHz (~1.6x), a reciprocal instead of the division.
Static RAM of the search: 35.8 KB (`sum` 21.3, `ptab` 13.8, `minbits` 0.7) plus the 3.5 KB `fxs_cfg_t`; 29.1 KB
after the 2026-12-18 trims below (azimuth outer, so `ptab` became the 7.1 KB per-tilt `qtab`).
Equivalence with the Python (tests/test_fx_search.py): 693 searches (12 min) and 1,283 (first 30 min of the 2 h
dataset), 0 status, decision or far-best mismatches; near-best and stack-spread near-tie differences are listed.

### Least squares and tracking (`compass/lsq.py`, `compass/track.py`)

- Normal equations: `A^T W A`, `A^T W y` once per epoch; the length pseudo-observation is a rank-1 term, so each
  Gauss-Newton iteration is a 3x3 Cholesky solve independent of the number of double differences.
- Dropping an outlier in the tracker is a rank-1 downdate, not a re-solve.

### Orbits and double differences (`compass/orbits.py`, `compass/epochs.py`)

- Lines of sight are needed to ~1e-3 rad (0.9 m x 1e-3 = 1 mm): satellite positions may be km off.
  **Measured:** float32 orbits changed headings by at most 3.3e-5 deg over the 2 h dataset, no state change.
- Kepler start `E = M + e sin M`, 2-3 Newton steps. Line-of-sight recomputation can be decimated (every ~10 s).
- Double-difference phases stay in double (about 100 operations per epoch), or exact int64 from the MSM fields.
- Fixed arrays indexed by satellite number replace the Python dicts.
- **As built:** doubles with the Python's operations (bit-identical phases and orbits on the host); a fixed
  ephemeris pool (96) that first drops ephemerides which can never be picked again (toe passed, not their
  satellite's nearest); no decimation yet (geometry is 8.4 ms per epoch on the Pico, see below).

### Filter (`compass/fusion/filter.py`), phase 4

The Python keeps 8 s of samples and full states (q, bias, scale, mount, the 8x8 P) after every sample, about
850 entries and 450 KB, and a late fix rewinds to its epoch, updates and re-propagates. The C keeps none of that:

- **Stochastic cloning.** GNSS epochs fall on whole GPS seconds. When propagation reaches one, the step is split
  there and the attitude error is cloned into the state (8 + 3 per clone, two clone slots: a fix up to ~2 s late).
  A fix for that epoch updates through the clone (its H is on the clone's attitude and the current mount angle)
  and the cross-covariances carry the correction to the present. First-order equivalent to rewind-and-replay;
  P is 14x14 (1.6 KB in double).
- **Lazy covariance.** F only touches the attitude rows: `[I - [w]dt, -I dt, (0,0,-m_z dt), 0]`. Per sample only
  the accumulated transition is kept, `A <- (I - [w]dt) A`, `B <- (I - [w]dt) B - I dt`, `c <- (I - [w]dt) c +
  f_s` (21 numbers), and P is brought up to date only when something reads it (gravity window, clone, fix,
  prediction, outputs; about 4 times a second): `P <- Phi P Phi^T + Q(tau)` with the closed-form noise of the
  batch (`q_g tau I + q_b tau^3/3 I` on the attitude, `-q_b tau^2/2 I` attitude-bias, `q_b tau I`, `q_s tau`,
  `q_e tau`). The transition is exactly the Python's product of F; the noise is exact to O(w tau) on terms that are
  ~1% of the attitude noise. ~200 instead of ~1,000 multiplies per sample.
- **Preintegrated rotations** for `relative_world` / `StackAid.rotate` / `predict_baseline`: per one-second
  segment the body rotation, the bias and scale it was integrated with, and its Jacobians
  (`J <- (I - [w dt]) J - S dt`, `j <- (I - [w dt]) j + (0, 0, -m_z) dt`); at query time the current bias is applied
  to first order, `Delta(bg) = Delta Exp(J (bg - bg_ref) + j (s - s_ref))`, as the Python integrates with the
  current bias. When an update changes the bias mid-segment, the open segment is re-referenced the same way. A ring
  of 8 segments (~1.6 KB) replaces the 8 s of samples. The attitude at each boundary is kept for R1.
- **No trig or square root per sample:** `qexp` by its Taylor series through a^6 (below 1e-16 for a < 0.05 rad, i.e.
  up to 5 rad/s; sin/cos beyond), renormalization `q *= (3 - |q|^2) / 2`.
- **Updates without matrix inverses:** both measurement noises are diagonal, so gravity (3) and fixes (2) are
  applied as sequential scalar updates with symmetric rank-1 downdates `P -= (Ph)(Ph)^T / s`. The fix's NIS for
  the gate comes first from the explicit 2x2 S (the sum of the sequential normalized innovations is the same
  number).
- **Double, not float32 + UD** (changed from the first plan): at ~200 multiplies per sample the filter costs about 1%
  of a core in software double, and double keeps the host comparison with the Python tight, so the
  factorization is not needed.
- **Time in int64 microseconds** (the relay's IMU timestamps): exact dt, where the Python's GPS seconds near 1.5e9
  carry ~1e-7 s rounding.
- **Heading resets with clones** act on the world yaw of the main state and every clone as one common offset. The
  Python's `reset_heading()` before a late fix is undone by the rewind when the fix is accepted and kept when it is
  refused; the C defers the reset to reproduce that.

Not bit-exact with the Python (cloning, the lazy noise, preintegration, and the Python dropping a gravity update
that falls between a fix's epoch and its arrival), so the filter is compared with tolerances and decision
agreement, and the end-to-end heading is scored against the truth.

### Aid (`compass/fusion/aid.py`, the aided paths of `compass.solver` / `compass.track`), phase 4

- **Rotated stacking stays separable.** `rotate` maps a candidate U to `Rz(d) M Rz(-d) U` with `d` the candidate's
  azimuth minus the filter's. For a grid cell at azimuth A, `Rz(-d)` turns its horizontal part to the filter's
  azimuth, so the rotated cell is `cosT Rz(d_A) (M h1) + sinT Rz(d_A) (M down)`: two fixed vectors turned by `d_A`,
  whose sine and cosine come from the grid tables by angle subtraction (no trig per cell). Per azimuth the
  double differences get rotated geometry (6 instead of 2 integer multiplies each) and the tilt loop gains one
  multiply per candidate: about 1.4x for the older epochs of an aided stack, only while the aid is ready.
- The windowed search computes only the window's cells (done before phase 4).
- The solver's aided logic (veto, screening, windowed search, agreement through the gyro, unconfirmed/confirm,
  the tracker's slip check against the prediction) is ported as is and tested exactly with the Python's aid
  answers replayed, as the search rankings are.

## Phases

1. **Search in C** (`firmware/fusion/fx_search.c`, done): unaided + window, host-tested against the Python on synthetic
   vectors (committed) and dataset vectors (generated into `build/`, never committed), and a Pico benchmark app.
2. Least squares, validation, tracker and solver state machine in C, fed from Python-exported double differences
   (done: plan `docs/superpowers/plans/2026-12-17-pico-solver.md`, results below).
3. Orbits, RTCM MSM7/ephemeris decoding, lock monitor, double differences: the C runs from the raw streams
   (done: plan `docs/superpowers/plans/2026-12-17-pico-pipeline.md`, results below).
4. Filter (cloning, lazy covariance, preintegration), aid (window, screening, rotated stacking), fusion
   screen. 4a: filter and fusion against the Python filter; 4b: the aided solver, exact with the aid replayed;
   then the whole chain against the truth, and timed on the Pico (done). Results below.
5. Integration on core 1 of `gnss_relay`: heading out over the existing SignalK path; measured timing and RAM.

## Verification

Every C module is checked against the Python reference: exact decisions (integers, states) and tolerances on
continuous outputs. Vectors from recorded datasets contain the recording location, so they are generated into
`build/` by the tests and never committed (public repo); committed vectors are synthetic only.

### Phase 2 results (2026-12-17)

Least squares, validation, tracker and solver state machine in C (`fx_lsq.c`, `fx_track.c`, `fx_solver.c`).

- **Exact** with the Python's search rankings replayed: 24 least-squares cases; 137 synthetic epochs (search, fix,
  track, flagged and unflagged slips, reference change, hold and timeout, no position, turning, starboard mount);
  727 epochs (12 min) and 7,194 epochs (2 h): 0 mismatches in state, flags, n_dd, systems, ratio, heading and roll
  (to 1e-6 deg), sigmas and baseline.
- **With the C's own search**, scored against `meta.json` truth: 2 h dataset, C 2,162 of 2,375 fixes within
  tolerance (91.0%), Python 2,114 of 2,289 (92.4%); states agree in 97.0% of epochs. 12 min dataset: the C never
  fixes, the Python fixes once (24 epochs), on a ratio of 1.5037 against `ratio_min` 1.5 that the C's fixed-point
  ratio puts just under: the recording only just fixes at all.
- **On the Pico** (125 MHz, synthetic 15-epoch scenario, 30 double differences): all 15 states as the Python,
  headings within 1e-6 deg. A step from SEARCH: mean 57 ms, worst 81 ms (stack of 3); from TRACK: mean 6.7 ms,
  ~4 ms without the cross-check search every 10th epoch (37 ms with it). Static RAM: solver 23.8 KB + search
  35.8 KB = 59.6 KB.

### Phase 3 results (2026-12-18)

The pipeline from raw receiver bytes in C (`fx_rtcm.c`, `fx_orbit.c`, `fx_rx.c`, `fx_epoch.c`, `fx_compass.c`),
compared with the Python's live path (`ReceiverDecoder.feed` in chunks, `io.Pairer`, `Solver.step`) fed the same
bytes in the same order, with the Python's search rankings replayed:

- **Exact:** 12 min recording, 727 epochs and 5,401 double differences; 2 h recording, 7,194 epochs and 45,530
  double differences; synthetic receiver pair (committed, `tools/make_rtcm_synth.py`), 40 epochs including 2
  without a position, a loss of lock, a new ephemeris, an unhealthy GPS satellite and a BeiDou GEO. Phases bit
  for bit, lines of sight within 4.4e-16, elevations within 2.8e-14 deg; every Solution the same.
- **With the C's own search** the results are phase 2's (2 h: C 91.0% of fixes within the truth, Python 92.4%).
- **On the Pico** (125 MHz, the synthetic pair, 19 satellites, 30 double differences): all 40 states and headings
  as the Python. Per epoch: decoding 3.8 ms, geometry 8.4 ms (about 0.44 ms per satellite in software double);
  a step (locks, geometry, double differences, solver) from SEARCH 41 ms mean, 92 ms worst; from TRACK 17 ms mean,
  48 ms worst (the cross-check search). About 2% of a core while tracking at 1 Hz.
- **Static RAM** (decimal kB, from `nm` and `sizeof`): search 35.8, solver 23.8, pipeline 36.0 (decoders 6.5,
  pairing 6.4, ephemeris pool 6.9, locks 6.9, double differences 2.9, geometry 2.2, scratch 3.6): 95.6 kB. With the
  relay's 138.4 kB that leaves about 28 kB of the 262 kB (256 KiB) main RAM for phase 4; the stacks are in the
  scratch banks.

### RAM trims (2026-12-18)

Before phase 4, with results unchanged (every host and dataset test still exact against the Python; same counts of
near-best and near-tie cases in the search comparison):

- **Search loop order:** azimuth outer, tilt inner. One row of the azimuth term (48 `int16`, on the stack) and a
  per-tilt table of `phi - L sinT gU` (`qtab`, 37 x 48 `int32`, 7.1 kB) replace the 13.8 kB `ptab`: -6.7 kB. The
  same integer operations in the same number; the inner loop compiles to the same 19 instructions.
- **Window:** cells outside the search window are no longer computed (nothing reads them). No effect today (the
  solver searches unwindowed); in phase 4 an aided search costs about its window's share of a full one.
- **Lock monitor:** an open-addressing hash of (role, slot, code) with 1,024 entries (4.1 kB) instead of a full
  2 x 192 x 9 table (6.9 kB): -2.8 kB. Like the Python's dict it never forgets; the 2 h recording fills 172
  entries, a day about 400 (every satellite in view, 2 codes, 2 receivers); past 896 a new key would not be
  remembered, which `test_rx` counts and requires to be zero.
- **CRC-24Q table** generated at build time as `const` (flash) instead of filled into RAM at the first call:
  -1.0 kB (it was not in the 95.6 kB tally above).

Static RAM now: search 29.1, solver 23.8, pipeline 33.2 = 86.1 kB; with the relay's 138.4 kB, about 37.6 kB left
for phase 4. Not yet timed on the Pico (it was not connected).

### Phase 4 results so far (2026-12-18)

- **Python fix first:** a late fix rewound the Python filter to its epoch and re-propagated the samples but dropped
  the gravity updates in between (about 30% of them on the 2 h recording, nearly all in the simulation). They are
  now replayed (`tests/test_fusion_filter.py::test_late_fixes_keep_the_gravity_updates`); the snow-bank results
  barely move (`docs/findings.md`).
- **Filter and fusion (4a), not bit-exact by design** (`tests/test_fx_fusion.py`): clones instead of the Python's
  rewind, lazy covariance, preintegrated rotations. 2 h recording, 7,186 Solutions and 28,744 rotations: every
  decision the same (used, accepted, gated, state, fused, the aid's usable), heading p50 0.0017 deg, p95 0.027 deg,
  rotations within 1e-3. 13 synthetic scenarios: every decision the same, heading p95 at most 0.08 deg. Two small
  differences: the heading sigma right after a late acquisition, up to 20% lower in the C for that epoch (the Python
  replays the samples since the fix's epoch, growing the yaw variance with the unknown gyro bias); and the aid's
  readiness (gyro bias sigma <= 0.1 deg/s) flipping for one epoch, its 4 rotations, on the recording and in one
  scenario, because the C's scalar-at-a-time consider update leaves the bias sigma a little higher (0.1006).
  Before the gravity fixes below, the yaw wandered in the tilt state, and the C, judging fixes against clones the
  wander had already moved, took its heading one fix earlier than the Python; the bias estimates then parted
  (0.3 deg heading after 45 s of coasting in `wrong_turn`).
- **Aided solver (4b), exact** with the Python's aid answers and rankings replayed (`tests/test_fx_solver.py`): 7
  synthetic aided scenarios (124 aided epochs: rotated stacking and agreement while turning 12 deg/s, the aided
  window, the gyro veto, aid-disagree, the tracker's prediction check and aid-mismatch, rotations not ready,
  unconfirmed / confirmed / timeout), and the 2 h recording driven by the Python Fusion (7,188 aided epochs,
  including 4 confirm-disagree). The rotated search matches the Python's rotated surfaces on 5 synthetic stacks.
- **The whole chain in C** (`tests/test_fx_chain.py`, `tools/make_chain_vectors.py`, `firmware/tests/test_chain.c`):
  raw receiver bytes and the recorded IMU in, the C's own search, aided solver and filter, nothing from the Python;
  scored against the truth as the Python's live path is on the same input. 2 h recording, 7,194 epochs (5 s on the
  host):

  | | true fixes | false fixes tracked / reaching the filter | published | error median / p95 / max |
  |---|---|---|---|---|
  | C | 2,747 (+161 unconfirmed) | 117 / 0 | 4,812 | 0.50 / 1.97 / 4.92 deg |
  | Python | 2,692 (+182 unconfirmed) | 68 / 0 | 4,833 | 0.48 / 2.01 / 4.92 deg |

  The two part at search near-ties and then track on their own (as in phase 2); the C tracks more false fixes, and
  the filter gates every one, as it does the Python's.
- **RAM:** filter and fusion 4.5 kB plus 3.1 kB of scratch for the heading reset, solver +0.9 kB (the windowed
  search's result): about 29 kB left next to the relay.
- **On the Pico** (125 MHz, `search_bench`; a simulated boat still for 3 s, then turning 2 deg/s, fixes 0.3 s late):
  the filter ends at 143.995 deg against 144.000 (sigma 0.28 deg), 56 of 59 fixes accepted. Per IMU sample 524 us
  mean (5.5% of a core at 104 Hz; worst 7.8 ms, the second's gravity update), per fix 6.4 ms mean (worst 11 ms),
  the aid's prediction and four rotations 5.7 ms per epoch. A stack of five with four rotated epochs: 185 ms,
  against 121 ms unrotated (1.5x), same cell. The first run's worst fix took 297 ms: the heading acquisition's
  covariance transform (T P T^T with T 14x14, 77,000 software double multiply-adds); T is block-diagonal, so it
  now uses only T's 3x3 rotation blocks (11 ms). The per-sample cost is about 5x the plan's estimate. Profiled
  from the compiled code (2026-12-19): a sample makes ~360 soft double operations, so 0.52 ms is ~180 cycles each,
  normal for soft-float on the M0+ with flash fetches. `rot_rows` on A, B and J ~135, `prop` ~76, the gravity
  sums ~70 (a `qmat` per sample), two `qmul` ~56, `qexp` ~24. `qexp`'s divisions by constants are now
  multiplications (5 of 6 divisions gone). Going further means propagating the Jacobians less often than per
  sample, a model change in both languages: not worth it at 5.5% of a core.

## Follow-ups

- **Done (2026-12-18): the gravity update turned the yaw while the heading was unknown.** Two causes, both fixed
  in the Python and the C. (1) The Jacobian was skew(mean fp) at the window's end attitude, though the residuals
  are averaged over a second of rolling: the exact one is mean(R_k^T) skew(-g) R, blind to world yaw. Single
  updates had turned the yaw by up to 31 deg (8 deg roll) and 64 deg (20 deg roll), now 0.9 and 0.4. (2) Yaw's
  correlations with tilt and gyro bias, linearized across +-180 deg, still moved it (0.3 deg per update on a still,
  heeled boat; 2-15 deg between fixes while a large bias is learned, which slowed acquisition): in the tilt state the
  update is now a consider (Schmidt) update that leaves world yaw alone, on the attitude and every clone, with the
  Joseph form for that gain. Now at most 0.08 deg per update; a large unknown bias acquires on the third fix. The
  snow-bank recording barely changes (it hardly rolls).
- **Pico glue:** `Fusion.aid` is None until the filter starts, so the integration must pass the aid to the solver
  only while `fxu_has_aid()`; `fx_compass_t.aid` is a pointer for that.

- **Done (2026-12-19): the stacking rule is robust.** `search.stack_agrees` replaces the spread of per-epoch best
  azimuths (which flipped on one noisy epoch's near-tie): every epoch is asked whether the stack's best cell is
  within `stack_agree_ratio` 1.5 (rms) of its own minimum. The C (`fxs_search_rot`) evaluates the same cell per
  epoch with the surface's own integer arithmetic. Python solver on the snow-bank recording, before -> after:
  stacks dropped to one epoch 2584 -> 1103 of ~3000, TRACK epochs within 2 deg of truth 2114 -> 2339 (+11%),
  acquisitions within truth 100 -> 127, false ones 11 -> 14, TRACK epochs over 5 deg off 151 -> 179 (the filter
  gates them all: 0 false fixes fed). Synthetic boats on a weak sky: acquisitions still 64 -> 96, at 1 deg/s
  44 -> 76, at 2 deg/s 7 -> 18, none false. Ratios 2 and 3 gave fewer synthetic acquisitions; 1.5 kept.
  C/Python near-tie cases 11 -> 4 (2 h) and 3 -> 0 (12 min).
- **Test the roll fixes on the water.** The gravity-update fixes (Done, above) were checked in simulation, and the
  snow-bank recording hardly rolls. A recording on the water with heel and swell is the missing check, for the
  Python and the C.
- **Speed input end to end: fed (2026-12-19), under way still untested.** The chain comparison now feeds the base's
  RMC speed as the service does (`speed,` lines from `tools/make_chain_vectors.py`, `fxn_speed` in `test_chain.c`):
  7200 speeds on the snow-bank recording, at most 0.21 m/s of noise, the same scores to four decimals. The
  centripetal term only matters under way: rerun on a recording made under way.
- **Short static sessions barely fix.** On the 12-minute static recording the Python's one fix passed the ratio test
  at 1.5037 against `ratio_min` 1.5, and the C's does not (phase 2 results, above). The new stacking rule did not
  change this (the C still 0 fixes, the Python 23). Check whether the geometry is just weak there or the threshold
  is too strict for short sessions.
- **The C tracks more false fixes than the Python** on the snow-bank recording: 146 against 96 TRACK epochs in
  the whole chain after the stacking rule (117 against 68 before). The filter gates every one, so none is
  published. The difference comes from near-tie decisions in the search, followed by each solver's own tracking.

## Phase 5: where it stands (2026-12-18) and what is next

Plan: `docs/superpowers/plans/2026-12-18-pico-fusion-phase5.md`. Tasks 1, 2, 3, 5 and the docs are done. Task 4
(on the hardware) is not: it needs the relay on WiFi with a sky view. **The relay is flashed with the core 1
firmware.**

### Next steps, in order

1. **Put the relay on WiFi outdoors** and read `compass` on port 2100 after about 10 minutes. Look at:
   - the heap's high-water mark (14.5 kB available);
   - the core 1 stack (measured 2,376 of 4,096 B indoors);
   - the worst epoch and IMU step times;
   - the input queue's high-water mark (of 64);
   - dropped IMU samples and lost receiver bytes (both should be 0);
   - the state and the published heading.
2. **Check the relay is otherwise unchanged:** `tests/test_relay_hw.py` and `tests/test_relay_imu_hw.py`.
3. **Compare with the host:** `tools/capture.py ... --imu ...:2103 --sk ...:2104`, then
   `tools/compare_pico.py <capture>`. The two should agree within about 0.1° (the relay's IMU is float32).
4. **Write the measured numbers here** and close Task 4. If there is stack margin to spare, there is nothing to shrink:
   the stack already fills scratch X.
5. **Done since (2026-12-19), to check on the relay with the rest:**
   - the mount is a saved setting (settings version 2; a version 1 record still loads, calibration kept), set with
     `mount starboard|port BASELINE_M OFFSET_DEG` on 2100, which also restarts the chain with it;
   - core 1 that stops looping for 5 s is reset and relaunched by core 0 (`core 1 restarts` in the status), with the
     hardware watchdog as the backstop;
   - the filter's per-sample cost profiled (above), and the robust stacking rule (Follow-ups above).
   - on the relay over USB (2026-12-28): the first restart check fired on a healthy core 1 (an unsigned time
     difference went "negative" when core 1 stamped just after core 0 read the clock) and each relaunch leaked the
     queues' heap; fixed (signed differences, queues made once). Two minutes with no restarts, heap 6,292 B as
     before. Not yet tried: a real stall.
   - on the relay over WiFi, no antennas (2026-12-29): the saved version 1 settings load with orientation and
     calibration kept, and `mount` applies at once and survives a reboot. Three TCP clients ran the 14.5 kB heap
     out, and the SDK's malloc panic hung the relay until the watchdog. Fixed: lwIP's receive pool 24 -> 10 frames
     (heap 35.9 kB) and `PICO_MALLOC_PANIC=0`. Then six clients plus status polling for 60 s: no stream broken, at
     least 26 kB free. Still open, needing satellites: the solver-pairing, PPS and truth tests, and heap, stack
     and step times while core 1 is solving.
   - bench with the new stacking rule: 5 epochs 126 ms (was 122), 4 of them rotated 199 ms (was 185), the same
     answers; filter 0.516 ms per sample.

### Concerns

- **Heap, the main risk.** The fusion's static RAM leaves 14.5 kB of heap, against 50 kB before. lwIP allocates TCP
  send buffers there, up to 5.8 kB per connection (`TCP_SND_BUF`). With the usual 3–4 clients on a slow link it could
  run out. If it does, `tcp_write` should fail and the stream should lag rather than crash, but this is untested.
  Indoors, without WiFi, 6.3 kB was already taken. If it is too tight, in order:
  - the fusion trims that change no results: ephemeris slots 96 → 64 (2.3 kB), and tracker tables sized to need;
  - smaller relay buffers (`PBUF_POOL_SIZE` 24 → 16 frees 12 kB; the IMU raw ring is 16 kB). These change relay
    behaviour, so they need your decision.
- **Stack margin about 800 B.** GCC's call graph puts the deepest path at 3.26 kB, with the calls through function
  pointers added by hand and 200 B allowed for library calls; scratch X is 4 kB. The 2,376 B measured indoors comes
  from MSM decoding; no epoch step, search or filter update has run on the device yet. Check the high-water mark
  after a real session. Overflowing scratch X would run into scratch Y, core 0's stack.
- **Nothing of the heading itself has run on the relay yet.** Indoors there is no satellite data to solve and no
  GPS-timed IMU sample, because without a fix the samples carry Pico time and are not forwarded. The timing, the
  queue under a 185 ms aided search, and the 10 Hz SignalK output are all unverified on the device.
- **SignalK load.** The fused heading adds about 10 lines/s (1.3 kB/s) to the 8 kB SignalK ring, on top of the IMU's
  lines. Watch that the clients on 2104 keep up.
- **The mount is compile-time:** starboard, 0.893 m, offset 0 (the snow-bank rig). A different mount needs a rebuild.
- **Shared C library across the two cores.** Core 1 now avoids `strtod`. `snprintf` is the SDK's, which keeps no state
  and doesn't allocate. libm can set `errno`, which is harmless. Any new code on core 1 must keep to this (no stdio,
  no allocation, no `strtod`).
- **To go back** to the plain relay if WiFi misbehaves: `git switch main && scripts/build_firmware.sh &&
  scripts/flash_firmware.sh` (no button needed).
- **Checks:** the firmware host tests and the C chain checks passed after every change; the full suite passed
  (156 passed, 13 hardware skipped), now in about 1 min with `pytest --runslow`.
