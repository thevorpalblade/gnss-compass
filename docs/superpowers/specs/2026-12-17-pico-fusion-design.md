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
Static RAM of the search: 35.8 KB (`sum` 21.3, `ptab` 13.8, `minbits` 0.7) plus the 3.5 KB `fxs_cfg_t`.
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

### Filter (`compass/fusion/filter.py`)

- **Stochastic cloning** instead of the 8 s rewind-and-replay history (~500 KB in the Python layout): GNSS
  epochs fall on whole GPS seconds, so the attitude is cloned into the state then (8 + 3 states); a late fix
  updates the clone and the correlations carry the correction to the present.
- **Preintegration:** attitude at 104 Hz, covariance at 10 Hz from the accumulated transition; one
  preintegrated rotation per epoch, with its bias Jacobian, serves `relative_world` / `StackAid.rotate`.
- float32 Joseph form with symmetrization first; **UD factorization** (Bierman/Thornton, sequential scalar
  updates: both measurement noises are diagonal) if the comparison with the Python shows drift.
- Small-angle Taylor `qexp` (error ~1e-10 at 104 Hz), renormalize with `q *= (3 - |q|^2) / 2`.

## Phases

1. **Search in C** (`firmware/fusion/fx_search.c`, done): unaided + window, host-tested against the Python on synthetic
   vectors (committed) and dataset vectors (generated into `build/`, never committed), and a Pico benchmark app.
2. Least squares, validation, tracker and solver state machine in C, fed from Python-exported double differences
   (done: plan `docs/superpowers/plans/2026-12-17-pico-solver.md`, results below).
3. Orbits, RTCM MSM7/ephemeris decoding, lock monitor, double differences: the C runs from the raw streams.
4. Filter (cloning, preintegration), aid (window, screening, rotated stacking), fusion screen.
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

## Follow-ups

- **Make the solver's stack-spread rule robust (Python first, then the C).** `rank()` drops the stack when the
  per-epoch best azimuths spread over 10 deg, but a single noisy epoch's best can be a near-tie between two far
  directions (seen: 145 vs 50 deg within 1.5-3%, 2026-12-11 snowbank dataset), so the rule flips on noise and the
  ratio test with it. Ideas: ignore epochs whose own best is not clearly separated (own ratio below ~1.1), or
  compare each epoch's surface at the stacked best instead of its argmin. Check with the dataset regressions.
  Until then the C/Python comparison marks such stacks "fragile" (tools/make_search_vectors.py).
