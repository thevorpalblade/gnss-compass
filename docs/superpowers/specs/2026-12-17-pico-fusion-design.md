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
3. Orbits, RTCM MSM7/ephemeris decoding, lock monitor, double differences: the C runs from the raw streams
   (done: plan `docs/superpowers/plans/2026-12-17-pico-pipeline.md`, results below).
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

## Follow-ups

- **Make the solver's stack-spread rule robust (Python first, then the C).** `rank()` drops the stack when the
  per-epoch best azimuths spread over 10 deg, but a single noisy epoch's best can be a near-tie between two far
  directions (seen: 145 vs 50 deg within 1.5-3%, 2026-12-11 snowbank dataset), so the rule flips on noise and the
  ratio test with it. Ideas: ignore epochs whose own best is not clearly separated (own ratio below ~1.1), or
  compare each epoch's surface at the stacked best instead of its argmin. Check with the dataset regressions.
  Until then the C/Python comparison marks such stacks "fragile" (tools/make_search_vectors.py).
