# Findings (2026-12-09)

## Receivers: LC29H(AA) can do raw measurements

- The modules are marked `LC29HAAMD` and run firmware `LC29HAANR11A05S` (2025/09/12). The AA variant has no
  on-board RTK, but the firmware **accepts `$PAIR432,1` (MSM7) and `$PAIR436,1` (ephemeris)**: each
  is answered with `$PAIR001,43x,0`.
- Output at 1 Hz: RTCM3 1077/1087/1097/1117/1127 and 1019/1020/1042/1046, interleaved with NMEA.
  The RTKLIB decode shows carrier phase on GPS L1C/L5Q, Galileo E1/E5a and BeiDou B1I/B2a, and GLONASS L1 only.
- The settings were not saved to flash (no `$PQTMSAVEPAR`), so they are lost at power-off. The tools resend them at
  every start.
- **Cold-start trap:** for its first few epochs, a receiver that has just started sends MSM with a bogus
  time-of-week (seen: 49 s). RTKLIB then puts the whole file in the wrong GPS week, and the two
  receivers never line up. `tools/prepare.py` trims those leading epochs.

## RTKLIB moving baseline: does not work well on this hardware

- **Indoors:** too few common satellites, and SNR differences of 10–13 dB between antennas for the same satellite.
  RTKLIB produced false fixes (4.18 m against the true 0.893 m) and float baselines of 3–50 m.
- **Outdoors** (about 30 common satellites, HDOP 0.5–0.6): float only, never a valid fix. The heading came out
  around 306–330° (true heading is about 352°) and the length 1.1–1.6 m. Every ambiguity-resolution attempt failed with ratio ≈ 1.0.
- **Root cause** (`tools/dd_check.py`):
  - Carrier slips are driven by SNR. Below 25 dB-Hz 93–100% of observations are flagged as slipped,
    at 25–29 dB-Hz 60%, at 30–34 dB-Hz about 8%, and at 35 dB-Hz and above under 1%.
  - **The base antenna is about 3.5 dB weaker** than the rover's, and slips about twice as often.
  - The double-differenced code noise is 2–4 m even on clean satellites, so the float solution, which is anchored
    on code, converges slowly and is overconfident. RTKLIB reports 7–13 mm uncertainty while being 30 cm off in length.
  - An SNR mask doesn't fix it: it leaves fewer satellites and a worse solution.
- Two RTKLIB quirks along the way:
  - `constbl()` skips the baseline-length constraint while the float variance is large, so the
    length constraint never helps here.
  - `rtkrcv` starts its moving-base position from `ant2-pos`. Left at the default of latitude/longitude 0/0, the base position creeps towards
    the real one at 5% per epoch (1,980 km away at the start). The fix is `ant2-postype=xyz` with all values 0.

## What works: the Ambiguity Function Method (`tools/afm.py`)

- With a known baseline length, grid-search heading and pitch for the orientation whose predicted
  double-differenced phases best match the *fractional* measured phases. This ignores code noise, integer
  ambiguities and slips, because each epoch stands alone.
- Single epochs have competing peaks, with ambiguity-function values around 0.8. **Averaging the surfaces over 30 s windows**
  makes the true peak stand out.
- Outdoor 12-minute set: 6 trusted windows give **352.7° ± 2.0°, pitch −6°**. The user confirmed the rod pointed
  roughly north. The method declines (no trusted windows) on both indoor sets and on the degraded
  last 7 minutes outdoors.
- Current limitations:
  - Satellite directions come from NMEA GSV at 1° resolution. Computing them from the broadcast
    ephemeris should sharpen the peaks.
  - It assumes the antennas are static within a window; a moving platform needs a different approach.
  - The grid search costs about 0.1 s per epoch with numpy on a laptop. Searching coarse then fine would make it
    feasible on an MCU.

## Next steps

1. Compute az/el from the ephemeris instead of GSV; tune the window, SNR mask and trust margin.
2. Run `afm.py` live, alongside or instead of `rtkrcv`, and show it in `compass_view.py`.
3. Look at the base antenna: placement, cable, ground plane. It is the biggest source of slips.
4. Record more outdoor datasets with measured headings, including different directions and a slow rotation.

## Raw-data rate is fixed at 1 Hz (tested 2026-12-10)

- `$PAIR050,500` (2 Hz fix rate) is accepted, and GGA/RMC then come at 2 Hz, but **MSM7 and ephemeris stay at 1 Hz**: 15 MSM epochs in 15 s, every interval 1.0 s.
- No rate control was found. `PAIR433` reads back the MSM mode only (1 = MSM7). `$PAIR432,1,<n>` is rejected (`PAIR001,432,4`). `PQTMCFGRTCM` (R and W) returns `ERROR,3`, and `PQTMCFGMSGRATE` for `RTCM3-1077` returns `ERROR,1`.
- Quectel staff on their forum say the same: LC29H outputs RTCM raw data at 1 Hz only, and configurable RTCM rates belong to higher-tier modules (LG29xP, LGx80P) ([thread](https://forums.quectel.com/t/increase-local-corrections-to-10hz-in-moving-baseline-application/58032), [thread](https://forums.quectel.com/t/is-there-a-way-to-change-lc29h-bs-rtcm-oupput-rate/56981)).
- Line load at 1 Hz is about 2.7 KB/s, 23 % of 115200 baud.
- **Consequence:** the carrier-phase heading updates at 1 Hz. Faster output has to come from the gyro, propagating between GNSS epochs. The base receiver was set back to `$PAIR050,1000`; nothing was saved to flash.

## Heading solver tuning (2026-12-10)

Final defaults in `compass/config.py`, replayed with `tools/solve.py`:

| Dataset | Epochs | TRACK | Availability | Median heading | False fixes |
|---|---|---|---|---|---|
| indoor-hard/2026-12-09_window_rover-cold-start_10min | 127 | 0 | 0% | – | 0 |
| indoor-hard/2026-12-09_windows_7min-truncated | 417 | 0 | 0% | – | 0 |
| indoor-hard/2026-12-10_big-window-moved_3min | 181 | 0 | 0% | – | 0 |
| indoor-hard/2026-12-10_big-window_3min | 181 | 0 | 0% | – | 0 |
| indoor-hard/2026-12-10_big-window_56min | 3366 | 0 | 0% | – | 0 |
| outdoor/2026-12-09_static-north_12min | 727 | 28 | 3% | 352.7° | 0 |
| outdoor/2026-12-09_static-north_1min-partial | 48 | 0 | 0% | – | 0 |
| outdoor/2026-12-09_static-north_2min | 99 | 0 | 0% | – | 0 |
| outdoor/2026-12-09_static-north_30s | 30 | 0 | 0% | – | 0 |

Changed from the spec's starting values:

- `ratio_min` 1.3 → **1.5**. With 1.3 the outdoor 12-min set had a false fix at 17:19:20 UTC
  (ratio 1.40, heading 23°): a wrong but self-consistent integer set that passed the length,
  residual and tilt checks and was tracked for 25 s (22 false epochs). The true fix at
  17:17:11 had ratio 1.45, so 1.5 alone removed both.
- `elev_mask_deg` 15 → **10**. On top of `ratio_min=1.5` it brings back a true fix
  (median 352.7°, matching `afm.py`) with no false fixes on any dataset.

Rejected (each tried one at a time, over all datasets):

| Change | False fixes (all sets) | Outdoor good segment |
|---|---|---|
| defaults from spec | 22 | tracks, 351.4° |
| `ratio_min=1.8` | 0 | no heading |
| `agree_n=4` / `5` | 26 / 25 | locks onto the false 23° solution |
| `cn0_mask=35` | 59 (false fixes appear on indoor sets) | 21 epochs |
| `res_rms_max_cyc=0.07` | 0 | no heading |
| `len_tol_m=0.02` | 13 | locks onto 23° |
| `ratio_min=1.5` + `grid_step_deg=1.5`, `stack_k=10`, `cn0_mask=30` or `hold_min_sats=4` | 0 | no heading |

**Caveats.** The margin is thin: the chosen threshold sits between one false fix (1.40) and
one true fix (1.45) on a single outdoor recording, with only ~12 double differences per
epoch after the masks. Availability is 3% (28 of 727 epochs). The true-versus-false
separation in the ratio test is weak at this satellite count, so more outdoor data is the
main need before trusting these values; the sphere search's ratio is not a strong
discriminator here.

## Pico W relay: first hardware run (2026-12-10)

Relay firmware (`firmware/`, 358 KB image) on the home network, both receivers on a desk:

- Joined WiFi and both receivers sent MSM7 within seconds; raw output enabled automatically at 2.0 s after boot.
- All 7 hardware tests (`tests/test_relay_hw.py`) passed: both ports stream, three clients get identical bytes,
  command round trip, status port, automatic re-enable after a client switched raw output off, two minutes of
  `tools/solve.py` over WiFi with every 1 s epoch paired, and USB matching TCP with commands over USB.
- No dropped clients or lost bytes during the run.
- Still to do: the manual checklist (WiFi off and on, switching networks, pulling a receiver's power) and an
  overnight soak over WiFi.

## AltIMU in the relay: first bring-up (2026-12-10)

- Sensor found at the primary addresses; register values agree with Pololu's LSM6/LIS3MDL/LPS libraries.
- PPS: the receiver's `P` pin is PPS. Time state locks to GPS within a few seconds of a fix, jitter ~1 µs.
- Rates come from the chips' own oscillators, not exactly nominal: gyro/accel 105.7 Hz (+1.7 %), magnetometer
  39.3 Hz (−1.9 %), barometer 9.3 Hz (−7 %). No samples are skipped; the hardware test checks gaps.
- lwIP needed 8 listening sockets (was 4), or the fifth port (2104) never opened.
- Gyro zero-rate offsets on this board: about (−0.83, −0.56, +0.62) °/s. Gravity corrects x/y but can't see the
  vertical axis, so the first firmware showed −0.8 °/s rate of turn at rest and a drifting heading. The compass
  error now also trains the offset (after 10 s of agreeing within 10°, so start-up slewing doesn't wind it
  up). At rest it settles to ~0.05 °/s within two minutes.
- `level` with the board chips-down (`orient x=fwd z=down`): roll and pitch hold within 0.03°.
- Desk swing completes and saves, but the result is not a valid compass calibration: a 2.4:1 ellipse means the
  field varied across the desk (laptop, desk iron). A swing needs a magnetically clean spot; on the boat the
  truth calibration replaces it.
- SignalK: a local signalk-server (npm) with a "Signal K, TCP" data connection to port 2104 shows
  `navigation.attitude`, `navigation.rateOfTurn`, `navigation.headingCompass` (swing calibration only, so no
  `headingMagnetic`), `environment.outside.pressure` and `environment.inside.temperature`, all with `$source`
  `gnss-relay.imu`. The hardware test passes with `SIGNALK_URL=http://localhost:3000`.

## Pi service: first run on the laptop (2026-12-10)

The service (`compass/service/`) ran on this laptop against the real relay over WiFi, with a local
signalk-server holding three data connections: Signal K TCP to the service (2111), NMEA 0183 TCP to the
service (10110), and Signal K TCP to the relay's IMU (2104). Indoors, so the solver stayed in SEARCH (1
double difference, flag `count`; `tools/solve.py` live on the relay saw the same).

- **Works:** relay connect, NMEA pass-through (position, course and speed over ground, fix quality, satellites,
  time, satellites in view all appear in SignalK), WMM variation, status port, SIGTERM shutdown (exit 0,
  ephemerides saved and reloaded on restart). `record 1` stopped itself after 60 s and wrote base, rover,
  solutions and the relay's IMU stream (inertial about 106 Hz, magnetometer 39 Hz, pressure 9.3 Hz); `tools/solve.py`
  replays it.
- **Fixed on the way:** the LC29H's RMC sentence has empty magnetic-variation fields, and SignalK's parser
  publishes `navigation.magneticVariation = null` from it every second, overriding the service's WMM value.
  The pass-through now fills those RMC fields with the WMM value (`nmea.with_variation`), so both sources
  agree (to 0.05°, the RMC field has one decimal).
- **End-to-end test lesson:** a fake relay must send base and rover in step, epoch by epoch. Equal byte
  chunks drift the two streams more than the Pairer's 5 s apart and lose a quarter of the epochs.
- **Not verified yet:** `navigation.headingTrue` and truth lines live (needs the Q50 antennas outdoors; the
  end-to-end test covers both on the outdoor recording), and the install on the Pi itself.

## Gyro noise and the first outdoor run with the IMU (2026-12-11)

**Gyro (LSM6DSO in the relay), 1.37 h still indoors at 13.9–14.5 °C** (`tools/allan.py`):

| axis | offset °/s | noise °/s/√Hz | bias instability °/h | temperature slope °/s/°C |
|---|---|---|---|---|
| x | −0.838 | 0.0032 | 3.7 | 0.022 |
| y | −0.454 | 0.0031 | 2.1 | 0.013 |
| z | 0.445 | 0.0025 | 4.4 | −0.018 |

The offsets are driven by temperature far more than by random drift: 10 °C moves z by about 0.18 °/s. The filter's
bias random walk is therefore sized for temperature (0.0014 °/s/√s, up to 10 °C/h over ~10 min), not for the
instability; gyro noise is set at twice the measured value (0.0064 °/s/√Hz).

**Snow bank, 2 h, small patch antennas** (dataset `outdoor/2026-12-11_snowbank-imu_2h`, local only). The relay box
was taped to the rod at an odd angle (`orient x=stbd y=up`, board pitched 34–40° around the rod).
- The solver tracked 33% of epochs. True direction 49.5°, then 54.8° after the rod was knocked at 24 min: the
  gyro integrates +5.8° about vertical across the knock, the GNSS steps +5.3°. False TRACK runs at 105°, 183°,
  235° and 85–89° (93 min on, no rotation on the gyro).
- The first fusion version failed three ways, all fixed:
  1. It assumed the baseline lies exactly along the IMU's axis. Here it was tilted about 9° (crooked tape, one
     antenna lower), so gravity and GNSS disagreed on roll and the gate refused correct fixes (tilt innovation
     9.7° median, azimuth 0.7°); the filter coasted to σ 19° and window resets fired on good fixes. Now an 8th
     state learns the mount elevation (10° then 5.5° after the knock); GNSS tilt floor 2°.
  2. Every return to "tilt" (window reset, IMU gap > 0.5 s: one of 0.73 s happened) took the next fix unchecked,
     so a false fix could set the heading (the live run ended at 161°, truth about 320°). Now gaps up to 5 s are
     bridged, a reset widens the heading to 15° instead of discarding it, and a heading is only taken from scratch
     after three fixes agree within 3° through the gyro.
  3. Temperature drift of the gyro offset while coasting: covered by the noise values above; σ grows honestly.
- Replayed after the fixes: 2127 of 2290 fixes accepted (was 1767), 151 refused (the false runs among them),
  0 resets (was 7); whenever the heading would be published (σ ≤ 2°) its error against the truth segments has
  median 0.53°, 95th percentile 2.0°, maximum 3.7°.
- The IMU frame decoder was quadratic on large inputs (over 10 min for this 28 MB file in one call); it now walks
  an index (17 s).

## Gyro-aided search (phase 4, 2026-12-11)

The solver now uses the filter's predicted baseline: a narrow search window (±3° azimuth, ±6° tilt), screening of
double differences and carried integers against the prediction, and a veto on weak unaided solutions (ratio below
`xcheck_ratio`) outside the window. The unaided full search always runs first. Plan:
`docs/superpowers/plans/2026-12-11-aided-search.md`.

**12-minute outdoor set** (old settings, `ratio_min` 1.3, mask 15°), still simulated gyro:

| | true fixes tracked | false fixes tracked | false fixes reaching the filter | gyro vetoes |
|---|---|---|---|---|
| unaided | 86 | 22 | 0 (gated) | – |
| aided, gyro seeds 2, 3, 4 | 91, 91, 91 | 0, 0, 0 | 0 | 9–11 |
| aided, gyro seed 1 | 3 | 50 | 47 | 1 |

**Snow-bank set** (2 h, real relay gyro), solver rerun on the recorded receivers:

| | true fixes | false fixes reaching the filter | epochs with a published heading | error median / p95 / max |
|---|---|---|---|---|
| unaided | 2138 | 0 (151 gated) | 4200 | 0.52 / 1.96 / 3.8° |
| aided | 2759 (+185 unconfirmed) | 0 (68 gated) | 4831 | 0.49 / 1.96 / 5.0° |

*Gravity updates kept through late fixes (2026-12-18).* The filter's rewind for a late fix used to drop the
gravity updates since the fix's epoch (about 30% of them on this recording). With them replayed, the same replay
scored the same way before and after: unaided 4200 → 4203 epochs published, error unchanged; aided true fixes +5,
published 4832 → 4833, error median / p95 / max 0.49 / 1.96 / 4.99° → 0.48 / 2.01 / 4.92°, false fixes reaching
the filter still 0. The table above predates it.

*Gravity updates no longer turn the yaw while the heading is unknown (2026-12-18).* The update's Jacobian is now
exact for a boat rolling within its 1 s window, and in the tilt state it leaves world yaw alone (a consider update).
On the simulated boats single updates had turned the yaw by up to 31-64 deg, now under 0.1 deg; a large unknown
gyro bias acquires on the third fix. This recording barely rolls: unaided 4203 → 4202 published, aided unchanged.

Findings:
- **Feedback lock-in is real.** When aided fixes were fed to the filter, a wrong integer set 4–5° from the truth
  (it passes validation) dragged the filter, which moved the window, which admitted the next wrong fix: the filter
  crept from 352° to 21° in 8 minutes. Fixes produced with the prediction are now "unconfirmed" and never reach
  the filter, the truth link or the per-fix heading until the unaided search agrees within 2°.
- **Wrong integer sets sit 4–5° from the truth** on the 0.893 m baseline, so the azimuth window is ±3° (real fixes
  stayed within 2.6° of a usable prediction, p99 1.5°), and aided fits whose least-squares refinement leaves the
  window are refused. GNSS tilt wanders up to 6.2° (p99 3.3°), so the tilt window is ±6°; at ±3° 1.5% of good
  fixes were wrongly refused.
- **Screening with a wrong prediction passes about half the double differences by chance** (the 0.25-cycle floor
  is half the 0.5-cycle range), so a prediction is used only when two thirds agree.
- **Remaining gap:** a false fix that arrives before the filter has any heading cannot be vetoed (seed 1 above;
  phase-3 stacking alone does the same on `main`: tiny gyro differences flip marginal ratio tests, the first true
  tracks fail, and the false fix comes first).
- **Coasting under fast cooling:** both snow-bank maxima come at the end of long coasts with too few satellites
  (85–93 min): heading σ near the 2° publishing limit, real drift about 2.5σ. The coasting model needs a look
  (phase 2 tuning), independently of the aid.
