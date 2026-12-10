# AltIMU-10 v6 in the relay: design (sub-project 3b)

## Purpose

Add the Pololu AltIMU-10 v6 (LSM6DSO gyro/accelerometer, LIS3MDL magnetometer, LPS22DF barometer) to the
`gnss_relay` Pico W. The box with the Pico, both receivers and the sensor sits inside the boat; only the
antennas are outside on the rod (coax runs to the box). The sensor provides:

- gyro support for the GNSS heading (fusion on the Pi, sub-project 5);
- pitch, roll and heave for correcting the wind instruments (heave computed on the Pi);
- barometric pressure for weather;
- a backup magnetic compass that calibrates itself against the GNSS true heading.

This replaces the earlier plan of a separate sensor node: one box, one WiFi link, one firmware, and the
receivers' PPS gives every motion sample GPS time.

## Scope

- **In:** wiring; sensor drivers; GPS-time timestamps via PPS; raw sample stream; on-board attitude filter;
  orientation and level trim; compass self-calibration (from Pi-supplied true heading, or a manual swing);
  SignalK delta output; settings in flash; a Python reference implementation with test vectors; tests;
  `capture.py` recording of the IMU stream; a stand-in `tools/send_truth.py`.
- **Out:** heave (Pi, from the raw stream), gyro/GNSS fusion (sub-project 5), the Pi service itself
  (sub-project 4), the magnetic-variation model (the Pi supplies variation).

## Decisions (from the design discussion)

| Topic | Decision |
|---|---|
| Where | Same Pico W as the GNSS relay, in a box inside the boat: rigidly fixed, away from steel, the engine, heavy DC cables and speakers |
| Sensor lead | 10–20 cm cable (twisted or ribbon); never soldered onto the Pico (pins 16–20 are at the WiFi end: transmit bursts of a few hundred mA would swing the compass 10–15° in Sweden's ~15 µT horizontal field) |
| Compute split | Pico streams raw samples **and** runs an attitude filter (pitch, roll, magnetic heading) so the box is useful on its own. The Pi does heave, fusion and anything needing GNSS |
| SignalK | The node serves its own deltas to SignalK (pitch, roll, rate of turn, magnetic heading, pressure). The Pi service publishes what needs GNSS |
| Compass calibration | On the Pico, fitted against true heading that the **Pi service sends directly** to the relay (`truth` lines on port 2100, GPS-timestamped). Fallback: manual swing. No SignalK client on the Pico |
| Orientation | Any of the 24 square orientations, set by status command and saved; level trim learned with a `level` command; mounting yaw learned by the calibration |
| Timing | Receiver PPS on a GPIO: all samples carry GPS time |

## Wiring

| Pico pin | GPIO | Connects to | Notes |
|---|---|---|---|
| 36 | 3V3 OUT | AltIMU VIN | Powers the sensor (a few mA). AltIMU VDD is left unconnected: it is the board's own 3.3 V rail and must never be fed while VIN is powered |
| 18 | GND | AltIMU GND | |
| 19 | GP14 | AltIMU SDA | I²C1, 400 kHz, the board's own pull-ups |
| 20 | GP15 | AltIMU SCL | I²C1 |
| 24 | GP18 | Base receiver `P` (PPS) | Rising edge = top of the GPS second; the receivers already share the Pico's ground |

VIN at 3.3 V is just below the AltIMU regulator's dropout, so its internal rail sits near 3.1–3.2 V; the chips
run from 1.7 V. The lead has four wires (pins 18, 19, 20 and 36), so not one block of consecutive pins. AltIMU header order is SCL, SDA, GND, VIN, VDD (confirmed on the user's board). The `P` pin being PPS
is assumed from the LC29H breakout's header and is verified in step 3 of the build.

## Firmware structure

New files (the relay program grows; the shared core gains a settings store):

| File | Responsibility |
|---|---|
| `core/settings.c/h` | One versioned, CRC-checked settings record in the last 4 KB flash sector (outside the lower half reserved for a future A/B update layout). Orientation, level trim, compass calibration, calibration metadata |
| `core/i2c_bus.c/h` | I²C1 setup, register read/write with timeouts, bus recovery (9 clock pulses on SCL, then a STOP) |
| `apps/gnss_relay/imu.c/h` | LSM6DSO: gyro ±500 dps, accel ±4 g, both 104 Hz into the FIFO **with the chip's timestamp** (25 µs ticks), drained each loop; LIS3MDL: ±4 gauss, 40 Hz, ultra-high-performance; LPS22DF: 10 Hz. WHO_AM_I checks at start-up |
| `apps/gnss_relay/clockfit.c/h` | PPS edge captured in a GPIO interrupt (Pico µs). With the GPS second from the base receiver's RMC sentence, fits Pico-µs → GPS time (offset + drift) and LSM6DSO ticks → Pico µs. States: `NONE`, `PICO` (no PPS: Pico clock only), `GPS` (locked) |
| `apps/gnss_relay/rawimu.c/h` | Encodes raw frames for port 2103 |
| `apps/gnss_relay/ahrs.c/h` | Mahony filter at 104 Hz: gyro integration; accelerometer correction weighted down when \|a\| differs from 1 g; magnetometer correction (heading only) once calibrated. Applies orientation, level trim and calibration |
| `apps/gnss_relay/magcal.c/h` | Heading-binned accumulation and a 12-parameter linear fit; accept/reject rules; manual swing |
| `apps/gnss_relay/skdelta.c/h` | SignalK delta JSON lines for TCP 2104 |
| `apps/gnss_relay/imu_app.c/h` | Glue: polling, timestamps, filter, calibration, streams, commands, `imu` status |
| `core/settings_flash.c/h` | Loads and saves the settings record in flash (`flash_safe_execute`) |
| `apps/gnss_relay/commands.c/h` | Parses the new status commands (`truth`, `orient`, `level`, `magcal`, `imu`) |

Pure logic (frames, timebase maths, AHRS, magcal, command parsing, settings encoding) has no SDK dependency
and is compiled into the host tests, like `ring.c` and `receiver.c`.

## Ports

| Port | Use |
|---|---|
| 2100 | Status (existing) plus the new commands |
| 2101, 2102 | GNSS receivers (unchanged) |
| **2103** | Raw IMU frames, binary, up to 3 clients, same fan-out as 2101/2102 (ring buffer per stream) |
| **2104** | SignalK deltas, up to 3 clients |
| USB CDC | Unchanged: 0 log, 1 base, 2 rover. The raw IMU stream is TCP only (a fourth CDC is not worth the descriptor churn) |

## Raw frame format (port 2103)

Little-endian. Each frame: `0xA5 0x5A`, type (u8), payload length (u8), payload, CRC-16/CCITT-FALSE over type,
length and payload.

| Type | Payload | Rate |
|---|---|---|
| 1 inertial | `t` (i64 GPS µs since GPS epoch, or Pico µs if flagged), flags (u8), gyro xyz (3 × i16, raw counts), accel xyz (3 × i16) | 104 Hz |
| 2 magnetic | `t`, flags, mag xyz (3 × i16) | 40 Hz |
| 3 pressure | `t`, flags, pressure (u32, raw, hPa × 4096), temperature (i16, 0.01 °C) | 10 Hz |
| 4 time | `t`, state (u8), PPS count (u32), offset (i32 µs), drift (i32 ppb), last PPS jitter (u16 µs) | 1 Hz |
| 5 config | Scale factors, orientation, calibration in use (so recordings are self-describing) | Every 10 s and on change |

Flags bit 0 = timestamp on Pico clock (no GPS lock). Raw counts plus the config frame keep recordings exact;
scale factors are applied by the reader.

## Behaviour

**Start-up:** wait 20 ms after boot, check the three WHO_AM_I values, soft-reset and configure the chips, load
settings. A missing or failing sensor never stops the GNSS relay: retry with backoff (1 s up to 60 s), each
retry with bus recovery and a soft reset of each chip; `imu` status shows the state. The sensor is powered
from 3V3 OUT, so the firmware cannot power-cycle it; a sensor that stays stuck needs a power cycle of the box.

**Timing:** each PPS edge is labelled by the base receiver's next `$G?RMC` sentence (UTC date and time + 18
leap seconds = GPS seconds; it arrives within a second of the edge it names). Offset and
drift from a running fit over the last 16 pulses; a pulse more than 200 µs off the prediction is ignored.
No PPS for 3 s: state `PICO`, samples flagged, timestamps continue from the last fit.

**Attitude filter (Mahony):** Kp and Ki tuned in the Python reference; accelerometer weight scaled by
`max(0, 1 − |‖a‖ − 1 g| / 0.2 g)`; magnetometer used for heading only (projected onto the horizontal), and
only when calibrated. Known limit: sustained turns bias roll a few degrees (centripetal acceleration); the
node's attitude is backup grade, the Pi's fusion is the better one.

**Orientation and level:** `orient x=fwd z=down` (any square combination) is stored; `level` averages the
accelerometer for 10 s while the gyro shows less than 0.5 °/s and stores the pitch/roll trim (rejected if
moving).

**Compass calibration:**
- Model: `m_raw = A · R(ψ_mag, pitch, roll)ᵀ · (cos dip, 0, sin dip) + b`, with `A` (3×3: soft iron, scale
  and mounting yaw) and `b` (hard iron), 12 numbers, plus the dip angle. `ψ_mag` comes from truth, pitch and
  roll from the attitude filter. For a fixed dip the fit is linear (A and b, 12 unknowns), so the dip is
  found by a golden-section search over 0–89°, each step an O(1) solve from running sums. A small ridge
  term pulls towards the current calibration (or 0.5·I, b = 0 when there is none). With small tilts A's
  z-column, b_z and the dip are poorly separated, but the heading within the tilt range seen stays correct.
- Use: given `m_raw`, pitch and roll, the heading is the `ψ` that best fits the model (closed form after
  removing `b` and applying `A⁻¹`).
- Truth: `truth <tow_ms> <heading_deg> <sigma_deg> <variation_deg>` lines (GPS time of week in ms, as the
  solver reports it; the relay resolves the week from its own GPS time) from the Pi, sent once per second
  only while its solver is tracking with fixed integers. The node pairs each with the magnetometer and
  attitude samples at that GPS time, so it's not "roughly now". Magnetic heading truth = true heading −
  variation.
- Sample filter: rate of turn < 3 °/s, pitch and roll steady (change < 1° over 2 s), `sigma` < 1°, truth
  less than 2 s old.
- Accumulation in twelve 30° heading bins, at most 32 stored samples per bin (newest replace oldest, about
  18 KB in total), so long straight runs can't swamp the fit. A bin counts as filled at 4 samples.
- Accept: at least 8 of 12 bins filled and residual < 1.5° RMS. The accepted calibration is written to
  flash and used immediately.
- Monitoring: residual of fresh truth against the active calibration; above 3° RMS over 10 minutes → status
  `recalibrating` and bins restart.
- Manual swing (`magcal swing`): collects magnetometer samples through ≥ 360° of rotation (gyro-integrated),
  fits a horizontal ellipse (hard iron x/y, soft-iron x/y scale). Cannot learn mounting yaw, variation or
  vertical errors; marked as such, and a later truth calibration replaces it.
- `magcal reset` clears to uncalibrated.

**SignalK (port 2104):** newline-delimited delta messages with `$source` `gnss-relay.imu`, SI units:

| Path | Rate | Note |
|---|---|---|
| `navigation.attitude` (`roll`, `pitch`; `yaw` null) | 10 Hz | |
| `navigation.rateOfTurn` | 10 Hz | |
| `navigation.headingMagnetic` | 10 Hz | Only when calibrated with truth; after a swing-only calibration or uncalibrated: `navigation.headingCompass` |
| `environment.outside.pressure` | 1 Hz | A cabin isn't sealed |
| `environment.inside.temperature` | 0.1 Hz | Sensor temperature, warm |

Set-up in SignalK: add a data connection, type "Signal K", TCP client, the relay's host, port 2104. Source
priority decides between this attitude and the Pi's GNSS attitude.

**Status (`imu`):**
```
imu ok  gyro 104.0 Hz  mag 40.0 Hz  baro 10.0 Hz  restarts 0
time GPS  pps 3612  jitter 3 us  drift -12.4 ppm
orient x=fwd z=down  level pitch -0.8 roll 1.2
magcal truth  bins 10/12  rms 0.9 deg  saved 2026-12-12  dip 72.1
```

## Python reference (`compass/imu/`)

- `frames.py`: decoder for the raw frames (used on the Pi for recording, replay and fusion later).
- `ahrs.py`, `magcal.py`: the same algorithms as the firmware, in numpy.
- `sim.py`: a simulated boat (turns, roll, pitch, waves), with a given mounting, hard and soft iron, noise,
  dip and variation, producing raw frames and truth lines.
- `tools/make_imu_vectors.py` writes `tests/vectors/*.csv` (inputs and expected outputs), which are
  committed; the C host tests read them.

## Testing

**Python:** on the simulator, the calibration recovers hard and soft iron and mounting yaw, with heading error
< 1° RMS; it rejects data with only 6 bins; the Mahony filter's steady pitch and roll are within 0.2° of truth
when still.

**Host (C):** frame encoding and CRC; timebase (simulated PPS with 20 ppm drift, jitter and a missing
pulse: timestamps within 10 µs); AHRS and magcal match the Python vectors (heading within 0.1°, calibration
numbers within 1e-3 relative); command parsing; settings encode/decode including bad CRC and old version.

**Hardware** (`tests/test_relay_imu_hw.py`, gated on `GNSS_RELAY_HOST`):
1. `imu` status shows all three chips.
2. Stream rates 104/40/10 Hz within 2%, CRCs valid.
3. PPS: state `GPS` within 10 s of start, jitter < 50 µs.
4. Still board: pitch and roll from SignalK deltas steady within 0.2° over 60 s.
5. SignalK: a local `signalk-server` (Docker or npm) with a TCP data connection to the relay shows the paths
   in its REST API with the right units.
6. `truth` lines accepted; `imu` status shows bins filling.

**Manual:** desk rotation through 360° for `magcal swing`; `orient` and `level` with the board on its side.

## Build order

1. Python reference and test vectors.
2. Settings store, I²C bus, sensor drivers, raw stream on 2103, `imu` status.
3. PPS timebase (confirms the `P` pin is PPS).
4. AHRS, orientation and level, SignalK on 2104.
5. Magnetic calibration in C, `truth` and `magcal` commands.
6. `capture.py --imu tcp://host:2103`; `tools/send_truth.py` (solver over the relay streams, sends `truth`
   lines), a stand-in until the Pi service exists.

## Later

- Gyro fusion on the Pi (sub-project 5): heading between GNSS epochs, better roll in turns.
- Heave on the Pi from the raw stream, moved to the masthead with the measured lever arm.
- A WiFi firmware-update path (shared with the relay).
