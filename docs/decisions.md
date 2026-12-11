# Design decisions (2026-12-10)

Decisions taken while planning the production system, with the reasoning. These are the
inputs to the solver design (sub-project 2); see `research.md` for the literature behind them.

## Deployment: algorithm on the Raspberry Pi 4, the Pico relays raw data over WiFi

Three ways of running were considered:

1. The algorithm on the Pico W, sending SignalK data directly.
2. **The Pico W relays raw receiver data to the Raspberry Pi 4, which runs the algorithm and is also the SignalK server.** ← chosen
3. This laptop, for development and debugging only. The live terminal view is used only here.

Why the Pi 4:

- It is already on board and already runs SignalK, so a self-contained Pico sensor gains nothing.
- Development (mode 3) and production run the same code; only the input address differs.
- The Pi 4 has no compute risk. The RP2040 has no FPU, and the sphere search would have had to be proven to fit in 1 s.
- Updates, logs and raw-data recordings are easy to handle on the Pi.

The cost is that the compass depends on the Pi running and on the WiFi link.

## Physical layout: receivers and Pico at the antennas, WiFi to the Pi

- The receivers and Pico W sit near the antennas, too far from the Pi for USB, so the link is **WiFi on the boat's existing network**.
- WiFi credentials live only in a gitignored `secrets.h` (or similar) on the firmware side. The repo has an example file with placeholders.
- The Pico is found by its mDNS hostname (e.g. `gnss-compass.local`); a DHCP reservation is the fallback.

## Pico firmware: C (Pico SDK, lwIP), a raw two-way TCP relay

- One TCP port per receiver (e.g. 2101 base, 2102 rover). The Pi connects to the Pico. Bytes pass through unchanged in both directions, so receiver commands still work, and RTKLIB/`nc` can read the streams for debugging.
- The Pico configures the receivers itself (`$PAIR432,1`, `$PAIR436,1`) at boot, and again if raw data stops (they forget it at power-off).
- Buffering through WiFi dropouts, automatic reconnect, a watchdog.
- Timing jitter over WiFi does not matter: the Pi pairs epochs by the GPS time inside the MSM messages.
- Leave room for a third stream later (gyro).

## Solver: Python (numpy) first, possible Rust port later

- The algorithm is still being tuned against recordings; Python is the fastest loop for that, and the existing tools/tests are Python.
- Rust remains an option for the production Pi service (one static binary, robustness) and would even allow a Pico port later.
- If ported, the Python solver is the reference: on every stored dataset, the Rust version must match its heading, roll and accept/reject decisions within tolerance.
- Keep the solver portable: plain functions with a small explicit state, and no RINEX/convbin or external tools in the main loop.

## Mounting: athwartships → heading + roll

- The rod is mounted across the boat. Output is **heading = baseline azimuth + 90° + calibration offset**, and **roll** from the baseline's tilt.
- The calibration offset (how square the rod sits) is a configuration value.

## Rates: raw data is 1 Hz, and a gyro is planned

- The LC29H(AA) raw MSM output is fixed at 1 Hz (see `findings.md`).
- Heading consumers aren't decided (display / plotter / possibly autopilot). For an autopilot, the planned **gyro** carries heading between 1 Hz GNSS updates, and each GNSS fix corrects its drift.
- The solver is designed around a per-epoch update with a clear place for gyro prediction, and does not assume 1 Hz.

## SignalK output (on the Pi)

- Delta messages to the local SignalK server: `navigation.headingTrue`, `navigation.attitude` (roll), and pass-through from the receivers' own NMEA: `navigation.position`, `navigation.courseOverGroundTrue`, `navigation.speedOverGround`.
- Units are radians and m/s, per the SignalK spec.

## Antennas: dual-band helix (ordered 2026-12-10)

The original antennas are L1-only 25 mm patches (spec: 1575 MHz ± 30 MHz, 30 dB down at ± 100 MHz). Outdoors
the L5-band signals measured 16–20 dB-Hz and never passed the 33 dB-Hz mask, so half the measurements were lost.
Ordered: two Waveshare Q50 quadrifilar helix antennas (L1/L2/L5 bands), with IPEX 1 (U.FL) to SMA pigtails.
Mount both identically, same rotation, same cable length.

## Motion and environment sensor: AltIMU-10 v6 in the relay box

Pololu AltIMU-10 v6 (LSM6DSO gyro/accelerometer, LIS3MDL magnetometer, LPS22DF barometer; I²C only). Uses:
gyro support for the GNSS heading, pitch/roll/heave for wind-sensor correction, barometric pressure, and a
backup magnetic compass. Design: [spec](superpowers/specs/2026-12-10-relay-imu-design.md).

- **On the relay Pico, not a separate node** (changed 2026-12-10): the Pico and receivers go in a box inside
  the boat with only the antennas outside on the rod, so the box can sit somewhere rigid and magnetically
  quiet. One box, one WiFi link, one firmware, and the receivers' PPS gives the motion samples GPS time.
  Earlier plan (own Pico W) dropped. Not on the Pi: it sits among wiring.
- Sensor on a 10–20 cm lead, never soldered onto the Pico (pins 16–20 sit at the WiFi end).
- The Pico streams raw samples and runs its own attitude filter; it serves its own SignalK deltas (attitude,
  rate of turn, magnetic heading, pressure). Heave and GNSS fusion run on the Pi.
- The compass calibrates itself on the Pico against true heading that the Pi service sends straight to the
  relay (GPS-timestamped `truth` lines), with a manual swing as fallback. No SignalK client on the Pico.

## Firmware updates: USB now, WiFi later

USB (BOOTSEL or a `bootsel` command on the status port). Keep the image under half the flash so an A/B
WiFi-update layout can be added later.

## Sub-projects and order

| # | Sub-project | Status |
|---|---|---|
| 1 | Data-rate check | **Done**: 1 Hz fixed |
| 2 | Heading solver (Python): decode → DD → sphere search init (Li 2018) → integer fix → phase-only tracking filter with length row (Yang 2024) → per-epoch validation | **Done** (`compass/`); retune when the dual-band antennas arrive |
| 3 | Pico WiFi relay firmware (C): shared core + `gnss_relay` | **Done**: `firmware/` ([spec](superpowers/specs/2026-12-10-pico-relay-design.md)); manual checklist pending |
| 3b | AltIMU-10 v6 in the relay: raw stream, attitude, self-calibrating compass, SignalK | **Done**: `firmware/` ([spec](superpowers/specs/2026-12-10-relay-imu-design.md)); compass calibration against truth needs a boat outing |
| 4 | Pi service: relay input, solver, SignalK heading and variation, NMEA pass-through, truth to the relay, recording on request, systemd | **Done** (laptop-tested): `compass/service/` ([spec](superpowers/specs/2026-12-10-pi-service-design.md)); first Pi install pending |
| 5 | Gyro fusion (raw IMU stream from the relay) | Phases 1–3 done and tuned on the first outdoor IMU run ([findings](findings.md)); phase 4 (aided search) next: [spec](superpowers/specs/2026-12-11-gyro-fusion-design.md) |
