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

## Sub-projects and order

| # | Sub-project | Status |
|---|---|---|
| 1 | Data-rate check | **Done**: 1 Hz fixed |
| 2 | Heading solver (Python): decode → DD → sphere search init (Li 2018) → integer fix → phase-only tracking filter with length row (Yang 2024) → per-epoch validation | **Next**: design |
| 3 | Pico WiFi relay firmware (C) | After or parallel to 2 |
| 4 | Pi service: TCP input, solver, SignalK deltas, rolling raw log, systemd | After 2 and 3 |
| 5 | Gyro fusion | Later |
