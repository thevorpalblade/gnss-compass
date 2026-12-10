# Datasets

Each dataset is a folder containing:

- `base.rtcm3`: raw log of receiver #1. This is RTCM3 MSM7 and ephemeris with NMEA interleaved, exactly as it came off the serial port.
- `rover.rtcm3`: raw log of receiver #2, in the same format.
- `meta.json`: setup, UTC span, baseline length, truth (if known), expected results and the reasons it's a hard case.

Folders are named `<date>_<setup>_<length>`. Derived files (RINEX and solutions) go to the
matching path under `build/` and are never stored here.

## Categories

| Folder | Purpose |
|---|---|
| `outdoor/` | Open sky, with heading truth. These are the accuracy references |
| `indoor-hard/` | Indoors at windows: weak signals, cold starts, false fixes. A correct solver must **decline** to give a heading here |
| `single/` | Single-receiver protocol samples, used as decoder test vectors |

## Current sets (2026-12-09/10, 0.893 m rod, LC29H(AA) firmware LC29HAANR11A05S)

| Dataset | Length | Notes |
|---|---|---|
| `outdoor/…_static-north_12min` | 12 min | **Main reference.** Good until 17:21 (`afm.py` gives 352.7° ± 2.0°), then degraded: both receivers lose 3–4 dB and slip more, so `afm.py` declines |
| `outdoor/…_static-north_2min` | 2 min | Same placement |
| `outdoor/…_static-north_1min-partial` | 1 min | Same placement; the recording was cut short |
| `outdoor/…_static-north_30s` | 30 s | Quick test sample |
| `indoor-hard/…_window_rover-cold-start_10min` | 10 min | Rover cold start with a bogus time-of-week; about 4 common satellites |
| `indoor-hard/…_windows_7min-truncated` | 7.5 min | 10–13 dB SNR mismatch between the antennas; RTKLIB produces false fixes at 4.18 m |
| `indoor-hard/…_big-window_3min` (2026-12-10) | 3 min | Big window: 25 common satellites but only about 2 clean ones per epoch, 41–47% slips. `afm.py` declines |
| `indoor-hard/…_big-window-moved_3min` (2026-12-10) | 3 min | Moved slightly; worse: 58–65% slips, under 1 clean satellite per epoch |
| `indoor-hard/…_big-window_56min` (2026-12-10) | 56 min | Long run at the big window (placement inferred): about 25 common satellites, 1.8 clean per epoch (max 6), 47–55% slips. `afm.py` declines in every window. Starts with a stale buffered GGA |
| `single/…_first-msm7_1min` | 1 min | The first MSM7 capture, from one receiver |

## Adding a dataset

1. Record with `tools/capture.py OUT SECONDS --base … --rover …`, or keep a `build/live/<ts>` folder from `tools/run_live.sh`.
2. Fill in `meta.json`: environment, `truth.heading_deg` and how you measured it, and the baseline.
3. Move the folder into the right category, and add a test to `tests/test_datasets.py` if it covers a new behaviour.
