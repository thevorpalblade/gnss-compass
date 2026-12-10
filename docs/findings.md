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
