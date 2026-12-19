# GPS compass

A dual-antenna GNSS compass built from two Quectel **LC29H(AA)** receivers. The receivers
stream raw carrier-phase measurements (RTCM3 MSM7). Heading and pitch come from the vector
between the two antennas, which sit 0.893 m apart on a rigid rod.

**Status (2026-12-09):** the outdoor heading is solved offline with `tools/afm.py`:
**352.7° ± 2.0°**, confirmed (the rod pointed roughly north). RTKLIB's moving-baseline mode
was about 40° off on the same data, so `afm.py` is the method to build on. For why, see
[docs/findings.md](docs/findings.md); for how this compares with the literature, see [docs/research.md](docs/research.md).

## Layout

| Path | What |
|---|---|
| `data/` | Recorded datasets: `base.rtcm3` + `rover.rtcm3` + `meta.json` each. See [data/README.md](data/README.md) |
| `tools/` | Capture, preparation, heading solvers and the live display |
| `config/` | RTKLIB configs (post-processing, live template) |
| `tests/` | Regression tests run on the datasets |
| `docs/` | Findings and hardware notes |
| `scripts/build_rtklib.sh` | Builds the pinned rtklibexplorer RTKLIB into `third_party/` (gitignored) |
| `build/` | Derived output (RINEX, solutions). Gitignored, so delete it freely |

## Setup

```sh
scripts/build_rtklib.sh                 # convbin, rnx2rtkp, str2str, rtkrcv
pip install -r requirements.txt         # or your distro's packages
python3 -m pytest -q                    # about 30 s, in parallel (pytest-xdist)
python3 -m pytest -q --runslow          # also the slow ones: about 1 min, or about 8 min after a change to the
                                        # Python (their reference files are cached in build/; needs data/)
python3 -m pytest -n 0 -s tests/...     # one worker, to see a test's printed output
```

## Common tasks

```sh
# Heading solver (compass/): replay a dataset; summary + per-epoch JSONL in build/solve/
tools/solve.py data/outdoor/2026-12-09_static-north_12min

# Heading solver live (serial or tcp://host:port)
tools/solve.py --base serial:///dev/ttyACM2 --rover serial:///dev/ttyACM3

# Windowed AFM reference (the first method that worked; kept for comparison)
tools/afm.py data/outdoor/2026-12-09_static-north_12min

# RTKLIB moving-baseline on the same data, for comparison
tools/rtklib_movingbase.sh data/outdoor/2026-12-09_static-north_12min

# Relay firmware (Pico W): build, then flash build/firmware/gnss_relay.uf2 (docs/hardware.md)
scripts/build_firmware.sh
scripts/test_firmware.sh            # host unit tests of the firmware logic
tools/solve.py --base tcp://RELAY_IP:2101 --rover tcp://RELAY_IP:2102
tools/capture.py build/new-run 600 --base tcp://RELAY_IP:2101 --rover tcp://RELAY_IP:2102 --note "..."
GNSS_RELAY_HOST=RELAY_IP python3 -m pytest tests/test_relay_hw.py -v -p no:asyncio   # relay hardware tests

# Relay IMU: record its raw stream too, feed it GNSS truth, hardware tests
tools/capture.py build/new-run 600 --base tcp://RELAY_IP:2101 --rover tcp://RELAY_IP:2102 --imu tcp://RELAY_IP:2103
tools/send_truth.py --relay RELAY_IP --variation DEG     # stand-in for the Pi service; DEG = magnetic variation
GNSS_RELAY_HOST=RELAY_IP python3 -m pytest tests/test_relay_imu_hw.py -v -p no:asyncio
python3 tools/make_imu_vectors.py   # after changing compass/imu: regenerate the C test vectors

# Flash without the BOOTSEL button (1200-baud touch on the USB log port, then the RPI-RP2 drive)
scripts/flash_firmware.sh build/firmware/gnss_relay.uf2

# Pico solver experiment (branch feature/pico-fusion): the C pipeline (raw bytes -> heading) against the Python
# on the recordings, and its timing on the Pico (scripts/test_firmware.sh covers the synthetic streams)
.venv/bin/python -m pytest tests/test_fx_search.py tests/test_fx_solver.py --runslow -n 0 -v -s -p no:asyncio
scripts/flash_firmware.sh build/firmware/search_bench.uf2   # then read its USB serial port; flash gnss_relay.uf2 back
.venv/bin/python -m pytest tests/test_fx_chain.py --runslow -n 0 -v -s -p no:asyncio   # the whole chain vs the truth

# The heading on the relay itself (core 1): its status, and a capture to compare with a host replay
printf 'compass\n' | nc -q 2 RELAY_IP 2100
tools/capture.py build/pico-run 600 --base tcp://RELAY_IP:2101 --rover tcp://RELAY_IP:2102 \
    --imu tcp://RELAY_IP:2103 --sk tcp://RELAY_IP:2104
tools/compare_pico.py build/pico-run

# Check one receiver: firmware, MSM7 enable, RTCM summary
tools/msm_probe.py /dev/ttyACM2 20

# Record a new dataset (ports change after replugging; check `ls /dev/ttyACM*`)
tools/capture.py build/new-run 600 --base /dev/ttyACM2 --rover /dev/ttyACM3 --note "outdoor, rod pointing ..."

# Live heading view on the laptop (or replay a dataset: compass_view.py DATASET --speed 10)
tools/compass_view.py --base serial:///dev/ttyACM2 --rover serial:///dev/ttyACM3

# Live RTKLIB moving-baseline (old comparison path)
tools/run_live.sh ttyACM2 ttyACM3

# Carrier-phase quality check: slips and double-difference drift
tools/dd_check.py build/<dataset>/base.obs build/<dataset>/rover.obs G

# Pi service (runs on the Pi; on this laptop for testing): docs/pi-service.md
python3 -m compass.service --config deploy/gnss-compass.example.toml --state-dir build/service
printf 'status\n' | nc localhost 2110
```

Heading convention: the direction **from the base antenna to the rover antenna**, in degrees true. Pitch is positive when the rover end is higher.
