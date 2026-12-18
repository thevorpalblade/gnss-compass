# Pico fusion phase 5: the heading chain on core 1 of the relay

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `gnss_relay` computes the GNSS + gyro heading itself on core 1 and publishes it as SignalK on port 2104,
alongside everything it does today, unchanged.

**Architecture:** core 0 keeps the relay loop. Core 1 runs the C chain of phases 1–4 (`fx_compass` + `fx_fusion`).
- **Receiver bytes:** core 1 reads the two receiver rings core 0 already fills, with its own cursors (the rings are
  single-producer, many-consumer; RP2040 RAM has no caches). No copy, no queue.
- **IMU samples and speed:** core 0 pushes them into a `queue_t` (pico_util, safe across cores) from `on_inertial` and
  from each RMC sentence.
- **Results:** core 1 pushes small result records into a second `queue_t`; core 0 formats the SignalK lines into the
  existing SignalK ring (that ring has one producer, core 0, and must keep it).
- **The glue is host-testable:** a new `fx_node` module owns the chain, the aid wiring and the publish rule (the
  Python service's, `compass/service/app.py`). `test_chain` drives `fx_node`, so the end-to-end score covers the code
  that runs on the Pico.

**Tech Stack:** C11, Pico SDK (pico_multicore, pico_util queue), the host test harness (`scripts/test_firmware.sh`),
pytest.

**Spec:** `docs/superpowers/specs/2026-12-17-pico-fusion-design.md` (phase 5).

## Global Constraints

- The repo is public: never commit `data/` recordings, coordinates or WiFi names. Vectors made from recordings go under `build/` only.
- The relay's existing behaviour (ports 2100–2104, USB CDC, IMU, magcal, flash settings, the 1200-baud BOOTSEL) must not change.
- Core 1 calls no libc that touches global state (no printf, malloc, strtod); it formats nothing. Core 0 does all output.
- The SignalK ring has one producer: core 0.
- SignalK source for the Pico's heading: `gnss-relay.compass` (the Python service is `gnss-compass`; both can run at once).
- Mount for now, compile-time in `config.h`: rover starboard, baseline 0.893 m, heading offset 0 (the rig of the snow-bank recording). Persistent settings come later.
- RAM: measure heap headroom on the device before calling a task done; the relay uses malloc (lwIP `MEM_LIBC_MALLOC`).
- Commit messages end with the two attribution lines.

## RAM and stack budget (from the current builds)

| | |
|---|---|
| Relay static RAM now | 145.4 kB (bss 138.4 kB + SDK) of the 256 kB main RAM; the rest is heap |
| Fusion static RAM (one `fx_compass_t`, search sums, tables, `fxu_t`, filter scratch) | about 91 kB |
| Heap left for lwIP and the WiFi driver | about 19 kB (now 50 kB) |
| Core 1 stack, worst chain (GCC `-fstack-usage`: `fx_decode_msm7` 2.1 kB, rotated surface 1.3 kB, solver 0.8 kB, ...) | est. 5–6 kB; the SDK reserves 2 kB |

So core 1 gets its own painted 8 kB stack (measured, then shrunk), and the heap's low-water mark is reported by the
`compass` status command.

**As built:** an 8 kB stack in main RAM left only 9.4 kB of heap. Instead, core 1 runs on all 4 kB of scratch X
(`PICO_CORE1_STACK_SIZE=0x1000`, painted between `__StackOneBottom` and `__StackOneTop`). That needed the filter's
`flush` scratch and the search's per-satellite arrays to be static, and the gravity update kept out of line; then the
deepest path from GCC's call graph (`-fcallgraph-info=su`, indirect calls resolved by hand) is 3.26 kB (the epoch step
through the aid's prediction), and MSM decoding 2.4 kB (measured: 2,376 B with the receivers running indoors). Heap:
14.5 kB. The call graph also showed `strtod` (newlib: allocates, keeps state) reachable from core 1, in the NMEA
parsing; it is replaced by `fx_parse_num`, exact against strtod (200,000 random NMEA-shaped numbers). `snprintf` is the
SDK's wrapped one: no state, no malloc. The status is also written to the USB log once a minute. If the heap is too tight the trims noted in the spec come first (ephemeris slots 96 → 64,
tracker tables).

---

### Task 1: `fx_node`, the chain's glue, host-tested

**Files:**
- Create: `firmware/fusion/fx_node.h`, `firmware/fusion/fx_node.c`
- Modify: `firmware/tests/test_chain.c` (drive `fx_node` instead of wiring `fx_compass`/`fx_fusion` itself)
- Modify: `scripts/test_firmware.sh`, `firmware/CMakeLists.txt` (add `fx_node.c`)
- Modify: `tools/make_chain_vectors.py` (score what the service publishes, Task 1 step 1)

**Interfaces:**
- Produces:
  ```c
  typedef struct {
      int starboard;                 /* rover on the starboard side */
      double baseline_m, heading_offset_deg;
  } fxn_mount_t;

  enum { FXN_FIX = 1, FXN_HEADING = 2 };
  typedef struct {
      uint8_t kind;                  /* FXN_FIX: once per epoch; FXN_HEADING: a heading to publish */
      uint8_t state;                 /* fx_state_t of the epoch (FIX) */
      uint8_t fused;                 /* HEADING: from the filter (1) or the solver alone (0) */
      uint8_t accepted;              /* FIX: the filter accepted it */
      int32_t tow_ms;                /* FIX: the epoch */
      float heading_deg, sigma_deg;  /* HEADING */
  } fxn_out_t;
  typedef void (*fxn_out_fn)(void *ctx, const fxn_out_t *o);

  void fxn_init(fxn_t *n, const fxn_mount_t *m, fxn_out_fn out, void *ctx);
  void fxn_imu(fxn_t *n, const fx_imu_t *s);              /* GPS-timed samples only */
  void fxn_speed(fxn_t *n, double mps);
  void fxn_bytes(fxn_t *n, int role, const uint8_t *d, int len);   /* role 0 base, 1 rover */
  ```
- `fxn_t` holds `fx_compass_t comp; fxu_t fu; fx_aid_t aid; int64_t next_pub_us;` and counters
  (`epochs, fixes_fed, published`).
- Publish rule (`compass/service/app.py` `on_epoch` and `publish_fused`):
  - After each epoch: if the epoch is TRACK with a fix, there is no fused heading, and the fix is not held
    (gated by the filter, or flagged `unconfirmed`): a HEADING with `fused = 0`, the solver's heading.
  - Every 0.1 s of IMU time (`fxn_imu`), while `fxu_heading` gives one: a HEADING with `fused = 1`.

- [x] **Step 1: The Python reference counts what the service publishes.** In `make_chain_vectors.py` add the
  service's rule to `Score`: count `pub_solver` (epochs where the service would send the solver's heading) and
  `pub_fused` (10 Hz ticks of IMU time with a fused heading), and add both to the `py,` line. Rerun the generator.
- [x] **Step 2: Change `test_chain.c` to use `fx_node`** (the failing step: `fx_node.h` does not exist). Score fixes
  from FIX records and the published heading from HEADING records; check `pub_solver` and `pub_fused` against the
  Python's within 2%.
- [x] **Step 3: Run `scripts/test_firmware.sh`**: expect the build to fail on the missing `fx_node.h`.
- [x] **Step 4: Write `fx_node.c`**: move the wiring from `test_chain.c` (`paired`, `got_epoch`, the aid only while
  `fxu_has_aid`) into it, plus the publish rule. `fx_compass_init` gets the mount via `fx_cfg_default` and the three
  fields.
- [x] **Step 5: Run `scripts/test_firmware.sh` and `pytest tests/test_fx_chain.py`**: expect PASS, with the same fix
  counts as before (2,747 true, 0 false fed) and the published counts within 2% of the Python's.
- [x] **Step 6: Commit** "Firmware: fx_node, the chain's glue as the relay will run it".

### Task 2: speed from the RMC, host-tested

**Files:**
- Modify: `firmware/apps/gnss_relay/receiver.c/.h` (`rmc_speed_mps`)
- Test: `firmware/tests/test_core.c`

**Interfaces:**
- Produces: `bool rmc_speed_mps(const char *rmc, double *mps);` — false when the sentence is invalid, has no fix
  (status not `A`) or no speed field. Knots × 1852/3600. Matches `compass/service/nmea.py` `rmc_speed_mps`, which does not check the checksum; the C does (as `rmc_gps_seconds`), since core 0 sees raw bytes.

- [x] **Step 1: Failing tests** in `test_core.c`: the RMC of `tests/test_fusion_service.py::test_rmc_speed` (10.0 kn → 5.1444 m/s); status `V` → false; empty
  speed → false; a GGA → false; bad checksum → false.
- [x] **Step 2: Run** `scripts/test_firmware.sh`: expect a build failure (undeclared function).
- [x] **Step 3: Implement** with the existing RMC field splitter in `receiver.c` (`rmc_gps_seconds` uses it).
- [x] **Step 4: Run**: expect PASS.
- [x] **Step 5: Commit** "Relay: speed over ground from the RMC".

### Task 3: core 1 in the relay

**Files:**
- Create: `firmware/apps/gnss_relay/compass_core.h`, `firmware/apps/gnss_relay/compass_core.c`
- Modify: `firmware/apps/gnss_relay/main.c` (start core 1, give it the rings, pop results, status command)
- Modify: `firmware/apps/gnss_relay/imu_app.c` (push GPS-timed samples to core 1)
- Modify: `firmware/apps/gnss_relay/skdelta.c/.h` (`sk_heading_true`)
- Modify: `firmware/apps/gnss_relay/config.h` (mount, queue sizes, stack size)
- Modify: `firmware/CMakeLists.txt` (`gnss_relay` links `fx_fusion pico_multicore pico_util`)
- Test: `firmware/tests/test_imu.c` (it holds the skdelta tests) for `sk_heading_true`

**Interfaces:**
- Consumes: `fxn_*` (Task 1), `rmc_speed_mps` (Task 2), `ring_t` cursors (`ring_sync`, `ring_peek`).
- Produces:
  ```c
  void cc_start(ring_t *base, ring_t *rover);                 /* core 0, once, before WiFi */
  void cc_imu(int64_t t_us, const float g[3], const float a[3]);   /* core 0, from on_inertial; never blocks */
  void cc_speed(double mps);                                  /* core 0 */
  bool cc_pop(fxn_out_t *o);                                  /* core 0, in the loop */
  void cc_status(char *out, size_t cap);                      /* core 0: the "compass" command */
  size_t sk_heading_true(char *out, size_t cap, float rad);   /* $source gnss-relay.compass */
  ```
- Core 1 loop: drain the input queue (IMU and speed messages, tagged), then for each ring `ring_sync` (count lost
  bytes) and `ring_peek` in 512-byte pieces into `fxn_bytes`; push outputs; update a heartbeat and the timing
  statistics (worst epoch step, worst IMU step, queue high-water, lost bytes, dropped IMU samples).
- Core 1 calls `flash_safe_execute_core_init()` first, so the settings save on core 0 still works.
- Its stack: `multicore_launch_core1_with_stack` with a static 8 kB array, painted with a pattern; `cc_status`
  reports the deepest use.
- The input queue holds 64 messages (0.6 s of IMU at 104 Hz: 3× the worst 185 ms step). A full queue drops the
  sample and counts it (`queue_try_add`); core 0 never blocks.

- [x] **Step 1: Failing test for `sk_heading_true`** (wraps into 0..2π, 5 decimals, source `gnss-relay.compass`).
- [x] **Step 2: Implement it; run the host tests**: PASS.
- [x] **Step 3: Write `compass_core.c`** as above, and the main.c / imu_app.c hooks: `cc_imu` only when the sample's
  flags have no `RAW_FLAG_PICO_TIME` (as the Python's `ImuStream` drops them); `cc_speed` when `rx[0].rmc_new`;
  each loop pass pops results: HEADING → `sk_heading_true` into the SignalK ring.
- [x] **Step 4: Build** `scripts/build_firmware.sh`: no warnings. Record `arm-none-eabi-size` and `__end__` (heap
  start) for the spec.
- [x] **Step 5: Commit** "Relay: the heading chain on core 1".

### Task 4: on the hardware

Needs the relay on WiFi with both receivers running and a sky view; the user sets that up.

- [ ] **Step 1: Flash** with `scripts/flash_firmware.sh` (1200-baud reboot, no button).
- [ ] **Step 2: The relay is unchanged:** `pytest tests/test_relay_hw.py tests/test_relay_imu_hw.py` pass.
- [ ] **Step 3: `compass` status** after 10 minutes: heap low-water, core 1 stack high-water, worst step times, queue
  high-water, lost bytes 0, dropped samples 0, epochs counted at 1 Hz, state and heading.
- [ ] **Step 4: Shrink the core 1 stack** to the measured high-water plus 1 kB (rounded up to 512 bytes); rebuild,
  reflash, recheck. Commit.
- [ ] **Step 5: Compare with the host:** record with `tools/capture.py --sk tcp://gnss-compass.local:2104` (Task 5),
  then replay the recording through `test_chain` and compare the Pico's published headings with the host C's, epoch
  by epoch. The bytes are the same; the IMU differs only by the relay's float conversion, so the fused headings should
  agree within about 0.1° and the states nearly everywhere.

### Task 5: record the Pico's SignalK in captures

**Files:**
- Modify: `tools/capture.py` (`--sk tcp://relay:2104` records `sk.jsonl`, each line with its arrival time)
- Create: `tools/compare_pico.py` (the Pico's `gnss-relay.compass` headings against a host replay of the same recording)
- Test: `tests/test_capture_tcp.py` (the new option, with a local TCP server as the existing tests do), and
  `tests/test_compare_pico.py` (a fake capture: the snow-bank recording with the host's own headings as sk.log)

- [x] **Step 1: Failing test** for `--sk` writing `sk.jsonl`.
- [x] **Step 2: Implement; run**: PASS. Commit.
- [x] **Step 3: `compare_pico.py`**: runs `test_chain --dump` (an option added here: one line per published heading,
  with its tow) on the recording and matches the Pico's lines by time; prints agreement statistics.

### Task 6: docs

- [ ] Spec: phase 5 results (RAM, heap, stack, timings, the comparison). README: the new SignalK source and the
  `compass` command. `docs/hardware.md`: the mount constants and where to change them.
- [ ] Commit.
