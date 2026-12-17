# Pico fusion, phase 2 (least squares, tracker and solver in C): implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The rest of the unaided heading solver in C: `compass.lsq.solve_baseline`, `compass.validate.check`,
`compass.track.Tracker` and the `compass.solver.Solver` state machine (SEARCH, TRACK, HOLD, agreement,
cross-check, hold timeout), producing the same Solutions as the Python from the same double differences.

**Architecture:** Pure C in `firmware/fusion/` beside the phase 1 search (`fx_lsq.c`, `fx_track.c`, `fx_solver.c`;
`fx_cfg.h` and `fx_dd.h` carry `Config` and `DDSet`). The solver takes the search ranking through a function
pointer, so the host tests can replay the Python's ranking for every search call: then every Solution must match
the Python exactly (the search itself is checked by phase 1). A second mode uses the C's own search: the two
solvers then part ways at near-ties, so both are scored against the dataset's truth (`meta.json`).
`tools/make_solver_vectors.py` captures `Solver.step` (each epoch's `form_dd` output, the rankings asked for, the
Solution); the Pico benchmark runs a synthetic scenario through the solver on the device.

**Tech Stack:** C11 (host: cc with ASan/UBSan; device: Pico SDK 2.3.1), Python 3.11 + numpy, pytest.

**Spec:** `docs/superpowers/specs/2026-12-17-pico-fusion-design.md` (phase 2).

**How this plan was made:** unlike phase 1, the code below was drafted and run before the plan was written (the
port is a transliteration and the test design depended on what the data showed), then the plan was assembled
from the verified files. The findings that shaped it are under "Found while drafting".

## Global Constraints

- Public repo: never commit `data/` recordings, coordinates or WiFi details. Dataset vectors go under `build/`
  only; `tools/make_solver_vectors.py --dataset` refuses any other output path. Committed vectors are synthetic.
- No change to the Python solver.
- Python semantics kept where they decide something: `round` is round-half-even (`nearbyint`); `max` and `argmax`
  take the first of equals; `%` on negative numbers wraps to positive; groups are visited in sorted
  (system, frequency) order; a failed track step reports TRACK but leaves the solver's state as it was.
- Static RAM for search + solver on the Pico: under 60 KB.
- Commit messages end with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01AgQoQvwEu5UVUzGC6vH8ns
  ```

## Found while drafting

- **Exactness needs the search injected.** On the 12 min dataset the Python fixes once, because three epochs in a
  row pass the ratio test; the middle one passes with ratio 1.5037 against `ratio_min` 1.5. The C's fixed-point
  ratio for that epoch falls just under, its agreement restarts, and on that recording it never fixes. Not a
  porting error: the same coin toss as phase 1's near-ties. Hence the replay mode (exact) and the scored mode.
- **Compare with the truth, not with each other.** After such a parting, both solvers track with their own refix
  history and differ by up to 1.5 deg while both are right; the snowbank recording's `meta.json` has truth
  segments (49.5 deg, then 54.8 deg after the rod was knocked, +-2 deg), and the Python has known false fixes there
  (105, 183, 235 deg), which also ruled out a median of the Python's headings as the reference.

---

### Task 1: Least squares, tracker and solver in C, exact on synthetic scenarios

**Files:**
- Create: `firmware/fusion/fx_cfg.h`, `fx_dd.h`, `fx_lsq.h`, `fx_lsq.c`, `fx_track.h`, `fx_track.c`, `fx_solver.h`, `fx_solver.c`
- Create: `tools/make_solver_vectors.py`, `tests/vectors/lsq_cases.csv`, `tests/vectors/solver_cases.csv` (generated)
- Create: `firmware/tests/test_solver.c`
- Modify: `scripts/test_firmware.sh`, `firmware/CMakeLists.txt` (`fx_fusion` sources)

**Interfaces:**
- Consumes: `fxs_init`, `fxs_search`, `fxs_cell_unit`, `fxs_epoch_t`, `FXS_*` (phase 1);
  `tools/make_search_vectors.expected` (the Python ranking of a stack); `tests/synth.py`.
- Produces:
  - `int fxl_solve(int n, const double a[][3], const double *y, double L, double sigma_phase, double sigma_len, const double *b0, fxl_fit_t *out)`
  - `void fxt_init/fxt_reset/fxt_start/fxt_step`, `void fxt_check(cfg, fit, systems, min_dd, sep, out, cap)`
  - `void fx_cfg_default(fx_cfg_t *)`, `void fx_solver_init(fx_solver_t *, const fx_cfg_t *)`,
    `void fx_solver_reset(fx_solver_t *)`, `void fx_solver_step(fx_solver_t *, int32_t tow_ms, const fxd_t *dd_or_NULL, fx_solution_t *out)`;
    `fx_solver_t.search` / `.search_ctx` replace the ranking (tests).
  - `fx_solution_t.flags`: `Solution.flags` joined by `;` (items may contain commas, as `refixed:G06,G07`).
  - Vector formats: in the docstring of `tools/make_solver_vectors.py`.

- [ ] **Step 1: Write the vector generator** (`tools/make_solver_vectors.py`, below) and run it:
  `.venv/bin/python tools/make_solver_vectors.py`. Expected: 24 `lsq` cases and 137 `sol` lines in 7 scenarios.
- [ ] **Step 2: Write the C test** (`firmware/tests/test_solver.c`, below) and add it to `scripts/test_firmware.sh`
  (build line after `test_search`, and run `"$OUT/test_solver"` last). Run `scripts/test_firmware.sh`: fails to
  compile (`fx_lsq.h` missing).
- [ ] **Step 3: Implement** the files below.
- [ ] **Step 4: Run** `scripts/test_firmware.sh`. Expected: `solver_cases: 137 epochs, 0 mismatches, 0 rank-replay
  errors; fixes 62` and `52 checks, 0 failures`.
- [ ] **Step 5: Commit** ("Firmware: least squares, tracker and solver state machine in C, exact against the Python").

`tools/make_solver_vectors.py`:

```python
#!/usr/bin/env python3
"""Test vectors for the C solver (firmware/fusion/fx_lsq.c, fx_track.c, fx_solver.c).

Default: synthetic vectors into tests/vectors/ (deterministic; commit them): lsq_cases.csv (compass.lsq) and
solver_cases.csv (compass.solver scenarios: search, fix, track, slips, reference change, hold, timeout). With
--dataset, a recording is replayed through compass.solver.Solver and every epoch is captured; that sky gives away
the recording location, so the output must be under build/ (never committed).

solver file, one record per line ('#' lines are comments):
  scenario,<name>                       a fresh solver with the default Config
  cfg,<field>,<value>                   a Config override (before the scenario's first epoch)
  epoch,<tow_ms>,<n>                    n = -1: no receiver position (step gets no double differences)
  row,<sat>,<ref>,<freq>,<lam>,<uE>,<uN>,<uU>,<phi>,<el>,<slip>
  rank,<n epochs>,<status>,<ia>,<it>,<ratio>   the Python ranking of each search the epoch made, in order
  sol,<tow>,<state>,<heading>,<roll>,<sig h>,<sig r>,<bE>,<bN>,<bU>,<len err>,<n_dd>,<systems>,<ratio>,<flags>
      (none for None; systems as letters; flags joined by ';', last so they may contain commas)
  truth,<from tow ms>,<to tow ms>,<baseline azimuth deg>,<tol deg>   datasets only, from meta.json
"""
import argparse, json, math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tests", ROOT / "tools"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import make_search_vectors as msv  # noqa: E402
import synth  # noqa: E402
from compass import io, solver as solver_mod  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.lsq import solve_baseline  # noqa: E402
from compass.orbits import EphStore  # noqa: E402


def f17(x):
    return "none" if x is None else "%.17g" % x


class Capture:
    """Wraps the solver's form_dd and search to record each epoch's double differences and rankings."""

    def __init__(self, f):
        self.f, self.dd, self.ranks = f, None, []
        self.orig_form, self.orig_search = solver_mod.form_dd, solver_mod.search

    def __enter__(self):
        def form(*a, **k):
            self.dd = self.orig_form(*a, **k)
            return self.dd

        def search(stack, cfg, grid, window=None):
            status, ia, it, ratio, _ = msv.expected([d for d, _ in stack], window)
            self.ranks.append((len(stack), status, ia, it, ratio))
            return self.orig_search(stack, cfg, grid, window)

        solver_mod.form_dd, solver_mod.search = form, search
        return self

    def __exit__(self, *exc):
        solver_mod.form_dd, solver_mod.search = self.orig_form, self.orig_search

    def step(self, s, base, rover, geom=None):
        self.dd, self.ranks = None, []
        sol = s.step(base, rover, geom)
        w, dd = self.f.write, self.dd
        w(f"epoch,{base.tow_ms},{-1 if dd is None else len(dd)}\n")
        for k in range(0 if dd is None else len(dd)):
            w("row,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d\n" % (dd.sat[k], dd.ref[k], f17(dd.freq[k]), f17(dd.lam[k]),
                                                      *(f17(x) for x in dd.u[k]), f17(dd.phi[k]), f17(dd.el[k]),
                                                      int(dd.slip[k])))
        for n, status, ia, it, ratio in self.ranks:
            w(f"rank,{n},{status},{ia},{it},{f17(ratio)}\n")
        b = sol.baseline_enu or [None] * 3
        w("sol,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s\n" % (
            sol.tow_ms, sol.state, f17(sol.heading_deg), f17(sol.roll_deg), f17(sol.sigma_heading_deg),
            f17(sol.sigma_roll_deg), *(f17(x) for x in b), f17(sol.length_err_m), sol.n_dd, "".join(sol.systems),
            f17(sol.ratio), ";".join(sol.flags)))
        return sol


# -- least squares ---------------------------------------------------------------------------------------------
def lsq_cases(f):
    rng = np.random.default_rng(21)
    for case in range(24):
        n = int(rng.integers(5, 31))
        e = rng.normal(size=(n + 1, 3))
        e[:, 2] = np.abs(e[:, 2]) + 0.2
        e /= np.linalg.norm(e, axis=1)[:, None]
        lam = rng.choice([0.1903, 0.2548, 0.1920], size=n)
        a = (e[1:] - e[0]) / lam[:, None]
        L = 0.893
        bt = L * (1 + rng.normal(0, 0.01)) * e[int(rng.integers(0, n + 1))]
        y = a @ bt + rng.normal(0, 0.01 if case % 3 else 0.05, n)
        b0 = None if case % 4 == 0 else bt + rng.normal(0, 0.05, 3)
        fit = solve_baseline(a * lam[:, None], lam, y, L, 0.02, 0.01, b0=b0)
        w = f.write
        w("lsq,%d,%d,%s,%s,%s,%s,%s,%s\n" % (n, b0 is not None, *(f17(x) for x in (b0 if b0 is not None else [0] * 3)),
                                             f17(L), f17(0.02), f17(0.01)))
        A = a * lam[:, None] / lam[:, None]     # the rows exactly as solve_baseline forms them
        for k in range(n):
            w("a,%s,%s,%s,%s\n" % (*(f17(x) for x in A[k]), f17(y[k])))
        w("fit,%s,%s,%s\n" % (",".join(f17(x) for x in fit.b), ",".join(f17(x) for x in fit.cov.ravel()),
                              f17(fit.free_len)))
        w("res,%s\n" % ",".join(f17(x) for x in fit.res))


# -- solver scenarios ------------------------------------------------------------------------------------------
def b_of(az, tilt):
    return 0.893 * synth.unit(az, tilt)


def rolling(k):
    return 0.893 * synth.unit(270.0, 20 * math.sin(2 * math.pi * k / 6))


def scenario(cap, name, steps, **cfg):
    cap.f.write(f"scenario,{name}\n")
    for k, v in cfg.items():
        cap.f.write(f"cfg,{k},{v}\n")
    s = solver_mod.Solver(Config(**cfg))
    for base, rover, geom in steps:
        cap.step(s, base, rover, geom)


def static_steps(seed, az, tilt, n, noise=0.02):
    sk = synth.sky(seed=seed)
    for k in range(n):
        yield synth.epochs(b_of(az, tilt), sk, 1000 * (k + 1), noise, k)


def slip_steps():
    sk = synth.sky(seed=3)
    ev = sorted(s for s in sk if s[0] == "E")[2]
    gv = sorted(s for s in sk if s[0] == "G")[1]
    for k in range(30):
        extra = {}
        if k >= 12:
            extra[(ev, "1C")] = 7                   # flagged: the receiver reports loss of lock at k = 12
        if k >= 20:
            extra[(gv, "5Q")] = 3                   # unflagged: caught by the residual or the L1 - L5 check
        b, r, g = synth.epochs(rolling(k), sk, 1000 * (k + 1), 0.01, k, extra_cycles=extra)
        if k == 12:
            for o in r.sats[ev]:
                o.lock = 1
        yield b, r, g


def refchange_steps():
    sk = synth.sky(seed=6)
    top = max((s for s in sk if s[0] == "G"), key=lambda s: sk[s][1])
    sk2 = {s: v for s, v in sk.items() if s != top}
    for k in range(16):
        yield synth.epochs(b_of(200.0, 3.0), sk if k < 8 else sk2, 1000 * (k + 1), 0.02, k)


def hold_steps():
    sk = synth.sky(seed=8)
    few = dict(list(((s, v) for s, v in sk.items() if s[0] == "G"))[:3])
    for k in range(17):
        yield synth.epochs(b_of(45.0, 0.0), few if 5 <= k < 11 else sk, 1000 * (k + 1), 0.01, k)


def turning_steps():
    sk = synth.sky(seed=9)
    for k in range(22):
        b, r, g = synth.epochs(b_of(100.0 + 15.0 * min(k, 8), 2.0), sk, 1000 * (k + 1), 0.02, k)
        if k < 2:
            b.pos_llh = r.pos_llh = None
            g = None
        yield b, r, g


def solver_cases(f):
    cap = Capture(f)
    with cap:
        scenario(cap, "static", static_steps(7, 352.7, -6.0, 15))
        scenario(cap, "slips", slip_steps())
        scenario(cap, "reference-change", refchange_steps())
        scenario(cap, "hold-timeout", hold_steps(), hold_timeout_s=3)
        scenario(cap, "no-position-then-turning", turning_steps())
        scenario(cap, "starboard-mount", static_steps(11, 123.0, 8.0, 12), rover_side="starboard",
                 heading_offset_deg=1.5)
        scenario(cap, "noisy", static_steps(12, 300.0, -20.0, 25, noise=0.06))


def truth_lines(meta: dict, t0_ms: int) -> list:
    """meta.json's truth as `truth,<from tow ms>,<to tow ms>,<baseline azimuth>,<tol>` lines."""
    tr = meta.get("truth") or {}
    if tr.get("segments"):
        return ["truth,%d,%d,%s,%s\n" % (t0_ms + round(s["from_min"] * 60000), t0_ms + round(s["to_min"] * 60000),
                                          f17(s["baseline_az_deg"]), f17(s["tol_deg"])) for s in tr["segments"]]
    if tr.get("heading_deg") is not None and meta.get("rover_side") is None:
        return ["truth,%d,%d,%s,%s\n" % (t0_ms, t0_ms + 7 * 86400000, f17(tr["heading_deg"]),
                                          f17(tr.get("heading_tol_deg", 2.0)))]
    return []


def dataset(f, path, max_epochs=None):
    store = EphStore()
    cap = Capture(f)
    t0 = None
    with cap:
        f.write("scenario,dataset\n")
        s = solver_mod.Solver(Config(), store)
        for k, (b, r) in enumerate(io.replay(path, store)):
            if max_epochs is not None and k >= max_epochs:
                break
            t0 = b.tow_ms if t0 is None else t0
            cap.step(s, b, r)
    meta = json.loads((pathlib.Path(path) / "meta.json").read_text())
    if t0 is not None:
        f.writelines(truth_lines(meta, t0))


def bench_header(path):
    """The synthetic "static" scenario as C data, for the Pico benchmark (firmware/apps/search_bench)."""
    rows, sols = [], []

    class Keep(Capture):
        def step(self, s, base, rover, geom=None):
            self.dd, self.ranks = None, []
            sol = s.step(base, rover, geom)
            rows.append(self.dd)
            sols.append(sol)
            return sol

    with Keep(None) as cap:
        s = solver_mod.Solver(Config())
        for b, r, g in static_steps(7, 352.7, -6.0, 15):
            cap.step(s, b, r, g)
    out = ["/* Generated by tools/make_solver_vectors.py --bench-header: the synthetic \"static\" scenario (no real",
           " * location): 15 epochs, truth 352.7 deg. */", "#pragma once", '#include "fx_dd.h"', "#include <math.h>",
           f"#define SOLVER_BENCH_N {len(rows)}", "static const fxd_t solver_bench_dd[SOLVER_BENCH_N] = {"]
    for dd in rows:
        n = len(dd)
        sat = ", ".join("{'%s', %d}" % (x[0], int(x[1:])) for x in dd.sat)
        ref = ", ".join("{'%s', %d}" % (x[0], int(x[1:])) for x in dd.ref)
        u = ", ".join("{%s, %s, %s}" % tuple(f17(v) for v in x) for x in dd.u)
        out.append(f"    {{.tow_ms = {dd.tow_ms}, .n = {n}, .sat = {{{sat}}}, .ref = {{{ref}}},")
        out.append("     .freq = {%s}, .lam = {%s}," % (", ".join(f17(x) for x in dd.freq), ", ".join(f17(x) for x in dd.lam)))
        out.append("     .u = {%s}, .phi = {%s}, .el = {%s}, .slip = {%s}}," % (
            u, ", ".join(f17(x) for x in dd.phi), ", ".join(f17(x) for x in dd.el), ", ".join(str(int(x)) for x in dd.slip)))
    out.append("};")
    out.append("static const char *const solver_bench_state[SOLVER_BENCH_N] = {%s};" %
               ", ".join('"%s"' % x.state for x in sols))
    out.append("static const double solver_bench_heading[SOLVER_BENCH_N] = {%s};" %
               ", ".join("NAN" if x.heading_deg is None else f17(x.heading_deg) for x in sols))
    pathlib.Path(path).write_text("\n".join(out) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", type=pathlib.Path, help="replay this dataset directory")
    ap.add_argument("--out", type=pathlib.Path, help="with --dataset: output file under build/")
    ap.add_argument("--max-epochs", type=int)
    ap.add_argument("--bench-header", type=pathlib.Path, help="write the Pico benchmark's scenario here instead")
    a = ap.parse_args()
    if a.bench_header:
        bench_header(a.bench_header)
        return
    if a.dataset:
        out = (a.out or pathlib.Path("missing")).resolve()
        if (ROOT / "build").resolve() not in out.parents:
            ap.error("--dataset vectors reveal the recording location: --out must be under build/")
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w") as f:
            f.write("# generated by tools/make_solver_vectors.py --dataset\n")
            dataset(f, a.dataset, a.max_epochs)
        return
    vec = ROOT / "tests/vectors"
    with open(vec / "lsq_cases.csv", "w") as f:
        f.write("# generated by tools/make_solver_vectors.py\n")
        lsq_cases(f)
    with open(vec / "solver_cases.csv", "w") as f:
        f.write("# generated by tools/make_solver_vectors.py\n")
        solver_cases(f)


if __name__ == "__main__":
    main()
```

`firmware/tests/test_solver.c`:

```c
/* Host tests for fx_lsq, fx_track and fx_solver against the Python (tools/make_solver_vectors.py).
 * No argument: tests/vectors/lsq_cases.csv and solver_cases.csv. A path: dataset vectors under build/. Both replay
 * the Python's search ranking into the C solver, so every Solution must match: the search itself is checked by
 * test_search. --c-search PATH: the C's own search instead; near-ties may then send the two solvers different
 * ways for a while, so agreement is reported and only a floor is checked. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_lsq.h"
#include "fx_solver.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static FILE *open_or_die(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    return f;
}

static char *field(char **p) {          /* the next comma-separated field; empty fields are kept */
    char *s = *p;
    if (!s) return "";
    char *c = strchr(s, ',');
    if (c) {
        *c = 0;
        *p = c + 1;
    } else {
        *p = NULL;
    }
    return s;
}

static int num(const char *s, double *v) {   /* 0 for "none" */
    if (!strcmp(s, "none")) return 0;
    *v = strtod(s, NULL);
    return 1;
}

static double rel(double a, double b) { return fabs(a - b) / fmax(1.0, fabs(b)); }

/* -- least squares ------------------------------------------------------------------------------------------ */
static void test_lsq(void) {
    FILE *f = open_or_die(VECTORS "/lsq_cases.csv");
    char line[8192];
    static double a[FXS_MAXDD][3], y[FXS_MAXDD], res[FXS_MAXDD];
    double b0[3], L = 0, sp = 0, sl = 0, eb[3], ecov[9], efree = 0;
    int n = 0, k = 0, has_b0 = 0, cases = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] == '#') continue;
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "lsq")) {
            n = atoi(field(&p));
            has_b0 = atoi(field(&p));
            for (int i = 0; i < 3; i++) b0[i] = strtod(field(&p), NULL);
            L = strtod(field(&p), NULL);
            sp = strtod(field(&p), NULL);
            sl = strtod(field(&p), NULL);
            k = 0;
        } else if (!strcmp(tag, "a")) {
            for (int i = 0; i < 3; i++) a[k][i] = strtod(field(&p), NULL);
            y[k++] = strtod(field(&p), NULL);
        } else if (!strcmp(tag, "fit")) {
            for (int i = 0; i < 3; i++) eb[i] = strtod(field(&p), NULL);
            for (int i = 0; i < 9; i++) ecov[i] = strtod(field(&p), NULL);
            efree = strtod(field(&p), NULL);
        } else if (!strcmp(tag, "res")) {
            for (int i = 0; i < n; i++) res[i] = strtod(field(&p), NULL);
            fxl_fit_t fit;
            CHECK(fxl_solve(n, (const double(*)[3])a, y, L, sp, sl, has_b0 ? b0 : NULL, &fit) == 0);
            double db = 0, dc = 0, dr = 0, scale = 0;
            for (int i = 0; i < 3; i++) db = fmax(db, fabs(fit.b[i] - eb[i]));
            for (int i = 0; i < 9; i++) scale = fmax(scale, fabs(ecov[i]));
            for (int i = 0; i < 9; i++) dc = fmax(dc, fabs(fit.cov[i / 3][i % 3] - ecov[i]) / scale);
            for (int i = 0; i < n; i++) dr = fmax(dr, fabs(fit.res[i] - res[i]));
            CHECK(db < 1e-10 && dc < 1e-7 && dr < 1e-10 && fabs(fit.free_len - efree) < 1e-10 && fit.n == n);
            if (!(db < 1e-10 && dc < 1e-7 && dr < 1e-10))
                printf("  lsq case %d: b %.3g, cov %.3g (rel), res %.3g\n", cases, db, dc, dr);
            cases++;
        }
    }
    fclose(f);
    CHECK(cases == 24);
}

/* -- solver replays ----------------------------------------------------------------------------------------- */
typedef struct {
    int n, status, ia, it;
    double ratio;
} rank_t;

static rank_t ranks[8];
static int n_ranks, used_ranks, rank_errors;

static void replay_search(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n,
                          fxs_result_t *out) {
    (void)ctx;
    (void)c;
    (void)stack;
    *out = (fxs_result_t){.status = FXS_COUNT, .best = -1, .s1 = UINT32_MAX, .s2 = UINT32_MAX};
    if (used_ranks >= n_ranks) {
        rank_errors++;
        return;
    }
    const rank_t *r = &ranks[used_ranks++];
    if (r->n != n) rank_errors++;
    out->status = (fxs_status_t)r->status;
    out->best = r->status == FXS_OK ? r->ia * FXS_NTILT + r->it : -1;
    out->ratio = r->ratio;
}

static int state_of(const char *s) { return !strcmp(s, "TRACK") ? FX_TRACK : !strcmp(s, "HOLD") ? FX_HOLD : FX_SEARCH; }
static const char *state_name(int s) { return s == FX_TRACK ? "TRACK" : s == FX_HOLD ? "HOLD" : "SEARCH"; }

static double angdiff(double a, double b) {
    double d = fmod(fabs(a - b), 360.0);
    return d > 180.0 ? 360.0 - d : d;
}

typedef struct {
    int epochs, mismatches, same_state, both_fix, c_fix, py_fix, hdg_over;
    double max_hdg;
    int n_ch, n_ph, n_truth;
    double (*ch)[2], (*ph)[2];  /* (tow ms, heading) of every fix, C and Python */
    double truth[8][4];         /* from tow, to tow, azimuth, tolerance */
} stats_t;

/* Compares one Solution; returns the reason it differs, or NULL. */
static const char *differs(const fx_solution_t *c, char *p) {
    static char why[512];
    double v[8];
    int has[8];
    int tow = atoi(field(&p));
    int state = state_of(field(&p));
    for (int i = 0; i < 8; i++) has[i] = num(field(&p), &v[i]);   /* heading .. length_err */
    int n_dd = atoi(field(&p));
    char *systems = field(&p);
    double ratio = 0;
    int has_ratio = num(field(&p), &ratio);
    char *flags = p ? p : "";
    if (tow != c->tow_ms) return "tow";
    if (state != c->state) return "state";
    if (has[0] != c->has_fix) return "has_fix";
    if (c->has_fix) {
        double cv[8] = {c->heading_deg, c->roll_deg, c->sigma_heading_deg, c->sigma_roll_deg, c->baseline[0],
                         c->baseline[1], c->baseline[2], c->length_err_m};
        if (angdiff(cv[0], v[0]) > 1e-6 || fabs(cv[1] - v[1]) > 1e-6) {
            snprintf(why, sizeof why, "heading/roll %.9f/%.9f vs %.9f/%.9f", cv[0], cv[1], v[0], v[1]);
            return why;
        }
        if (rel(cv[2], v[2]) > 1e-6 || rel(cv[3], v[3]) > 1e-6) return "sigmas";
        for (int i = 4; i < 8; i++)
            if (fabs(cv[i] - v[i]) > 1e-9) return "baseline/length";
    }
    if (n_dd != c->n_dd) return "n_dd";
    if (strcmp(systems, c->systems)) return "systems";
    if (has_ratio != c->has_ratio || (has_ratio && !(ratio == c->ratio || rel(c->ratio, ratio) < 1e-12)))
        return "ratio";
    if (strcmp(flags, c->flags)) {
        snprintf(why, sizeof why, "flags '%s' vs '%s'", c->flags, flags);
        return why;
    }
    return NULL;
}

static void run_solver_file(const char *path, int c_search, stats_t *st) {
    FILE *f = open_or_die(path);
    static char line[8192];
    static fx_solver_t s;
    static fxd_t dd;
    fx_cfg_t cfg;
    fx_solution_t sol;
    int has_dd = 0, shown = 0;
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\n")] = 0;
        if (line[0] == '#') continue;
        char *p = line, *tag = field(&p);
        if (!strcmp(tag, "scenario")) {
            fx_cfg_default(&cfg);
            fx_solver_init(&s, &cfg);
        } else if (!strcmp(tag, "cfg")) {
            char *name = field(&p), *val = field(&p);
            if (!strcmp(name, "hold_timeout_s")) cfg.hold_timeout_s = strtod(val, NULL);
            else if (!strcmp(name, "heading_offset_deg")) cfg.heading_offset_deg = strtod(val, NULL);
            else if (!strcmp(name, "rover_side"))
                cfg.rover_side = !strcmp(val, "starboard") ? FX_MOUNT_STARBOARD : FX_MOUNT_PORT;
            else {
                printf("unknown cfg field %s\n", name);
                exit(2);
            }
            fx_solver_init(&s, &cfg);
        } else if (!strcmp(tag, "epoch")) {
            dd.tow_ms = atoi(field(&p));
            has_dd = atoi(field(&p)) >= 0;
            dd.n = 0;
            n_ranks = used_ranks = 0;
        } else if (!strcmp(tag, "row")) {
            int k = dd.n++;
            char *sat = field(&p), *ref = field(&p);
            dd.sat[k] = (fx_sat_t){sat[0], (uint8_t)atoi(sat + 1)};
            dd.ref[k] = (fx_sat_t){ref[0], (uint8_t)atoi(ref + 1)};
            dd.freq[k] = strtod(field(&p), NULL);
            dd.lam[k] = strtod(field(&p), NULL);
            for (int i = 0; i < 3; i++) dd.u[k][i] = strtod(field(&p), NULL);
            dd.phi[k] = strtod(field(&p), NULL);
            dd.el[k] = strtod(field(&p), NULL);
            dd.slip[k] = (uint8_t)atoi(field(&p));
        } else if (!strcmp(tag, "rank")) {
            rank_t *r = &ranks[n_ranks++];
            r->n = atoi(field(&p));
            r->status = atoi(field(&p));
            r->ia = atoi(field(&p));
            r->it = atoi(field(&p));
            r->ratio = strtod(field(&p), NULL);
        } else if (!strcmp(tag, "truth") && st->n_truth < 8) {
            for (int i = 0; i < 4; i++) st->truth[st->n_truth][i] = strtod(field(&p), NULL);
            st->n_truth++;
        } else if (!strcmp(tag, "sol")) {
            if (!c_search) s.search = replay_search;
            fx_solver_step(&s, dd.tow_ms, has_dd ? &dd : NULL, &sol);
            st->epochs++;
            char copy[8192];
            snprintf(copy, sizeof copy, "%s", p);
            char *q = copy;
            int py_state = (field(&q), state_of(field(&q)));
            double h = 0;
            int py_fix = num(field(&q), &h);
            st->same_state += py_state == sol.state;
            st->py_fix += py_fix;
            st->c_fix += sol.has_fix;
            if (py_fix) {
                st->ph[st->n_ph][0] = dd.tow_ms;
                st->ph[st->n_ph++][1] = h;
            }
            if (sol.has_fix) {
                st->ch[st->n_ch][0] = dd.tow_ms;
                st->ch[st->n_ch++][1] = sol.heading_deg;
            }
            if (py_fix && sol.has_fix) {
                st->both_fix++;
                double dh = angdiff(sol.heading_deg, h);
                st->max_hdg = fmax(st->max_hdg, dh);
                st->hdg_over += dh > 0.1;
                if (c_search && dh > 0.1 && st->hdg_over <= 12)
                    printf("  epoch %d: both fixed, C %.3f vs Python %.3f deg (C flags '%s')\n", dd.tow_ms,
                           sol.heading_deg, h, sol.flags);
            }
            if (c_search) {
                if (py_state != sol.state && shown++ < 12) {
                    double pr = 0;
                    char *qq = copy;
                    for (int i = 0; i < 12; i++) field(&qq);      /* to the Python ratio */
                    int has_pr = num(field(&qq), &pr);
                    printf("  epoch %d: C %s ratio %.3f flags '%s'; Python %s ratio %s%.3f flags '%s'\n", dd.tow_ms,
                           state_name(sol.state), sol.ratio, sol.flags, state_name(py_state), has_pr ? "" : "none ",
                           pr, qq ? qq : "");
                }
                continue;
            }
            if (used_ranks != n_ranks) rank_errors++;
            const char *why = differs(&sol, p);
            if (why) {
                st->mismatches++;
                if (shown++ < 10)
                    printf("  %s epoch %d: %s (C %s, flags '%s')\n", path, dd.tow_ms, why, state_name(sol.state),
                           sol.flags);
            }
        }
    }
    fclose(f);
}

/* fixes inside a truth segment: how many, and how many within its tolerance */
static void score(const stats_t *st, double (*fix)[2], int n, int *in, int *good) {
    *in = *good = 0;
    for (int i = 0; i < n; i++)
        for (int k = 0; k < st->n_truth; k++)
            if (fix[i][0] >= st->truth[k][0] && fix[i][0] < st->truth[k][1]) {
                (*in)++;
                *good += angdiff(fix[i][1], st->truth[k][2]) <= st->truth[k][3];
            }
}

int main(int argc, char **argv) {
    stats_t st = {0};
    st.ch = malloc(200000 * sizeof *st.ch);
    st.ph = malloc(200000 * sizeof *st.ph);
    if (argc > 2 && !strcmp(argv[1], "--c-search")) {
        run_solver_file(argv[2], 1, &st);
        printf("%s (C search): %d epochs, states agree %.2f%%, fixes C %d / Python %d, both %d, "
               "max heading diff %.4f deg, %d over 0.1 deg\n", argv[2], st.epochs,
               100.0 * st.same_state / (st.epochs ? st.epochs : 1), st.c_fix, st.py_fix, st.both_fix, st.max_hdg,
               st.hdg_over);
        /* The two solvers part ways at near-ties (a ratio within a fraction of a percent of ratio_min, a
         * stack-spread tie) and then track with their own integer histories, so each is scored against the
         * dataset's truth (meta.json) instead: the C must not be worse than the Python. */
        int ci, cg, pi, pg;
        score(&st, st.ch, st.n_ch, &ci, &cg);
        score(&st, st.ph, st.n_ph, &pi, &pg);
        double gc = ci ? (double)cg / ci : 1.0, gp = pi ? (double)pg / pi : 1.0;
        printf("  against the truth: C %d of %d fixes within tolerance (%.1f%%), Python %d of %d (%.1f%%)\n", cg, ci,
               100 * gc, pg, pi, 100 * gp);
        CHECK(st.n_truth > 0);
        CHECK(gc >= gp - 0.02);
    } else {
        if (argc > 1) {
            run_solver_file(argv[1], 0, &st);
        } else {
            test_lsq();
            run_solver_file(VECTORS "/solver_cases.csv", 0, &st);
        }
        printf("%s: %d epochs, %d mismatches, %d rank-replay errors; fixes %d\n", argc > 1 ? argv[1] : "solver_cases",
               st.epochs, st.mismatches, rank_errors, st.c_fix);
        CHECK(st.epochs > 0);
        CHECK(st.mismatches == 0);
        CHECK(rank_errors == 0);
    }
    printf("%d checks, %d failures\n", checks, fails);
    free(st.ch);
    free(st.ph);
    return fails ? 1 : 0;
}
```

`firmware/fusion/fx_cfg.h`:

```c
/* The solver's configuration: the fields of compass/config.py's Config that the C uses, with the same defaults
 * (fx_cfg_default). The grid (2.5 deg steps, 45 deg tilt) is fixed in fx_search.h. */
#ifndef FX_CFG_H
#define FX_CFG_H

enum { FX_MOUNT_RAW = 0, FX_MOUNT_PORT = 1, FX_MOUNT_STARBOARD = 2 };

typedef struct {
    double baseline_m;
    int stack_k;
    double stack_spread_deg, ratio_min;
    double sigma_phase_cyc, sigma_len_m, len_tol_m, res_rms_max_cyc, max_tilt_deg;
    int min_dd, min_systems;
    int agree_n;
    double agree_deg;
    double res_slip_cyc, refix_res_max_cyc, gf_jump_m;
    int hold_min_sats;
    double hold_timeout_s;
    int xcheck_every;
    double xcheck_ratio, xcheck_deg;
    int rover_side;              /* FX_MOUNT_*: Config.rover_side None / "port" / "starboard" */
    double heading_offset_deg;
} fx_cfg_t;

void fx_cfg_default(fx_cfg_t *c);

#endif
```

`firmware/fusion/fx_dd.h`:

```c
/* compass.epochs.DDSet in C: one row per within-system double difference (sat - ref) on one frequency. */
#ifndef FX_DD_H
#define FX_DD_H

#include <stdint.h>

#include "fx_search.h"

#define FX_L5_HZ 1176.45e6

typedef struct {
    char sys;                    /* 'G', 'E', 'C' */
    uint8_t prn;                 /* "G06" = {'G', 6} */
} fx_sat_t;

typedef struct {
    int32_t tow_ms;
    int n;
    fx_sat_t sat[FXS_MAXDD], ref[FXS_MAXDD];
    double freq[FXS_MAXDD], lam[FXS_MAXDD], u[FXS_MAXDD][3], phi[FXS_MAXDD], el[FXS_MAXDD];
    uint8_t slip[FXS_MAXDD];
} fxd_t;

#endif
```

`firmware/fusion/fx_lsq.h`:

```c
/* compass.lsq.solve_baseline: weighted least squares for the baseline with fixed integers and a length
 * pseudo-observation, by normal equations (3 unknowns: A^T A and A^T y are formed once, and every Gauss-Newton
 * iteration is a 3x3 solve). */
#ifndef FX_LSQ_H
#define FX_LSQ_H

#include "fx_search.h"

typedef struct {
    double b[3];
    double cov[3][3];
    double res[FXS_MAXDD];       /* phase residuals, cycles */
    int n;
    double free_len;             /* |b| of the unconstrained solution */
} fxl_fit_t;

/* a: rows u / lam (n >= 3, n <= FXS_MAXDD); y: phase minus integers, cycles; b0 may be NULL (start from the
 * unconstrained solution). Returns 0, or -1 when a normal matrix is singular. */
int fxl_solve(int n, const double a[][3], const double *y, double L, double sigma_phase, double sigma_len,
              const double *b0, fxl_fit_t *out);

#endif
```

`firmware/fusion/fx_lsq.c`:

```c
#include "fx_lsq.h"

#include <math.h>

static double norm3(const double v[3]) { return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

static void mul3(const double m[3][3], const double v[3], double out[3]) {
    for (int i = 0; i < 3; i++) out[i] = m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2];
}

/* 3x3 inverse by the adjugate; returns -1 when singular */
static int inv3(const double m[3][3], double r[3][3]) {
    double c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    double c10 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    double c20 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    double det = m[0][0] * c00 + m[0][1] * c10 + m[0][2] * c20;
    if (!(fabs(det) > 0.0) || !isfinite(det)) return -1;
    r[0][0] = c00 / det;
    r[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
    r[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;
    r[1][0] = c10 / det;
    r[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
    r[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;
    r[2][0] = c20 / det;
    r[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
    r[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;
    return 0;
}

/* H^T H of the stacked system [A / sp; e^T / sl], e = b / |b| */
static void normal(const double ata[3][3], const double e[3], double w, double wl, double out[3][3]) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) out[i][j] = ata[i][j] * w + e[i] * e[j] * wl;
}

int fxl_solve(int n, const double a[][3], const double *y, double L, double sigma_phase, double sigma_len,
              const double *b0, fxl_fit_t *out) {
    double ata[3][3] = {{0}}, aty[3] = {0}, inv[3][3], bf[3], b[3];
    for (int k = 0; k < n; k++)
        for (int i = 0; i < 3; i++) {
            aty[i] += a[k][i] * y[k];
            for (int j = 0; j < 3; j++) ata[i][j] += a[k][i] * a[k][j];
        }
    if (inv3(ata, inv)) return -1;
    mul3(inv, aty, bf);
    for (int i = 0; i < 3; i++) b[i] = b0 ? b0[i] : bf[i];
    if (!isfinite(b[0]) || !isfinite(b[1]) || !isfinite(b[2]) || norm3(b) < 1e-6) {
        b[0] = 0.0;
        b[1] = L;
        b[2] = 0.0;
    }
    double w = 1.0 / (sigma_phase * sigma_phase), wl = 1.0 / (sigma_len * sigma_len);
    double nm[3][3], e[3], ab[3], r[3], db[3];
    for (int it = 0; it < 8; it++) {
        double nb = norm3(b);
        for (int i = 0; i < 3; i++) e[i] = b[i] / nb;
        mul3(ata, b, ab);
        for (int i = 0; i < 3; i++) r[i] = (aty[i] - ab[i]) * w + e[i] * (L - nb) * wl;
        normal(ata, e, w, wl, nm);
        if (inv3(nm, inv)) return -1;
        mul3(inv, r, db);
        for (int i = 0; i < 3; i++) b[i] += db[i];
        if (norm3(db) < 1e-8) break;
    }
    double nb = norm3(b);
    for (int i = 0; i < 3; i++) e[i] = b[i] / nb;
    normal(ata, e, w, wl, nm);
    if (inv3(nm, out->cov)) return -1;
    for (int i = 0; i < 3; i++) out->b[i] = b[i];
    for (int k = 0; k < n; k++) out->res[k] = y[k] - (a[k][0] * b[0] + a[k][1] * b[1] + a[k][2] * b[2]);
    out->n = n;
    out->free_len = norm3(bf);
    return 0;
}
```

`firmware/fusion/fx_track.h`:

```c
/* compass.track.Tracker (without the gyro prediction): fixed-integer baseline per epoch, slip detection
 * (receiver lock flags, geometry-free jumps, residuals) and repair by rounding. */
#ifndef FX_TRACK_H
#define FX_TRACK_H

#include "fx_cfg.h"
#include "fx_dd.h"
#include "fx_lsq.h"

#define FXT_MAXN 160             /* carried integers, one per (system, frequency, satellite) */

typedef struct {
    char sys;
    uint8_t prn;
    double freq;
    int32_t n;
} fxt_int_t;

typedef struct {
    char sys;
    uint8_t sat, ref;
    double gf;                   /* geometry-free combination L1 - L5, metres */
} fxt_gf_t;

typedef struct {
    int ok;
    int has_fit;
    fxl_fit_t fit;
    int n_used;
    char systems[4];             /* sorted system letters of the rows used */
    int n_slipped, n_refixed;
    fx_sat_t slipped[FXT_MAXN], refixed[FXS_MAXDD];
    char reason[48];             /* "few", or validate.check's reasons joined by ',' */
} fxt_result_t;

typedef struct {
    const fx_cfg_t *cfg;
    int n_int;
    fxt_int_t M[FXT_MAXN];       /* Tracker.M; the reference of each group carries 0 at start */
    int n_gf;
    fxt_gf_t gf[FXS_MAXDD], gf_new[FXS_MAXDD];
    int has_b;
    double b[3];                 /* last fitted baseline: the next fit starts from it */
    fxd_t work;                  /* this epoch after re-referencing (kept here: too big for the Pico's stack) */
    double a[FXS_MAXDD][3], y[FXS_MAXDD];
} fxt_t;

void fxt_init(fxt_t *t, const fx_cfg_t *cfg);
void fxt_reset(fxt_t *t);
void fxt_start(fxt_t *t, const fxd_t *dd, const int32_t *N);            /* Tracker.init */
void fxt_step(fxt_t *t, const fxd_t *dd, fxt_result_t *out);           /* Tracker.step(dd, pred=None) */
/* compass.validate.check; reasons joined by sep into out */
void fxt_check(const fx_cfg_t *c, const fxl_fit_t *fit, const char *systems, int min_dd, char sep, char *out,
               int cap);

#endif
```

`firmware/fusion/fx_track.c`:

```c
#include "fx_track.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846

static int same_group(const fxd_t *d, int k, char sys, double freq) { return d->sat[k].sys == sys && d->freq[k] == freq; }

static int find(const fxt_t *t, char sys, double freq, uint8_t prn) {
    for (int i = 0; i < t->n_int; i++)
        if (t->M[i].sys == sys && t->M[i].prn == prn && t->M[i].freq == freq) return i;
    return -1;
}

static void set_int(fxt_t *t, char sys, double freq, uint8_t prn, int32_t n) {
    int i = find(t, sys, freq, prn);
    if (i < 0) {
        if (t->n_int == FXT_MAXN) return;
        i = t->n_int++;
        t->M[i] = (fxt_int_t){sys, prn, freq, 0};
    }
    t->M[i].n = n;
}

static int known(const fxt_t *t, const fxd_t *d, int k) {
    return find(t, d->sat[k].sys, d->freq[k], d->sat[k].prn) >= 0 && find(t, d->sat[k].sys, d->freq[k], d->ref[k].prn) >= 0;
}

static int32_t carried(const fxt_t *t, const fxd_t *d, int k) {
    return t->M[find(t, d->sat[k].sys, d->freq[k], d->sat[k].prn)].n -
           t->M[find(t, d->sat[k].sys, d->freq[k], d->ref[k].prn)].n;
}

/* Tracker._drop: forget the row's satellite integer, and report it */
static void drop(fxt_t *t, const fxd_t *d, int k, fxt_result_t *o) {
    int i = find(t, d->sat[k].sys, d->freq[k], d->sat[k].prn);
    if (i < 0) return;
    t->M[i] = t->M[--t->n_int];
    if (o->n_slipped < FXT_MAXN) o->slipped[o->n_slipped++] = d->sat[k];
}

void fxt_init(fxt_t *t, const fx_cfg_t *cfg) {
    t->cfg = cfg;
    fxt_reset(t);
}

void fxt_reset(fxt_t *t) {
    t->n_int = 0;
    t->n_gf = 0;
    t->has_b = 0;
}

void fxt_start(fxt_t *t, const fxd_t *dd, const int32_t *N) {
    fxt_reset(t);
    for (int k = 0; k < dd->n; k++) {
        set_int(t, dd->sat[k].sys, dd->freq[k], dd->ref[k].prn, 0);
        set_int(t, dd->sat[k].sys, dd->freq[k], dd->sat[k].prn, N[k]);
    }
}

/* Tracker._gf_check: a jump in L1 - L5 (metres) between epochs is a slip on one of them: drop both */
static void gf_check(fxt_t *t, const fxd_t *d, fxt_result_t *o) {
    int nn = 0;
    for (int k = 0; k < d->n; k++) {
        if (d->freq[k] == FX_L5_HZ) continue;
        for (int j = 0; j < d->n; j++) {
            if (!(d->freq[j] == FX_L5_HZ && d->sat[j].sys == d->sat[k].sys && d->sat[j].prn == d->sat[k].prn &&
                  d->ref[j].prn == d->ref[k].prn))
                continue;
            char sys = d->sat[k].sys;
            uint8_t sat = d->sat[k].prn, ref = d->ref[k].prn;
            double gf = d->lam[k] * d->phi[k] - d->lam[j] * d->phi[j];
            for (int i = 0; i < t->n_gf; i++)
                if (t->gf[i].sys == sys && t->gf[i].sat == sat && t->gf[i].ref == ref &&
                    fabs(gf - t->gf[i].gf) > t->cfg->gf_jump_m) {
                    drop(t, d, k, o);
                    drop(t, d, j, o);
                }
            int i = 0;
            while (i < nn && !(t->gf_new[i].sys == sys && t->gf_new[i].sat == sat && t->gf_new[i].ref == ref)) i++;
            if (i == nn) {
                if (nn == FXS_MAXDD) continue;
                nn++;
            }
            t->gf_new[i] = (fxt_gf_t){sys, sat, ref, gf};
        }
    }
    memcpy(t->gf, t->gf_new, (size_t)nn * sizeof t->gf[0]);
    t->n_gf = nn;
}

/* DDSet.rereference: express the (sys, freq) group relative to new_ref, one of its row satellites */
static void rereference(fxd_t *d, char sys, double freq, uint8_t new_ref) {
    int kn = -1;
    for (int k = 0; k < d->n && kn < 0; k++)
        if (same_group(d, k, sys, freq) && d->sat[k].prn == new_ref) kn = k;
    if (kn < 0) return;
    fx_sat_t old = d->ref[kn];
    double un[3] = {d->u[kn][0], d->u[kn][1], d->u[kn][2]}, phn = d->phi[kn];
    for (int k = 0; k < d->n; k++) {
        if (!same_group(d, k, sys, freq)) continue;
        d->ref[k] = (fx_sat_t){sys, new_ref};
        if (k == kn) {                       /* this row becomes (old ref - new ref); its el is left as is */
            d->sat[k] = old;
            for (int i = 0; i < 3; i++) d->u[k][i] = -un[i];
            d->phi[k] = -phn;
        } else {
            for (int i = 0; i < 3; i++) d->u[k][i] -= un[i];
            d->phi[k] -= phn;
        }
    }
}

/* Tracker._rebase: a group whose reference has no carried integer moves to its highest row satellite that has one */
static void rebase(fxt_t *t, fxd_t *d) {
    char gs[FXS_MAXDD];
    double gfq[FXS_MAXDD];
    int ng = 0;
    for (int k = 0; k < d->n; k++) {
        int i = 0;
        while (i < ng && !(gs[i] == d->sat[k].sys && gfq[i] == d->freq[k])) i++;
        if (i == ng) {
            gs[ng] = d->sat[k].sys;
            gfq[ng++] = d->freq[k];
        }
    }
    for (int i = 1; i < ng; i++)             /* sorted by (system, frequency), as Python's sorted() */
        for (int j = i; j > 0 && (gs[j - 1] > gs[j] || (gs[j - 1] == gs[j] && gfq[j - 1] > gfq[j])); j--) {
            char c = gs[j];
            gs[j] = gs[j - 1];
            gs[j - 1] = c;
            double f = gfq[j];
            gfq[j] = gfq[j - 1];
            gfq[j - 1] = f;
        }
    for (int g = 0; g < ng; g++) {
        int first = -1, best = -1;
        for (int k = 0; k < d->n; k++) {
            if (!same_group(d, k, gs[g], gfq[g])) continue;
            if (first < 0) first = k;
        }
        if (find(t, gs[g], gfq[g], d->ref[first].prn) >= 0) continue;
        for (int k = 0; k < d->n; k++)
            if (same_group(d, k, gs[g], gfq[g]) && find(t, gs[g], gfq[g], d->sat[k].prn) >= 0 &&
                (best < 0 || d->el[k] > d->el[best]))
                best = k;
        if (best >= 0) rereference(d, gs[g], gfq[g], d->sat[best].prn);
    }
}

static int solve(fxt_t *t, const fxd_t *d, const int *rows, int nr, fxl_fit_t *fit) {
    const fx_cfg_t *c = t->cfg;
    for (int i = 0; i < nr; i++) {
        int k = rows[i];
        for (int j = 0; j < 3; j++) t->a[i][j] = d->u[k][j] / d->lam[k];
        t->y[i] = d->phi[k] - (double)carried(t, d, k);
    }
    return fxl_solve(nr, (const double(*)[3])t->a, t->y, c->baseline_m, c->sigma_phase_cyc, c->sigma_len_m,
                     t->has_b ? t->b : NULL, fit);
}

static void systems_of(const fxd_t *d, const int *rows, int nr, char out[4]) {
    static const char order[] = "CEG";
    int n = 0;
    for (int s = 0; s < 3; s++)
        for (int i = 0; i < nr; i++)
            if (d->sat[rows[i]].sys == order[s]) {
                out[n++] = order[s];
                break;
            }
    out[n] = 0;
}

static void add(char *out, int cap, char sep, const char *item) {
    size_t l = strlen(out);
    snprintf(out + l, (size_t)cap - l, "%s%s", l ? (char[]){sep, 0} : "", item);
}

void fxt_check(const fx_cfg_t *c, const fxl_fit_t *fit, const char *systems, int min_dd, char sep, char *out,
               int cap) {
    out[0] = 0;
    if (fabs(fit->free_len - c->baseline_m) > c->len_tol_m) add(out, cap, sep, "length");
    const double *b = fit->b;
    if (fabs(atan2(b[2], hypot(b[0], b[1])) * (180.0 / PI)) > c->max_tilt_deg) add(out, cap, sep, "tilt");
    if (fit->n < min_dd) {
        add(out, cap, sep, "count");
    } else {
        double s = 0.0;
        for (int k = 0; k < fit->n; k++) s += fit->res[k] * fit->res[k];
        if (sqrt(s / fit->n) > c->res_rms_max_cyc) add(out, cap, sep, "residual");
    }
    if ((int)strlen(systems) < c->min_systems) add(out, cap, sep, "systems");
}

void fxt_step(fxt_t *t, const fxd_t *dd, fxt_result_t *o) {
    const fx_cfg_t *c = t->cfg;
    o->ok = 0;
    o->has_fit = 0;
    o->n_used = 0;
    o->n_slipped = o->n_refixed = 0;
    o->systems[0] = o->reason[0] = 0;
    for (int k = 0; k < dd->n; k++)
        if (dd->slip[k]) drop(t, dd, k, o);
    gf_check(t, dd, o);
    t->work = *dd;
    fxd_t *d = &t->work;
    rebase(t, d);
    int rows[FXS_MAXDD], nr = 0;
    for (int k = 0; k < d->n; k++)
        if (known(t, d, k)) rows[nr++] = k;
    int have = 0;
    while (nr >= c->hold_min_sats) {
        if (solve(t, d, rows, nr, &o->fit)) break;
        int w = 0;
        for (int i = 1; i < nr; i++)
            if (fabs(o->fit.res[i]) > fabs(o->fit.res[w])) w = i;
        if (fabs(o->fit.res[w]) <= c->res_slip_cyc) {
            have = 1;
            break;
        }
        drop(t, d, rows[w], o);
        memmove(&rows[w], &rows[w + 1], (size_t)(nr - w - 1) * sizeof rows[0]);
        nr--;
    }
    if (!have) {
        o->n_used = nr;
        snprintf(o->reason, sizeof o->reason, "few");
        return;
    }
    for (int k = 0; k < d->n; k++) {
        int used = 0;
        for (int i = 0; i < nr && !used; i++) used = rows[i] == k;
        int r = find(t, d->sat[k].sys, d->freq[k], d->ref[k].prn);
        if (used || r < 0) continue;
        const double *b = o->fit.b;
        double x = d->phi[k] - (d->u[k][0] * b[0] + d->u[k][1] * b[1] + d->u[k][2] * b[2]) / d->lam[k];
        double nk = nearbyint(x);
        if (fabs(x - nk) <= c->refix_res_max_cyc) {
            set_int(t, d->sat[k].sys, d->freq[k], d->sat[k].prn, t->M[r].n + (int32_t)nk);
            rows[nr++] = k;
            o->refixed[o->n_refixed++] = d->sat[k];
        }
    }
    if (o->n_refixed && solve(t, d, rows, nr, &o->fit)) {
        o->n_used = nr;
        snprintf(o->reason, sizeof o->reason, "singular");
        return;
    }
    o->has_fit = 1;
    for (int i = 0; i < 3; i++) t->b[i] = o->fit.b[i];
    t->has_b = 1;
    o->n_used = nr;
    systems_of(d, rows, nr, o->systems);
    fxt_check(c, &o->fit, o->systems, c->hold_min_sats, ',', o->reason, sizeof o->reason);
    o->ok = o->reason[0] == 0;
}
```

`firmware/fusion/fx_solver.h`:

```c
/* compass.solver.Solver without the gyro aid: SEARCH -> TRACK -> HOLD state machine producing Solutions.
 * Design: docs/superpowers/specs/2026-12-17-pico-fusion-design.md (phase 2). */
#ifndef FX_SOLVER_H
#define FX_SOLVER_H

#include "fx_track.h"

enum { FX_SEARCH = 0, FX_TRACK = 1, FX_HOLD = 2 };
#define FX_MAXAGREE 8

typedef struct {
    int32_t tow_ms;
    int state;                   /* FX_SEARCH / FX_TRACK / FX_HOLD, as Solution.state */
    int has_fix;                 /* heading .. length_err are set (not None in Python) */
    double heading_deg, roll_deg, sigma_heading_deg, sigma_roll_deg, baseline[3], length_err_m;
    int n_dd;
    char systems[4];
    int has_ratio;
    double ratio;
    char flags[192];             /* Solution.flags joined by ';' */
} fx_solution_t;

/* The search ranking; fxs_search unless a test replaces it (to replay the Python's). */
typedef void (*fx_search_fn)(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n,
                             fxs_result_t *out);

typedef struct {                 /* compass.search.SearchResult */
    int accepted;
    fxl_fit_t fit;
    int32_t N[FXS_MAXDD];
    double ratio;
    int n_dd;
    char systems[4];
    char reasons[64];            /* joined by ';' */
} fx_search_result_t;

typedef struct {
    fx_cfg_t cfg;
    fxs_cfg_t scfg;
    fx_search_fn search;
    void *search_ctx;
    fxt_t tracker;
    fxt_result_t tr;
    fx_search_result_t sr;
    int state;
    int n_stack;
    fxs_epoch_t stack[FXS_MAXSTACK];       /* oldest first */
    fxs_epoch_t xcheck;
    int n_agree;
    double agree_b[FX_MAXAGREE][3];
    int fail, n_track, has_hold;
    int32_t hold_since;
    double a[FXS_MAXDD][3], y[FXS_MAXDD];
} fx_solver_t;

void fx_cfg_default(fx_cfg_t *c);
void fx_solver_init(fx_solver_t *s, const fx_cfg_t *cfg);
void fx_solver_reset(fx_solver_t *s);      /* Solver.reset: forget integers, e.g. after a gap */
/* One epoch: dd as compass.epochs.form_dd makes it, or NULL without a receiver position ("no-position"). */
void fx_solver_step(fx_solver_t *s, int32_t tow_ms, const fxd_t *dd, fx_solution_t *out);

#endif
```

`firmware/fusion/fx_solver.c`:

```c
#include "fx_solver.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846
#define WEEK_MS 604800000LL

void fx_cfg_default(fx_cfg_t *c) {
    *c = (fx_cfg_t){.baseline_m = 0.893, .stack_k = 5, .stack_spread_deg = 10.0, .ratio_min = 1.5,
                    .sigma_phase_cyc = 0.02, .sigma_len_m = 0.01, .len_tol_m = 0.03, .res_rms_max_cyc = 0.1,
                    .max_tilt_deg = 45.0, .min_dd = 6, .min_systems = 2, .agree_n = 3, .agree_deg = 2.0,
                    .res_slip_cyc = 0.25, .refix_res_max_cyc = 0.1, .gf_jump_m = 0.05, .hold_min_sats = 5,
                    .hold_timeout_s = 30.0, .xcheck_every = 10, .xcheck_ratio = 2.0, .xcheck_deg = 5.0,
                    .rover_side = FX_MOUNT_RAW, .heading_offset_deg = 0.0};
}

static double deg(double r) { return r * (180.0 / PI); }
static double pymod(double a, double m) {          /* Python's a % m for m > 0 */
    double r = fmod(a, m);
    return r < 0 ? r + m : r;
}
static double azimuth_deg(const double b[3]) { return pymod(deg(atan2(b[0], b[1])), 360.0); }
static double tilt_deg(const double b[3]) { return deg(atan2(b[2], hypot(b[0], b[1]))); }
static double angdiff(double a, double b) { return fabs(pymod(a - b + 180.0, 360.0) - 180.0); }

static void add(char *out, int cap, const char *item) {
    size_t l = strlen(out);
    snprintf(out + l, (size_t)cap - l, "%s%s", l ? ";" : "", item);
}

static void default_search(void *ctx, const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n,
                           fxs_result_t *out) {
    (void)ctx;
    fxs_search(c, stack, n, NULL, out);
}

static void to_search(fx_solver_t *s) {
    s->state = FX_SEARCH;
    fxt_reset(&s->tracker);
    s->n_stack = 0;
    s->n_agree = 0;
    s->fail = 0;
    s->has_hold = 0;
    s->n_track = 0;
}

void fx_solver_init(fx_solver_t *s, const fx_cfg_t *cfg) {
    s->cfg = *cfg;
    fxs_init(&s->scfg, cfg->baseline_m, cfg->min_dd, cfg->stack_spread_deg);
    s->search = default_search;
    s->search_ctx = NULL;
    fxt_init(&s->tracker, &s->cfg);
    to_search(s);
}

void fx_solver_reset(fx_solver_t *s) { to_search(s); }

static void to_epoch(const fxd_t *d, fxs_epoch_t *e) {
    e->n = d->n;
    for (int k = 0; k < d->n; k++) {
        for (int i = 0; i < 3; i++) e->g[k][i] = (float)(d->u[k][i] / d->lam[k]);
        e->phi[k] = d->phi[k];
    }
}

static void systems_all(const fxd_t *d, char out[4]) {
    static const char order[] = "CEG";
    int n = 0;
    for (int s = 0; s < 3; s++)
        for (int k = 0; k < d->n; k++)
            if (d->sat[k].sys == order[s]) {
                out[n++] = order[s];
                break;
            }
    out[n] = 0;
}

/* compass.search.search: the ranking (s->search), then integers and the constrained fit from the best candidate */
static void search(fx_solver_t *s, const fxd_t *dd, const fxs_epoch_t *const *stack, int n) {
    fx_search_result_t *r = &s->sr;
    const fx_cfg_t *c = &s->cfg;
    r->accepted = 0;
    r->ratio = 0.0;
    r->n_dd = dd->n;
    r->reasons[0] = 0;
    systems_all(dd, r->systems);
    fxs_result_t fr;
    s->search(s->search_ctx, &s->scfg, stack, n, &fr);
    if (fr.status == FXS_COUNT || fr.status == FXS_WINDOW) {
        add(r->reasons, sizeof r->reasons, fr.status == FXS_COUNT ? "count" : "window");
        return;
    }
    r->ratio = fr.ratio;
    double u[3], b[3];
    fxs_cell_unit(fr.best, u);
    for (int i = 0; i < 3; i++) b[i] = c->baseline_m * u[i];
    for (int it = 0; it < 2; it++) {
        for (int k = 0; k < dd->n; k++) {
            r->N[k] = (int32_t)nearbyint(
                dd->phi[k] - (dd->u[k][0] * b[0] + dd->u[k][1] * b[1] + dd->u[k][2] * b[2]) / dd->lam[k]);
            for (int i = 0; i < 3; i++) s->a[k][i] = dd->u[k][i] / dd->lam[k];
            s->y[k] = dd->phi[k] - (double)r->N[k];
        }
        if (fxl_solve(dd->n, (const double(*)[3])s->a, s->y, c->baseline_m, c->sigma_phase_cyc, c->sigma_len_m, b,
                      &r->fit)) {
            add(r->reasons, sizeof r->reasons, "singular");
            return;
        }
        for (int i = 0; i < 3; i++) b[i] = r->fit.b[i];
    }
    fxt_check(c, &r->fit, r->systems, c->min_dd, ';', r->reasons, sizeof r->reasons);
    if (r->ratio < c->ratio_min) add(r->reasons, sizeof r->reasons, "ratio");
    r->accepted = r->reasons[0] == 0;
}

/* Solver._out */
static void out_fix(const fx_solver_t *s, fx_solution_t *o, int state, const fxl_fit_t *f, int n_dd,
                    const char *systems) {
    const fx_cfg_t *c = &s->cfg;
    const double *b = f->b;
    double a = azimuth_deg(b), t = tilt_deg(b);
    if (c->rover_side == FX_MOUNT_STARBOARD) {
        a = pymod(a - 90.0 - c->heading_offset_deg, 360.0);
        t = -t;
    } else if (c->rover_side == FX_MOUNT_PORT) {
        a = pymod(a + 90.0 - c->heading_offset_deg, 360.0);
    }
    double E = b[0], N = b[1], U = b[2], H2 = E * E + N * N, H = sqrt(H2);
    double ja[3] = {N / H2, -E / H2, 0.0};
    double jt[3] = {-E * U / (H * (H2 + U * U)), -N * U / (H * (H2 + U * U)), H2 / (H * (H2 + U * U))};
    double va = 0.0, vt = 0.0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            va += ja[i] * f->cov[i][j] * ja[j];
            vt += jt[i] * f->cov[i][j] * jt[j];
        }
    o->state = state;
    o->has_fix = 1;
    o->heading_deg = a;
    o->roll_deg = t;
    o->sigma_heading_deg = deg(sqrt(va > 0.0 ? va : 0.0));
    o->sigma_roll_deg = deg(sqrt(vt > 0.0 ? vt : 0.0));
    for (int i = 0; i < 3; i++) o->baseline[i] = b[i];
    o->length_err_m = f->free_len - c->baseline_m;
    o->n_dd = n_dd;
    snprintf(o->systems, sizeof o->systems, "%s", systems);
}

static void out_plain(fx_solution_t *o, int state, int n_dd, const char *systems) {
    o->state = state;
    o->n_dd = n_dd;
    snprintf(o->systems, sizeof o->systems, "%s", systems);
}

static int agreeing(const fx_solver_t *s) {
    for (int i = 0; i < s->n_agree; i++)
        for (int j = 0; j < s->n_agree; j++)
            if (angdiff(azimuth_deg(s->agree_b[i]), azimuth_deg(s->agree_b[j])) > s->cfg.agree_deg) return 0;
    return 1;
}

static void st_search(fx_solver_t *s, int32_t t, const fxd_t *dd, fx_solution_t *o) {
    const fx_cfg_t *c = &s->cfg;
    if (dd->n == 0) {
        s->n_agree = 0;
        o->state = FX_SEARCH;
        add(o->flags, sizeof o->flags, "no-dd");
        return;
    }
    if (s->n_stack == c->stack_k) {
        memmove(&s->stack[0], &s->stack[1], (size_t)(s->n_stack - 1) * sizeof s->stack[0]);
        s->n_stack--;
    }
    to_epoch(dd, &s->stack[s->n_stack++]);
    const fxs_epoch_t *ptr[FXS_MAXSTACK];
    for (int i = 0; i < s->n_stack; i++) ptr[i] = &s->stack[i];
    search(s, dd, ptr, s->n_stack);
    fx_search_result_t *r = &s->sr;
    o->has_ratio = 1;
    o->ratio = r->ratio;
    if (!r->accepted) {
        s->n_agree = 0;
        out_plain(o, FX_SEARCH, r->n_dd, r->systems);
        snprintf(o->flags, sizeof o->flags, "%s", r->reasons);
        return;
    }
    if (s->n_agree == c->agree_n) {
        memmove(&s->agree_b[0], &s->agree_b[1], (size_t)(s->n_agree - 1) * sizeof s->agree_b[0]);
        s->n_agree--;
    }
    for (int i = 0; i < 3; i++) s->agree_b[s->n_agree][i] = r->fit.b[i];
    s->n_agree++;
    (void)t;
    if (s->n_agree == c->agree_n && agreeing(s)) {
        fxt_start(&s->tracker, dd, r->N);
        for (int i = 0; i < 3; i++) s->tracker.b[i] = r->fit.b[i];
        s->tracker.has_b = 1;
        s->state = FX_TRACK;
        s->n_track = 0;
        out_fix(s, o, FX_TRACK, &r->fit, r->n_dd, r->systems);
        add(o->flags, sizeof o->flags, "fixed");
        return;
    }
    out_plain(o, FX_SEARCH, r->n_dd, r->systems);
    add(o->flags, sizeof o->flags, "agreeing");
}

static void sat_list(char *out, int cap, const char *head, const fx_sat_t *sats, int n) {
    char item[192];
    int l = snprintf(item, sizeof item, "%s", head);
    for (int i = 0; i < n && l < (int)sizeof item; i++)
        l += snprintf(item + l, sizeof item - (size_t)l, "%s%c%02d", i ? "," : "", sats[i].sys, sats[i].prn);
    add(out, cap, item);
}

static void st_track(fx_solver_t *s, int32_t t, const fxd_t *dd, fx_solution_t *o) {
    const fx_cfg_t *c = &s->cfg;
    fxt_result_t *tr = &s->tr;
    fxt_step(&s->tracker, dd, tr);
    if (tr->ok) {
        s->state = FX_TRACK;
        s->fail = 0;
        s->has_hold = 0;
        s->n_track++;
        if (s->n_track % c->xcheck_every == 0) {
            to_epoch(dd, &s->xcheck);
            const fxs_epoch_t *ptr[1] = {&s->xcheck};
            search(s, dd, ptr, 1);
            fx_search_result_t *r = &s->sr;
            if (r->accepted && r->ratio >= c->xcheck_ratio &&
                angdiff(azimuth_deg(r->fit.b), azimuth_deg(tr->fit.b)) > c->xcheck_deg) {
                to_search(s);
                o->state = FX_SEARCH;
                add(o->flags, sizeof o->flags, "xcheck-disagree");
                return;
            }
        }
        out_fix(s, o, FX_TRACK, &tr->fit, tr->n_used, tr->systems);
        if (tr->n_refixed) sat_list(o->flags, sizeof o->flags, "refixed:", tr->refixed, tr->n_refixed);
        if (tr->n_slipped) sat_list(o->flags, sizeof o->flags, "slipped:", tr->slipped, tr->n_slipped);
        return;
    }
    if (!strcmp(tr->reason, "few")) {
        s->state = FX_HOLD;
        if (!s->has_hold) {
            s->hold_since = t;
            s->has_hold = 1;
        }
        long long dt = (((long long)t - s->hold_since) % WEEK_MS + WEEK_MS) % WEEK_MS;
        if ((double)dt > c->hold_timeout_s * 1000.0) {
            to_search(s);
            o->state = FX_SEARCH;
            add(o->flags, sizeof o->flags, "hold-timeout");
            return;
        }
        out_plain(o, FX_HOLD, tr->n_used, "");
        add(o->flags, sizeof o->flags, "few");
        return;
    }
    s->fail++;
    if (s->fail >= 2) {
        to_search(s);
        o->state = FX_SEARCH;
        add(o->flags, sizeof o->flags, "track-failed");
        add(o->flags, sizeof o->flags, tr->reason);
        return;
    }
    out_plain(o, FX_TRACK, tr->n_used, "");     /* the state itself is left as it was (TRACK or HOLD) */
    add(o->flags, sizeof o->flags, "invalid");
    add(o->flags, sizeof o->flags, tr->reason);
}

void fx_solver_step(fx_solver_t *s, int32_t tow_ms, const fxd_t *dd, fx_solution_t *o) {
    memset(o, 0, sizeof *o);
    o->tow_ms = tow_ms;
    if (!dd) {
        o->state = s->state;
        add(o->flags, sizeof o->flags, "no-position");
        return;
    }
    if (s->state == FX_TRACK || s->state == FX_HOLD)
        st_track(s, tow_ms, dd, o);
    else
        st_search(s, tow_ms, dd, o);
}
```


---

### Task 2: Exact and scored on the recorded datasets

**Files:**
- Create: `tests/test_fx_solver.py`

- [ ] **Step 1: Write the test** (below).
- [ ] **Step 2: Run** `.venv/bin/python -m pytest tests/test_fx_solver.py -v -s -p no:asyncio`. Expected: 2 passed;
  exact mode `727 epochs, 0 mismatches` and `7194 epochs, 0 mismatches`; scored mode prints the agreement and
  `against the truth: C ... Python ...` with the C no more than 2 points behind.
- [ ] **Step 3: Commit** ("Tests: the C solver against the Python on the recorded datasets").

`tests/test_fx_solver.py`:

```python
"""The C solver (firmware/fusion/fx_solver.c and what it uses) against the Python on recorded datasets in data/.
Exact with the Python's search rankings replayed; with the C's own search, both are scored against the dataset's
truth. The vectors hold the recording location's sky, so they are written under build/ and never committed."""
import pathlib, shutil, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data/outdoor"
OUT = ROOT / "build/fx-vectors"


@pytest.fixture(scope="module")
def c_solver():
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return ROOT / "build/firmware-tests/test_solver"


@pytest.mark.parametrize("name", ["2026-12-09_static-north_12min", "2026-12-11_snowbank-imu_2h"])
def test_c_solver_matches_python_on_dataset(c_solver, name):
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"solver_{name}.csv"
    subprocess.run([sys.executable, str(ROOT / "tools/make_solver_vectors.py"), "--dataset", str(ds), "--out",
                    str(vec)], check=True)
    for args in ([str(vec)], ["--c-search", str(vec)]):
        r = subprocess.run([str(c_solver), *args], capture_output=True, text=True)
        print(r.stdout)
        assert r.returncode == 0, r.stdout + r.stderr
```


---

### Task 3: The solver on the Pico

**Files:**
- Create: `firmware/apps/search_bench/solver_case.h` (generated: `tools/make_solver_vectors.py --bench-header`)
- Modify: `firmware/apps/search_bench/main.c`

- [ ] **Step 1:** `.venv/bin/python tools/make_solver_vectors.py --bench-header firmware/apps/search_bench/solver_case.h`
- [ ] **Step 2:** Add `run_solver()` to the bench (below), build (`scripts/build_firmware.sh`: no warnings; check
  `arm-none-eabi-nm -S --size-sort build/firmware/search_bench.elf` for `solver` + `sum` + `ptab` + `minbits` < 60 KB).
- [ ] **Step 3:** `scripts/flash_firmware.sh build/firmware/search_bench.uf2`, read the port: `states as Python 15`,
  max heading diff below 1e-6; then `scripts/flash_firmware.sh` (the relay) back.
- [ ] **Step 4: Commit** ("Firmware: the C solver on the Pico in search_bench").

`firmware/apps/search_bench/main.c`:

```c
/* Times fx_search on the Pico (the current epoch alone and a stack of five) and the whole C solver over a synthetic
 * 15-epoch scenario (search, fix, track), printed over USB serial every 2 s.
 * Flash build/firmware/search_bench.uf2 (scripts/flash_firmware.sh); read its USB serial port. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "pico/stdlib.h"

#include "bench_case.h"
#include "fx_search.h"
#include "fx_solver.h"
#include "solver_case.h"

static fxs_cfg_t cfg;

static void run(const char *what, int n, int expected) {
    const fxs_epoch_t *stack[FXS_MAXSTACK];
    for (int i = 0; i < n; i++) stack[i] = &bench_epochs[BENCH_N - n + i];
    fxs_result_t r;
    uint32_t lo = UINT32_MAX, hi = 0;
    for (int k = 0; k < 5; k++) {
        uint64_t t0 = time_us_64();
        fxs_search(&cfg, stack, n, NULL, &r);
        uint32_t dt = (uint32_t)(time_us_64() - t0);
        if (dt < lo) lo = dt;
        if (dt > hi) hi = dt;
    }
    printf("%s: %lu..%lu us, status %d, cell %d (expected %d), ratio %.2f\n", what, (unsigned long)lo,
           (unsigned long)hi, (int)r.status, r.best, expected, r.ratio);
}

static fx_solver_t solver;

/* The scenario through a fresh solver: each step's time, state and heading against the Python's. */
static void run_solver(void) {
    fx_cfg_t c;
    fx_cfg_default(&c);
    fx_solver_init(&solver, &c);
    uint32_t worst[3] = {0, 0, 0}, total[3] = {0, 0, 0}, count[3] = {0, 0, 0};
    double max_dh = 0.0;
    int same = 0;
    for (int k = 0; k < SOLVER_BENCH_N; k++) {
        fx_solution_t sol;
        int before = solver.state;
        uint64_t t0 = time_us_64();
        fx_solver_step(&solver, solver_bench_dd[k].tow_ms, &solver_bench_dd[k], &sol);
        uint32_t dt = (uint32_t)(time_us_64() - t0);
        if (dt > worst[before]) worst[before] = dt;
        total[before] += dt;
        count[before]++;
        const char *names[3] = {"SEARCH", "TRACK", "HOLD"};
        same += !strcmp(names[sol.state], solver_bench_state[k]);
        if (sol.has_fix && !isnan(solver_bench_heading[k])) {
            double d = fabs(fmod(sol.heading_deg - solver_bench_heading[k] + 540.0, 360.0) - 180.0);
            if (d > max_dh) max_dh = d;
        }
    }
    printf("solver: %d epochs, states as Python %d, max heading diff %.6f deg\n", SOLVER_BENCH_N, same, max_dh);
    printf("  step from SEARCH: mean %lu us, worst %lu us (%lu steps); from TRACK: mean %lu us, worst %lu us "
           "(%lu steps)\n", (unsigned long)(count[0] ? total[0] / count[0] : 0), (unsigned long)worst[0],
           (unsigned long)count[0], (unsigned long)(count[1] ? total[1] / count[1] : 0), (unsigned long)worst[1],
           (unsigned long)count[1]);
}

int main(void) {
    stdio_init_all();
    fxs_init(&cfg, 0.893, 6, 10.0);
    for (;;) {
        sleep_ms(2000);
        printf("fx_search bench: %lu Hz, %d rows per epoch\n", (unsigned long)clock_get_hz(clk_sys),
               bench_epochs[BENCH_N - 1].n);
        run("1 epoch", 1, BENCH_BEST1);
        run("5 epochs", BENCH_N, BENCH_BEST5);
        run_solver();
    }
}
```


---

### Task 4: Record the results

- [ ] Spec "Measured" (phase 2 numbers), README (the new test), commit ("Pico solver: measured").
