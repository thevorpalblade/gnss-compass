# Pico fusion, phase 1 (fixed-point search in C): implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A C port of the search ranking in `compass/search.py` (stacked surface, local minima, best candidate,
ratio, window) that runs in integer arithmetic on the RP2040 and makes the same decisions as the Python.

**Architecture:** `firmware/fusion/fx_search.c` is pure C (no Pico SDK), so it builds into the host tests and the
firmware alike. The Python search is split so its ranking (`compass.search.rank`) can be compared with the C one
directly. `tools/make_search_vectors.py` writes the double differences each search sees and the Python's answer:
synthetic cases are committed, cases captured from recorded datasets go to `build/` only. A small Pico app,
`search_bench`, times the search on the device.

**Tech Stack:** C11 (host: cc with ASan/UBSan; device: Pico SDK 2.3.1, arm-none-eabi-gcc), Python 3.11 + numpy,
pytest (`.venv/bin/python -m pytest -q -p no:asyncio`).

**Spec:** `docs/superpowers/specs/2026-12-17-pico-fusion-design.md` (phase 1).

## Global Constraints

- Public repo: never commit `data/` recordings, coordinates or WiFi details. Vectors from datasets go under
  `build/` only; `tools/make_search_vectors.py --dataset` refuses any other output path.
- The Python solver's behaviour is unchanged by the refactor except for the one tie rule in Task 1; every
  existing test passes.
- Grid fixed at compile time: 144 azimuths x 37 tilts (`Config.grid_step_deg = 2.5`, `max_tilt_deg = 45`).
- Phase resolution F = 8 bits (1/256 cycle); verified sufficient (spec, "Measured").
- RAM for the search on the Pico: under 40 KB static.
- Commit messages end with:
  ```
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  Claude-Session: https://claude.ai/code/session_01AgQoQvwEu5UVUzGC6vH8ns
  ```

---

### Task 1: Split the ranking out of `compass.search.search`

**Files:**
- Modify: `compass/search.py` (the body of `search` after the count check)
- Test: `tests/test_search.py`

**Interfaces:**
- Produces: `compass.search.Rank(i1: tuple[int, int], s1: float, s2: float | None, ratio: float)` and
  `compass.search.rank(surfs: list[np.ndarray], cfg, grid, window=None) -> Rank | None` (None: the window
  leaves no candidate). `search()` uses it; its results are unchanged.
- Tie rule: a minimum counts as "far" from the best only when more than `2 * grid_step_deg + 1e-6` degrees
  away. Cells exactly two grid steps apart (5 deg, common along tilt) were decided by float rounding before.

- [x] **Step 1: Write the failing tests**

Append to `tests/test_search.py`:

```python
from compass.search import rank


def test_rank_matches_search():
    res, dd = run(91.3, 20.0, 0.03)
    r = rank([surface(dd, GRID)], CFG, GRID)
    b1 = GRID.B[np.ravel_multi_index(r.i1, GRID.shape)]
    N = np.round(dd.phi - dd.u @ b1 / dd.lam)
    assert np.array_equal(N, res.N) and r.ratio == res.ratio


def test_rank_two_steps_is_not_far():
    s = np.ones(GRID.shape)
    s[10, 10] = 0.1
    s[10, 12] = 0.2        # exactly 2 grid steps (5 deg) away in tilt: not a separate solution
    s[40, 10] = 0.4
    r = rank([s ** 2], CFG, GRID)
    assert r.i1 == (10, 10) and abs(r.s2 - 0.4) < 1e-12 and abs(r.ratio - 4.0) < 1e-9


def test_rank_window_without_cells_is_none():
    s = np.ones(len(GRID.B))       # surfaces are flat, as surface() returns them
    assert rank([s], CFG, GRID, (1.25, 0.0, 0.5, 6.0)) is None
```

- [x] **Step 2: Run them to see them fail**

Run: `.venv/bin/python -m pytest tests/test_search.py -q -p no:asyncio`
Expected: FAIL with `ImportError: cannot import name 'rank'`.

- [x] **Step 3: Implement**

In `compass/search.py`, add after `window_mask` and replace the part of `search` after the count check:

```python
@dataclass
class Rank:
    i1: tuple               # (azimuth index, tilt index) of the best candidate
    s1: float               # its rms fractional residual, cycles
    s2: float | None        # the best local minimum more than 2 grid steps from it, or None
    ratio: float            # s2 / s1 (inf without s2)


def rank(surfs, cfg, grid, window=None) -> Rank | None:
    """The stacked surface's best candidate and its ratio; None when the window leaves no candidate.
    firmware/fusion/fx_search.c implements the same ranking."""
    if window is not None:
        m = window_mask(grid, window)
        surfs = [np.where(m, s, np.inf) for s in surfs]
    if len(surfs) > 1:
        bests = [grid.az[np.unravel_index(int(np.argmin(s)), grid.shape)[0]] for s in surfs]
        if geo.circ_spread(bests) > cfg.stack_spread_deg:
            surfs = surfs[-1:]
    s = np.sqrt(np.mean(surfs, axis=0)).reshape(grid.shape)
    mins = minima(s)
    mins = mins[np.isfinite(s[mins[:, 0], mins[:, 1]])]
    if len(mins) == 0:
        return None
    i1 = (int(mins[0][0]), int(mins[0][1]))
    b1 = grid.B[np.ravel_multi_index(i1, grid.shape)]
    s1, s2 = float(s[i1]), None
    for m in mins[1:]:
        bm = grid.B[np.ravel_multi_index(tuple(m), grid.shape)]
        if _angle(b1, bm) > 2 * cfg.grid_step_deg + 1e-6:     # margin: exactly 2 steps is not far
            s2 = float(s[tuple(m)])
            break
    return Rank(i1, s1, s2, float("inf") if s2 is None else s2 / max(s1, 1e-9))


def search(stack, cfg, grid, window=None) -> SearchResult:
    """window: optional (az, tilt, half-width az, half-width tilt) in degrees; only candidates inside it
    are considered, and the ratio test is among them."""
    dd = stack[-1][0]
    systems = sorted(set(dd.sys))
    if len(dd) < cfg.min_dd:
        return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["count"])
    r = rank([s for _, s in stack], cfg, grid, window)
    if r is None:
        return SearchResult(False, n_dd=len(dd), systems=systems, reasons=["window"])
    ratio = r.ratio
    b, fit, N = grid.B[np.ravel_multi_index(r.i1, grid.shape)], None, None
    for _ in range(2):
        N = np.round(dd.phi - dd.u @ b / dd.lam)
        fit = solve_baseline(dd.u, dd.lam, dd.phi - N, cfg.baseline_m, cfg.sigma_phase_cyc,
                             cfg.sigma_len_m, b0=b)
        b = fit.b
    reasons = check(fit, systems, cfg, cfg.min_dd)
    if ratio < cfg.ratio_min:
        reasons.append("ratio")
    return SearchResult(not reasons, fit, N.astype(int), ratio, len(dd), systems, reasons)
```

- [x] **Step 4: Run the whole suite**

Run: `.venv/bin/python -m pytest -q -p no:asyncio`
Expected: all pass (the dataset tests included, when `data/` is present).

- [x] **Step 5: Commit**

```bash
git add compass/search.py tests/test_search.py
git commit -m "Search: split the ranking into rank(), for the C port; exactly 2 grid steps is not far"
```

---

### Task 2: C search and synthetic vectors

**Files:**
- Create: `firmware/fusion/fx_search.h`, `firmware/fusion/fx_search.c`
- Create: `tools/make_search_vectors.py`, `tests/vectors/search_cases.csv` (generated)
- Create: `firmware/tests/test_search.c`
- Modify: `scripts/test_firmware.sh`

**Interfaces:**
- Consumes: `compass.search.rank`, `Rank` (Task 1); `tests/synth.py` (`sky`, `epochs`, `unit`).
- Produces (C):
  - `void fxs_init(fxs_cfg_t *c, double baseline_m, int min_dd, double stack_spread_deg);`
  - `void fxs_search(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n, const fxs_window_t *win, fxs_result_t *out);`
    stack oldest first, the last epoch is the current one (as the Python stack).
  - `void fxs_cell_unit(int cell, double u[3]);` cell = `ia * FXS_NTILT + it`.
  - `fxs_epoch_t {int n; float g[FXS_MAXDD][3]; double phi[FXS_MAXDD];}`, `fxs_window_t {double az, tilt, ha, ht;}`,
    `fxs_result_t {fxs_status_t status; int best; uint32_t s1, s2; double ratio;}`, `FXS_OK/FXS_COUNT/FXS_WINDOW`.
- Produces (vectors): file format, one record per line:
  - `epoch,<id>,<n>` followed by n lines `row,<gE>,<gN>,<gU>,<phi fraction>` (ids count up from 0)
  - `case,<status>,<ia>,<it>,<ratio>,<fragile>,<has window>,<az>,<tilt>,<ha>,<ht>,<n>,<id1>,...,<idn>`
    (ia, it = -1 unless status is 0; ratio `inf` without a runner-up; fragile = 1 when the Python's
    stack-spread decision hangs on per-epoch minima within 5% of each other, a coin toss for both sides)
  - lines starting with `#` are comments.
- `tools/make_search_vectors.py [--dataset DIR --out build/... [--max-epochs N]] [--bench-header PATH]`

- [x] **Step 1: Write the vector generator**

`tools/make_search_vectors.py`:

```python
#!/usr/bin/env python3
"""Test vectors for the C search (firmware/fusion/fx_search.c): the double differences each search sees and the
Python's ranking (compass.search.rank). Default: synthetic cases into tests/vectors/search_cases.csv
(deterministic; commit it). --dataset replays a recording and captures every search the solver makes; that sky
gives away the recording location, so the output must be under build/ (never committed). --bench-header writes
the synthetic stack the Pico benchmark (firmware/apps/search_bench) runs."""
import argparse, itertools, math, pathlib, sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
for p in (ROOT, ROOT / "tests"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
import synth  # noqa: E402
from compass import geo, io, search, solver  # noqa: E402
from compass.config import Config  # noqa: E402
from compass.epochs import form_dd  # noqa: E402
from compass.orbits import EphStore  # noqa: E402

CFG = Config()
GRID = search.Grid(CFG)
OK, COUNT, WINDOW = 0, 1, 2


TIE = 1.05     # per-epoch minima within 5% of each other are a coin toss (to float rounding as much as to F bits)


def fragile(surfs, window) -> bool:
    """Whether the stack-spread decision in rank() hangs on a near-tie: some choice of each epoch's best azimuth,
    among azimuths whose best cell is within TIE of that epoch's minimum, decides it the other way."""
    if len(surfs) < 2:
        return False
    m = search.window_mask(GRID, window) if window is not None else np.ones(len(GRID.B), bool)
    opts = []
    for s in surfs:
        per_az = np.where(m, s, np.inf).reshape(GRID.shape).min(axis=1)
        opts.append(GRID.az[per_az <= TIE * per_az.min()])
    spreads = {geo.circ_spread(c) > CFG.stack_spread_deg for c in itertools.islice(itertools.product(*opts), 20000)}
    return len(spreads) > 1


def expected(dds, window):
    """(status, ia, it, ratio, fragile) as compass.search.rank decides."""
    if len(dds[-1]) < CFG.min_dd:
        return COUNT, -1, -1, 0.0, 0
    surfs = [search.surface(d, GRID) for d in dds]
    r = search.rank(surfs, CFG, GRID, window)
    if r is None:
        return WINDOW, -1, -1, 0.0, 0
    return OK, r.i1[0], r.i1[1], r.ratio, int(fragile(surfs, window))


class Writer:
    def __init__(self, f):
        self.f, self.ids, self.keep = f, {}, []   # keep: written DDSets stay alive, so id() is never reused

    def epoch(self, dd) -> int:
        k = self.ids.get(id(dd))
        if k is not None:
            return k
        k = self.ids[id(dd)] = len(self.ids)
        self.keep.append(dd)
        self.f.write(f"epoch,{k},{len(dd)}\n")
        g = dd.u / dd.lam[:, None]
        for i in range(len(dd)):
            self.f.write("row,%.9g,%.9g,%.9g,%.17g\n" % (*g[i], dd.phi[i] - math.floor(dd.phi[i])))
        return k

    def case(self, dds, window=None):
        ids = [self.epoch(d) for d in dds]
        status, ia, it, ratio, frag = expected(dds, window)
        w = (1, *window) if window is not None else (0, 0.0, 0.0, 0.0, 0.0)
        self.f.write("case,%d,%d,%d,%.17g,%d,%d,%.17g,%.17g,%.17g,%.17g,%d,%s\n"
                     % (status, ia, it, ratio, frag, *w, len(ids), ",".join(map(str, ids))))


def synth_stack(az, tilt, noise, seed, n=1, n_per_sys=6, az_step=0.0, systems="GEC"):
    sk = {k: v for k, v in synth.sky(n_per_sys, seed).items() if k[0] in systems}
    out = []
    for k in range(n):
        b = CFG.baseline_m * synth.unit(az + k * az_step, tilt)
        eb, er, g = synth.epochs(b, sk, 1000 * (k + 1), noise, seed + k)
        out.append(form_dd(eb, er, g, CFG))
    return out


def synthetic(w):
    for az, tilt in [(352.7, -6.0), (180.0, 0.0), (91.3, 20.0), (1.25, 44.0), (237.4, -38.0)]:
        for noise in (0.0, 0.03, 0.08):
            w.case(synth_stack(az, tilt, noise, seed=int(az)))
    for seed in range(6):                                          # stacks of 5, fewer satellites
        w.case(synth_stack(40.0 * seed + 7.0, 5.0, 0.08, seed, n=5, n_per_sys=4))
    w.case(synth_stack(10.0, 0.0, 0.03, 3, n=5, az_step=15.0))       # turning: spread > 10 deg, last epoch only
    dd = synth_stack(123.4, 3.0, 0.05, 7)
    w.case(dd, (123.4, 3.0, 3.0, 6.0))                               # window around the truth
    w.case(dd, (213.4, 3.0, 3.0, 6.0))                               # window elsewhere: its own best
    w.case(dd, (1.25, 0.0, 0.5, 6.0))                                # no grid azimuth inside: WINDOW
    w.case(synth_stack(50.0, 0.0, 0.0, 1, n_per_sys=3, systems="G"))  # 4 rows: COUNT


def dataset(w, path, max_epochs=None):
    orig = solver.search

    def capture(stack, cfg, grid, window=None):
        w.case([d for d, _ in stack], window)
        return orig(stack, cfg, grid, window)

    solver.search = capture
    try:
        store = EphStore()
        s = solver.Solver(CFG, store)
        for k, (b, r) in enumerate(io.replay(path, store)):
            if max_epochs is not None and k >= max_epochs:
                break
            s.step(b, r)
    finally:
        solver.search = orig


def bench_header(path):
    dds = synth_stack(352.7, -6.0, 0.03, 5, n=5)
    out = ["/* Generated by tools/make_search_vectors.py --bench-header: a synthetic stack (no real location). */",
           "#pragma once", '#include "fx_search.h"', f"#define BENCH_N {len(dds)}"]
    for n in (1, len(dds)):
        st, ia, it, _, _ = expected(dds[-n:], None)
        assert st == OK
        out.append(f"#define BENCH_BEST{n} {ia * len(GRID.tilt) + it}")
    out.append("static const fxs_epoch_t bench_epochs[BENCH_N] = {")
    for dd in dds:
        g = dd.u / dd.lam[:, None]
        rows = ", ".join("{%.9gf, %.9gf, %.9gf}" % tuple(x) for x in g)
        phis = ", ".join("%.17g" % (p - math.floor(p)) for p in dd.phi)
        out.append(f"    {{.n = {len(dd)}, .g = {{{rows}}}, .phi = {{{phis}}}}},")
    out.append("};")
    pathlib.Path(path).write_text("\n".join(out) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dataset", type=pathlib.Path, help="replay this dataset directory")
    ap.add_argument("--out", type=pathlib.Path, help="output file (with --dataset: under build/)")
    ap.add_argument("--max-epochs", type=int)
    ap.add_argument("--bench-header", type=pathlib.Path, help="write the Pico benchmark's stack here instead")
    a = ap.parse_args()
    if a.bench_header:
        bench_header(a.bench_header)
        return
    out = (a.out or ROOT / "tests/vectors/search_cases.csv").resolve()
    if a.dataset and (ROOT / "build").resolve() not in out.parents:
        ap.error("--dataset vectors reveal the recording location: --out must be under build/")
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w") as f:
        f.write("# generated by tools/make_search_vectors.py\n")
        w = Writer(f)
        if a.dataset:
            dataset(w, a.dataset, a.max_epochs)
        else:
            synthetic(w)


if __name__ == "__main__":
    main()
```

Run: `.venv/bin/python tools/make_search_vectors.py && grep -c ^case tests/vectors/search_cases.csv`
Expected: `26`.

- [x] **Step 2: Write the failing C test**

`firmware/tests/test_search.c`:

```c
/* Host tests for fx_search against the Python ranking (tools/make_search_vectors.py).
 * No argument: tests/vectors/search_cases.csv (synthetic), exact. With a path: dataset vectors under build/,
 * where near-ties may resolve differently: only decisions that matter are compared. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fx_search.h"

#ifndef VECTORS
#define VECTORS "tests/vectors"
#endif
#define RATIO_MIN 1.5      /* Config.ratio_min */
#define BAND 0.03          /* Python ratios this close to RATIO_MIN may decide either way */

static int fails, checks;
#define CHECK(c)                                                                 \
    do {                                                                         \
        checks++;                                                                \
        if (!(c)) {                                                              \
            fails++;                                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);                  \
        }                                                                        \
    } while (0)

static fxs_cfg_t cfg;
static fxs_epoch_t *eps;
static int n_eps, cap_eps;

static int near_cells(int a, int b) {      /* within one grid step in azimuth (wrapping) and tilt */
    int da = abs(a / FXS_NTILT - b / FXS_NTILT), dt = abs(a % FXS_NTILT - b % FXS_NTILT);
    if (da > FXS_NAZ / 2) da = FXS_NAZ - da;
    return da <= 1 && dt <= 1;
}

/* Within 3%, or both far above every threshold the solver uses (ratio_min 1.5, xcheck_ratio 2): with the truth
 * on a grid cell and no noise, the Python's ratio divides by a residual near 0, the C one by its 1/256-cycle floor. */
static int same_ratio(double c, double py) {
    if (isinf(py) || isinf(c)) return isinf(py) && isinf(c);
    return fabs(c / py - 1.0) < 0.03 || (c >= 10.0 && py >= 10.0);
}

static void run_file(const char *path, int strict) {
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    char line[4096];
    fxs_epoch_t *e = NULL;
    int n_case = 0, st_mis = 0, far_mis = 0, near_mis = 0, dec_mis = 0, tie_mis = 0;
    while (fgets(line, sizeof line, f)) {
        if (line[0] == '#') continue;
        char *tok = strtok(line, ",\n");
        if (!tok) continue;
        if (!strcmp(tok, "epoch")) {
            int id = atoi(strtok(NULL, ",\n"));
            if (id != n_eps) {
                printf("epoch ids out of order in %s\n", path);
                exit(2);
            }
            if (n_eps == cap_eps) eps = realloc(eps, (cap_eps = cap_eps ? 2 * cap_eps : 256) * sizeof *eps);
            e = &eps[n_eps++];
            e->n = 0;
            if (atoi(strtok(NULL, ",\n")) > FXS_MAXDD) {
                printf("too many rows in %s\n", path);
                exit(2);
            }
        } else if (!strcmp(tok, "row")) {
            for (int j = 0; j < 3; j++) e->g[e->n][j] = strtof(strtok(NULL, ",\n"), NULL);
            e->phi[e->n++] = strtod(strtok(NULL, ",\n"), NULL);
        } else if (!strcmp(tok, "case")) {
            int st = atoi(strtok(NULL, ",\n")), ia = atoi(strtok(NULL, ",\n")), it = atoi(strtok(NULL, ",\n"));
            double ratio = strtod(strtok(NULL, ",\n"), NULL);
            int frag = atoi(strtok(NULL, ",\n"));
            int has_w = atoi(strtok(NULL, ",\n"));
            fxs_window_t w;
            w.az = strtod(strtok(NULL, ",\n"), NULL);
            w.tilt = strtod(strtok(NULL, ",\n"), NULL);
            w.ha = strtod(strtok(NULL, ",\n"), NULL);
            w.ht = strtod(strtok(NULL, ",\n"), NULL);
            int n = atoi(strtok(NULL, ",\n"));
            const fxs_epoch_t *stack[FXS_MAXSTACK];
            for (int k = 0; k < n; k++) stack[k] = &eps[atoi(strtok(NULL, ",\n"))];
            fxs_result_t r;
            fxs_search(&cfg, stack, n, has_w ? &w : NULL, &r);
            n_case++;
            int best = st == FXS_OK ? ia * FXS_NTILT + it : -1;
            if (strict) {
                CHECK((int)r.status == st);
                if (st == FXS_OK && (int)r.status == st) {
                    CHECK(r.best == best);
                    CHECK(same_ratio(r.ratio, ratio));
                    if (r.best != best || !same_ratio(r.ratio, ratio))
                        printf("  case %d: C cell %d ratio %.4f, Python cell %d ratio %.4f\n", n_case, r.best,
                               r.ratio, best, ratio);
                }
                continue;
            }
            if ((int)r.status != st) {
                st_mis++;
                continue;
            }
            if (st != FXS_OK) continue;
            int py_ok = ratio >= RATIO_MIN, c_ok = r.ratio >= RATIO_MIN;
            if (py_ok != c_ok && fabs(ratio / RATIO_MIN - 1.0) > BAND) {
                if (frag) {
                    tie_mis++;
                    continue;
                }
                dec_mis++;
                printf("  case %d (%d epochs): C cell %d ratio %.4f, Python cell %d ratio %.4f\n", n_case, n,
                       r.best, r.ratio, best, ratio);
            }
            if (r.best != best) {
                if (frag) tie_mis++;
                else if (!near_cells(r.best, best) && py_ok) far_mis++;
                else near_mis++;
            }
        }
    }
    fclose(f);
    if (!strict) {
        printf("%s: %d cases, %d status, %d decision, %d far-best mismatches (not errors: %d near-best, "
               "%d decisions on a stack-spread near-tie)\n", path, n_case, st_mis, dec_mis, far_mis, near_mis, tie_mis);
        CHECK(n_case > 0);
        CHECK(st_mis == 0);
        CHECK(dec_mis == 0);
        CHECK(far_mis == 0);
    } else {
        CHECK(n_case == 26);
    }
}

static void test_cell_unit(void) {
    double u[3];
    fxs_cell_unit(0, u);                                     /* azimuth 0, tilt -45 */
    CHECK(fabs(u[0]) < 1e-12 && fabs(u[1] - sqrt(0.5)) < 1e-12 && fabs(u[2] + sqrt(0.5)) < 1e-12);
    fxs_cell_unit(36 * FXS_NTILT + 18, u);                   /* azimuth 90, tilt 0: east */
    CHECK(fabs(u[0] - 1) < 1e-12 && fabs(u[1]) < 1e-12 && fabs(u[2]) < 1e-12);
}

int main(int argc, char **argv) {
    fxs_init(&cfg, 0.893, 6, 10.0);
    test_cell_unit();
    run_file(argc > 1 ? argv[1] : VECTORS "/search_cases.csv", argc <= 1);
    printf("%d checks, %d failures\n", checks, fails);
    free(eps);
    return fails ? 1 : 0;
}
```

Add to `scripts/test_firmware.sh`, after the `test_imu` build line, and run it after `"$OUT/test_imu"`:

```bash
F="$ROOT/firmware/fusion"
cc "${CFLAGS[@]}" -I"$F" -DVECTORS="\"$ROOT/tests/vectors\"" "$F/fx_search.c" "$ROOT/firmware/tests/test_search.c" \
   -lm -o "$OUT/test_search"
```

```bash
"$OUT/test_search"
```

- [x] **Step 3: Run to see it fail**

Run: `scripts/test_firmware.sh`
Expected: compile error, `fx_search.h: No such file or directory`.

- [x] **Step 4: Implement**

`firmware/fusion/fx_search.h`:

```c
/* Fixed-point code-free sphere search: the ranking of compass/search.py (rank) in integer arithmetic.
 * Design: docs/superpowers/specs/2026-12-17-pico-fusion-design.md. Pure C (no Pico SDK): the host tests build it.
 * Not reentrant: fxs_search() works in static scratch (about 36 KB). */
#ifndef FX_SEARCH_H
#define FX_SEARCH_H

#include <stdint.h>

#define FXS_NAZ 144                       /* azimuth 0 .. 357.5 deg (Config.grid_step_deg = 2.5) */
#define FXS_NTILT 37                      /* tilt -45 .. 45 deg (Config.max_tilt_deg = 45) */
#define FXS_NCELL (FXS_NAZ * FXS_NTILT)   /* cell = ia * FXS_NTILT + it, as numpy's ravel of (az, tilt) */
#define FXS_STEP_DEG 2.5
#define FXS_TILT0_DEG (-45.0)
#define FXS_MAXDD 48                      /* double differences per epoch */
#define FXS_MAXSTACK 5                    /* Config.stack_k; older epochs beyond this are ignored */
#define FXS_FBITS 8                       /* phase resolution: 1/256 cycle */

typedef struct {
    int n;
    float g[FXS_MAXDD][3];      /* DDSet.u / DDSet.lam: ENU, cycles per metre; needs |g| < 16 / baseline_m (int32
                                   range; physically |g| <= 2 / 0.19 m, 9.4 cycles over 0.893 m) */
    double phi[FXS_MAXDD];      /* DDSet.phi, cycles; only the fractional part is used */
} fxs_epoch_t;

typedef struct {
    double baseline_m;          /* Config.baseline_m */
    int min_dd;                 /* Config.min_dd */
    double stack_spread_deg;    /* Config.stack_spread_deg */
    int32_t sin_az[FXS_NAZ], cos_az[FXS_NAZ];     /* Q14 */
    int32_t cos_t[FXS_NTILT], sin_t[FXS_NTILT];   /* Q14 */
    double sin_azd[FXS_NAZ], cos_azd[FXS_NAZ], sin_td[FXS_NTILT], cos_td[FXS_NTILT];
    double cos_far;             /* cos(2 grid steps + 1e-6 deg): runner-ups must be farther than this */
} fxs_cfg_t;

typedef struct {
    double az, tilt, ha, ht;    /* degrees: centre and half-widths, as compass.fusion.aid.window() */
} fxs_window_t;

typedef enum { FXS_OK = 0, FXS_COUNT = 1, FXS_WINDOW = 2 } fxs_status_t;

typedef struct {
    fxs_status_t status;        /* FXS_COUNT: the current epoch has fewer than min_dd rows;
                                   FXS_WINDOW: no candidate inside the window */
    int best;                   /* cell of the best candidate */
    uint32_t s1, s2;            /* stacked mean-square residual (units 2^-2F cycle^2) of the best candidate and
                                   of the best local minimum more than 2 grid steps away (UINT32_MAX: none) */
    double ratio;               /* sqrt(s2 / s1), as SearchResult.ratio; INFINITY without s2 */
} fxs_result_t;

void fxs_init(fxs_cfg_t *c, double baseline_m, int min_dd, double stack_spread_deg);
/* stack: oldest first, the last epoch is the current one; win may be NULL. */
void fxs_search(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n, const fxs_window_t *win,
                fxs_result_t *out);
void fxs_cell_unit(int cell, double u[3]);   /* the cell's unit baseline, ENU */

#endif
```

`firmware/fusion/fx_search.c`:

```c
#include "fx_search.h"

#include <math.h>
#include <stdlib.h>

#ifdef FX_ON_PICO
#define FX_HOT __attribute__((noinline, section(".time_critical.fx_search")))   /* RAM, not XIP flash */
#else
#define FX_HOT
#endif

#define PI 3.14159265358979323846
#define ONE (1 << FXS_FBITS)
#define MASK (ONE - 1)
#define HALF (ONE / 2)

static uint32_t sum[FXS_NCELL];              /* the stack's sum of per-epoch mean-square residuals */
static int16_t ptab[FXS_NAZ][FXS_MAXDD];     /* L (gE sinA + gN cosA), 1/ONE cycle */
static uint8_t minbits[(FXS_NCELL + 7) / 8];

static double rad(double d) { return d * (PI / 180.0); }

void fxs_init(fxs_cfg_t *c, double baseline_m, int min_dd, double stack_spread_deg) {
    c->baseline_m = baseline_m;
    c->min_dd = min_dd;
    c->stack_spread_deg = stack_spread_deg;
    for (int a = 0; a < FXS_NAZ; a++) {
        double A = rad(a * FXS_STEP_DEG);
        c->sin_azd[a] = sin(A);
        c->cos_azd[a] = cos(A);
        c->sin_az[a] = (int32_t)lrint(c->sin_azd[a] * 16384.0);
        c->cos_az[a] = (int32_t)lrint(c->cos_azd[a] * 16384.0);
    }
    for (int t = 0; t < FXS_NTILT; t++) {
        double T = rad(FXS_TILT0_DEG + t * FXS_STEP_DEG);
        c->sin_td[t] = sin(T);
        c->cos_td[t] = cos(T);
        c->cos_t[t] = (int32_t)lrint(c->cos_td[t] * 16384.0);
        c->sin_t[t] = (int32_t)lrint(c->sin_td[t] * 16384.0);
    }
    c->cos_far = cos(rad(2 * FXS_STEP_DEG + 1e-6));
}

void fxs_cell_unit(int cell, double u[3]) {
    double A = rad((cell / FXS_NTILT) * FXS_STEP_DEG), T = rad(FXS_TILT0_DEG + (cell % FXS_NTILT) * FXS_STEP_DEG);
    u[0] = cos(T) * sin(A);
    u[1] = cos(T) * cos(A);
    u[2] = sin(T);
}

/* compass.search.window_mask, per axis */
static void window_masks(const fxs_window_t *w, uint8_t maz[FXS_NAZ], uint8_t mt[FXS_NTILT]) {
    for (int a = 0; a < FXS_NAZ; a++) {
        double d = fmod(a * FXS_STEP_DEG - w->az + 180.0, 360.0);
        if (d < 0) d += 360.0;
        maz[a] = fabs(d - 180.0) <= w->ha;
    }
    for (int t = 0; t < FXS_NTILT; t++) mt[t] = fabs(FXS_TILT0_DEG + t * FXS_STEP_DEG - w->tilt) <= w->ht;
}

/* One epoch's mean-square fractional residual, added to sum (or replacing it when first); returns the cell of its
 * own minimum inside the window. Integer only: the geometry in 1/(ONE * 16) cycle against Q14 azimuth tables gives
 * ptab; per tilt row, q = phi - L sinT gU (+ rounding) in 1/(ONE * 2^14) cycle, so the inner loop is
 * q - cosT * ptab, whose fractional cycle is its low 22 bits: shift them to the top, sign-extend back down. */
#define SH 14
#define UP (32 - SH - FXS_FBITS)
static FX_HOT int epoch_surface(const fxs_cfg_t *c, const fxs_epoch_t *e, const uint8_t *maz, const uint8_t *mt,
                                int first) {
    int32_t ph[FXS_MAXDD], ge[FXS_MAXDD], gn[FXS_MAXDD], gu[FXS_MAXDD], q[FXS_MAXDD];
    int n = e->n;
    double s = c->baseline_m * ONE;
    for (int k = 0; k < n; k++) {
        ph[k] = (int32_t)lrint((e->phi[k] - floor(e->phi[k])) * ONE) & MASK;
        ge[k] = (int32_t)lrint(s * 16.0 * e->g[k][0]);
        gn[k] = (int32_t)lrint(s * 16.0 * e->g[k][1]);
        gu[k] = (int32_t)lrint(s * e->g[k][2]);
    }
    for (int a = 0; a < FXS_NAZ; a++) {
        int32_t sa = c->sin_az[a], ca = c->cos_az[a];
        for (int k = 0; k < n; k++) ptab[a][k] = (int16_t)((ge[k] * sa + gn[k] * ca + (1 << 17)) >> 18);
    }
    int best = 0;
    uint32_t bv = UINT32_MAX;
    for (int t = 0; t < FXS_NTILT; t++) {
        int32_t ct = c->cos_t[t], st = c->sin_t[t];
        for (int k = 0; k < n; k++) q[k] = (ph[k] << SH) - st * gu[k] + (1 << (SH - 1));
        for (int a = 0; a < FXS_NAZ; a++) {
            const int16_t *p = ptab[a];
            uint32_t acc = 0;
            int k = 0;
            for (; k + 1 < n; k += 2) {      /* unrolled by two: the loop overhead is a third of the work */
                int32_t r0 = (int32_t)((uint32_t)(q[k] - ct * p[k]) << UP) >> (32 - FXS_FBITS);
                int32_t r1 = (int32_t)((uint32_t)(q[k + 1] - ct * p[k + 1]) << UP) >> (32 - FXS_FBITS);
                acc += (uint32_t)(r0 * r0) + (uint32_t)(r1 * r1);
            }
            if (k < n) {
                int32_t r = (int32_t)((uint32_t)(q[k] - ct * p[k]) << UP) >> (32 - FXS_FBITS);
                acc += (uint32_t)(r * r);
            }
            int cell = a * FXS_NTILT + t;
            uint32_t m = n ? acc / (uint32_t)n : 0;
            sum[cell] = first ? m : sum[cell] + m;
            if (maz[a] && mt[t] && (m < bv || (m == bv && cell < best))) {
                bv = m;
                best = cell;
            }
        }
    }
    return best;
}

/* compass.search.minima: cells <= all 8 neighbours (azimuth wraps, tilt does not; cells outside the window count
 * as +inf), inside the window */
static FX_HOT void find_minima(const uint8_t *maz, const uint8_t *mt) {
    for (int i = 0; i < (int)sizeof minbits; i++) minbits[i] = 0;
    for (int a = 0; a < FXS_NAZ; a++) {
        if (!maz[a]) continue;
        int rows[3] = {a ? a - 1 : FXS_NAZ - 1, a, a + 1 < FXS_NAZ ? a + 1 : 0};
        for (int t = 0; t < FXS_NTILT; t++) {
            if (!mt[t]) continue;
            int cell = a * FXS_NTILT + t;
            uint32_t v = sum[cell];
            int t0 = t ? t - 1 : 0, t1 = t + 1 < FXS_NTILT ? t + 1 : t, ok = 1;
            for (int i = 0; i < 3 && ok; i++) {
                if (!maz[rows[i]]) continue;
                const uint32_t *row = &sum[rows[i] * FXS_NTILT];
                for (int t2 = t0; t2 <= t1; t2++)
                    if (mt[t2] && v > row[t2]) {
                        ok = 0;
                        break;
                    }
            }
            if (ok) minbits[cell >> 3] |= (uint8_t)(1u << (cell & 7));
        }
    }
}

static int is_min(int cell) { return minbits[cell >> 3] >> (cell & 7) & 1; }

/* more than 2 grid steps apart (compass.search.rank's runner-up rule), by dot product: no trig per call */
static int far_apart(const fxs_cfg_t *c, int c1, int c2) {
    int a1 = c1 / FXS_NTILT, t1 = c1 % FXS_NTILT, a2 = c2 / FXS_NTILT, t2 = c2 % FXS_NTILT;
    double d = c->cos_td[t1] * c->cos_td[t2] * (c->cos_azd[a1] * c->cos_azd[a2] + c->sin_azd[a1] * c->sin_azd[a2]) +
               c->sin_td[t1] * c->sin_td[t2];
    return d < c->cos_far;
}

void fxs_search(const fxs_cfg_t *c, const fxs_epoch_t *const *stack, int n, const fxs_window_t *win,
                fxs_result_t *out) {
    *out = (fxs_result_t){.status = FXS_COUNT, .best = -1, .s1 = UINT32_MAX, .s2 = UINT32_MAX, .ratio = 0.0};
    if (n < 1 || stack[n - 1]->n < c->min_dd) return;
    if (n > FXS_MAXSTACK) {
        stack += n - FXS_MAXSTACK;
        n = FXS_MAXSTACK;
    }
    uint8_t maz[FXS_NAZ], mt[FXS_NTILT];
    if (win) {
        window_masks(win, maz, mt);
    } else {
        for (int a = 0; a < FXS_NAZ; a++) maz[a] = 1;
        for (int t = 0; t < FXS_NTILT; t++) mt[t] = 1;
    }
    int bests[FXS_MAXSTACK];
    for (int i = 0; i < n; i++) bests[i] = epoch_surface(c, stack[i], maz, mt, i == 0) / FXS_NTILT;
    /* stacking while the best azimuths disagree (turning) smears the surface: use the current epoch alone */
    int spread = 0;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            int d = abs(bests[i] - bests[j]);
            if (d > FXS_NAZ - d) d = FXS_NAZ - d;
            if (d > spread) spread = d;
        }
    if (n > 1 && spread * FXS_STEP_DEG > c->stack_spread_deg)
        epoch_surface(c, stack[n - 1], maz, mt, 1);     /* rare: recomputing beats keeping a copy (10.6 KB) */

    find_minima(maz, mt);
    int b1 = -1;
    for (int j = 0; j < FXS_NCELL; j++)
        if (is_min(j) && (b1 < 0 || sum[j] < sum[b1])) b1 = j;
    if (b1 < 0) {
        out->status = FXS_WINDOW;
        return;
    }
    int b2 = -1;
    for (int j = 0; j < FXS_NCELL; j++)
        if (is_min(j) && j != b1 && (b2 < 0 || sum[j] < sum[b2]) && far_apart(c, b1, j))
            b2 = j;
    out->status = FXS_OK;
    out->best = b1;
    out->s1 = sum[b1];
    if (b2 >= 0) {
        out->s2 = sum[b2];
        out->ratio = sqrt((double)out->s2 / (double)(out->s1 ? out->s1 : 1));
    } else {
        out->ratio = INFINITY;
    }
}
```

- [x] **Step 5: Run the host tests**

Run: `scripts/test_firmware.sh`
Expected: the last line `N checks, 0 failures` for `test_search`. A strict failure prints the case: a noisy
synthetic case whose two best cells nearly tie is a vector problem, not a C one; replace its seed in
`synthetic()` and regenerate, and say so in the commit message.

- [x] **Step 6: Commit**

```bash
git add firmware/fusion tools/make_search_vectors.py tests/vectors/search_cases.csv firmware/tests/test_search.c scripts/test_firmware.sh
git commit -m "Firmware: fixed-point search ranking in C, checked against the Python on synthetic vectors"
```

---

### Task 3: Equivalence on the recorded datasets

**Files:**
- Create: `tests/test_fx_search.py`

**Interfaces:**
- Consumes: `tools/make_search_vectors.py --dataset ... --out build/fx-vectors/<name>.csv [--max-epochs N]`,
  `build/firmware-tests/test_search <path>` (Task 2; lenient mode, exit status 0 on success).

- [x] **Step 1: Write the test**

`tests/test_fx_search.py`:

```python
"""The C search (firmware/fusion/fx_search.c) against the Python on recorded datasets in data/. The vectors hold
the recording location's sky, so they are written under build/ and never committed."""
import pathlib, shutil, subprocess, sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA = ROOT / "data/outdoor"
OUT = ROOT / "build/fx-vectors"


@pytest.fixture(scope="module")
def c_search():
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    r = subprocess.run(["bash", str(ROOT / "scripts/test_firmware.sh")], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    return ROOT / "build/firmware-tests/test_search"


@pytest.mark.parametrize("name,max_epochs", [("2026-12-09_static-north_12min", None),
                                             ("2026-12-11_snowbank-imu_2h", 1800)])
def test_c_search_matches_python_on_dataset(c_search, name, max_epochs):
    ds = DATA / name
    if not ds.is_dir():
        pytest.skip(f"{ds} not present")
    vec = OUT / f"{name}.csv"
    cmd = [sys.executable, str(ROOT / "tools/make_search_vectors.py"), "--dataset", str(ds), "--out", str(vec)]
    if max_epochs:
        cmd += ["--max-epochs", str(max_epochs)]
    subprocess.run(cmd, check=True)
    r = subprocess.run([str(c_search), str(vec)], capture_output=True, text=True)
    print(r.stdout)
    assert r.returncode == 0, r.stdout + r.stderr
```

- [x] **Step 2: Run it**

Run: `.venv/bin/python -m pytest tests/test_fx_search.py -v -s -p no:asyncio`
Expected: 2 passed, each printing `... 0 status, 0 decision, 0 far-best mismatches (...)`. Found while
executing: 3 stacks on the 2 h dataset decided the spread rule differently because one noisy epoch had two far
minima within 1.5-3% (145 vs 50 deg); hence the fragile flag. About 5% of cases are fragile. Any mismatch is a real
finding: report the case (Python vs C cell and ratio) instead of widening the tolerance.

- [x] **Step 3: Commit**

```bash
git add tests/test_fx_search.py
git commit -m "Tests: the C search against the Python on the recorded datasets (vectors under build/ only)"
```

---

### Task 4: Pico benchmark app

**Files:**
- Create: `firmware/apps/search_bench/main.c`, `firmware/apps/search_bench/bench_case.h` (generated)
- Modify: `firmware/CMakeLists.txt`

**Interfaces:**
- Consumes: `fxs_init`, `fxs_search` (Task 2); `tools/make_search_vectors.py --bench-header PATH`.
- Produces: `build/firmware/search_bench.uf2`; over USB serial every 2 s:
  `1 epoch: <min>..<max> us, status 0, cell <c> (expected <e>), ratio <r>` and the same for `5 epochs`.

- [x] **Step 1: Generate the benchmark stack**

Run: `.venv/bin/python tools/make_search_vectors.py --bench-header firmware/apps/search_bench/bench_case.h`
Expected: the header defines `BENCH_N 5`, `BENCH_BEST1`, `BENCH_BEST5` and `bench_epochs`.

- [x] **Step 2: Write the app**

`firmware/apps/search_bench/main.c`:

```c
/* Times fx_search on the Pico: the current epoch alone and a stack of five, printed over USB serial every 2 s.
 * Flash build/firmware/search_bench.uf2; read with e.g. `picocom /dev/ttyACM0`. */
#include <stdio.h>

#include "hardware/clocks.h"
#include "pico/stdlib.h"

#include "bench_case.h"
#include "fx_search.h"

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

int main(void) {
    stdio_init_all();
    fxs_init(&cfg, 0.893, 6, 10.0);
    for (;;) {
        sleep_ms(2000);
        printf("fx_search bench: %lu Hz, %d rows per epoch\n", (unsigned long)clock_get_hz(clk_sys),
               bench_epochs[BENCH_N - 1].n);
        run("1 epoch", 1, BENCH_BEST1);
        run("5 epochs", BENCH_N, BENCH_BEST5);
    }
}
```

In `firmware/CMakeLists.txt`, before the strict-warnings block:

```cmake
# Heading solver experiment (docs/superpowers/specs/2026-12-17-pico-fusion-design.md): pure-C sources, also
# built by the host tests.
add_library(fx_fusion INTERFACE)
target_sources(fx_fusion INTERFACE ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_search.c)
target_include_directories(fx_fusion INTERFACE ${CMAKE_CURRENT_LIST_DIR}/fusion)
target_compile_definitions(fx_fusion INTERFACE FX_ON_PICO=1)

add_executable(search_bench apps/search_bench/main.c)
target_link_libraries(search_bench fx_fusion pico_stdlib)
pico_enable_stdio_usb(search_bench 1)
pico_enable_stdio_uart(search_bench 0)
pico_add_extra_outputs(search_bench)
```

and add `${CMAKE_CURRENT_LIST_DIR}/fusion/*.c` to the `FW_OWN_SOURCES` glob.

- [x] **Step 3: Build**

Run: `scripts/build_firmware.sh`
Expected: both `gnss_relay.uf2` and `search_bench.uf2` listed, without warnings from our sources;
`search_bench` RAM under 40 KB plus the SDK's own (`arm-none-eabi-size build/firmware/search_bench.elf`), and
`arm-none-eabi-nm build/firmware/search_bench.elf | grep epoch_surface` at a 0x2000xxxx (RAM) address. Found while
executing: without `noinline` GCC inlined it into `fxs_search` in flash, dropping the section; and a separate
per-epoch buffer put the search at 46 KB, so epochs now add straight into the sum (a spread reset recomputes
the current epoch): 35.8 KB.

- [x] **Step 4: Commit**

```bash
git add firmware/apps/search_bench firmware/CMakeLists.txt
git commit -m "Firmware: search_bench, timing the C search on the Pico"
```

- [x] **Step 5: Measure on the device (needs the user: BOOTSEL and flashing)**

Flash `build/firmware/search_bench.uf2` (`scripts/flash_firmware.sh`, added while executing: a 1200-baud touch on
the relay's log port now reboots it into BOOTSEL), read the USB serial
port, and check `cell` equals `expected` and `status 0`. Then flash `gnss_relay.uf2` back.

---

### Task 5: Record the results

**Files:**
- Modify: `docs/superpowers/specs/2026-12-17-pico-fusion-design.md` ("Measured")
- Modify: `README.md` (Common tasks: the bench and the dataset equivalence test)

- [x] **Step 1: Write down the measured numbers**

Add the device timings (1 epoch and 5 epochs, clock, rows), RAM from `arm-none-eabi-size`, and the dataset
equivalence counts from Task 3 under "Measured" in the spec. Add to README's Common tasks:

```sh
# Pico solver experiment (branch feature/pico-fusion): the C search against the Python, and its timing on the Pico
.venv/bin/python -m pytest tests/test_fx_search.py -v -s -p no:asyncio
scripts/build_firmware.sh   # then flash build/firmware/search_bench.uf2 and read its USB serial port
```

- [x] **Step 2: Commit**

```bash
git add docs/superpowers/specs/2026-12-17-pico-fusion-design.md README.md
git commit -m "Pico search: measured timing and equivalence"
```
