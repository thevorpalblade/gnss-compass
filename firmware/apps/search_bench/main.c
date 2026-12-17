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
