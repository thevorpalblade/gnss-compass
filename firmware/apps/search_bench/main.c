/* Times fx_search on the Pico (the current epoch alone, a stack of five, and a stack of five with four gyro-rotated
 * epochs), the C solver over a synthetic 15-epoch scenario (search, fix, track), the whole pipeline from raw bytes
 * (fx_compass) over the synthetic receiver pair in tests/vectors/stream_synth (40 epochs), and the filter and fusion
 * (fx_fusion) on a simulated turning boat, printed over USB serial every 2 s.
 * Flash build/firmware/search_bench.uf2 (scripts/flash_firmware.sh); read its USB serial port. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hardware/clocks.h"
#include "pico/stdlib.h"

#include "bench_case.h"
#include "fx_compass.h"
#include "fx_fusion.h"
#include "fx_search.h"
#include "fx_solver.h"
#include "solver_case.h"
#include "stream_case.h"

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

/* the same stack with its four older epochs rotated by the identity: the rotated path must find the same cell */
static void run_rot(void) {
    const fxs_epoch_t *stack[FXS_MAXSTACK];
    const fxs_rot_t *rot[FXS_MAXSTACK];
    static fxs_rot_t rots[FXS_MAXSTACK];
    const double I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, u1[3] = {0.6, 0.8, 0.0};
    for (int i = 0; i < BENCH_N; i++) {
        stack[i] = &bench_epochs[i];
        fxs_make_rot(I, u1, &rots[i]);
        rot[i] = i < BENCH_N - 1 ? &rots[i] : NULL;
    }
    fxs_result_t r;
    uint32_t lo = UINT32_MAX, hi = 0;
    for (int k = 0; k < 5; k++) {
        uint64_t t0 = time_us_64();
        fxs_search_rot(&cfg, stack, rot, BENCH_N, NULL, &r);
        uint32_t dt = (uint32_t)(time_us_64() - t0);
        if (dt < lo) lo = dt;
        if (dt > hi) hi = dt;
    }
    printf("5 epochs, 4 rotated: %lu..%lu us, status %d, cell %d (expected %d), ratio %.2f\n", (unsigned long)lo,
           (unsigned long)hi, (int)r.status, r.best, BENCH_BEST5, r.ratio);
}

/* -- filter and fusion: a boat still for 3 s then turning 2 deg/s, 104 Hz IMU, a fix per second arriving 0.3 s late ------------- */
static fxu_t fu;

static void run_fusion(void) {
    const double PI_ = 3.14159265358979323846, rate = 2.0, hdg0 = 30.0;
    const int64_t t0 = (int64_t)2400 * 604800 * 1000000 + 100 * 1000000LL;   /* GPS week 2400, tow 100 s */
    const int64_t dt_us = 9615, late_us = 300000, still_us = 3000000;
    fxf_params_t p;
    fxf_params_default(&p);
    fxu_init(&fu, 1, 0.0, 2.0, &p);
    uint32_t imu_n = 0, imu_sum = 0, imu_max = 0, fix_n = 0, fix_sum = 0, fix_max = 0, aid_n = 0, aid_sum = 0,
             aid_max = 0;
    int next_fix = 1, n_rot_ok = 0;
    for (int64_t t = t0; t < t0 + 60 * 1000000LL; t += dt_us) {
        double w = t >= t0 + still_us ? rate * PI_ / 180.0 : 0.0;    /* still at first: the filter takes the bias */
        fx_imu_t s = {t, {0.0, 0.0, w}, {0.0, 0.0, -9.80665}};
        uint64_t a = time_us_64();
        fxu_imu(&fu, &s);
        uint32_t d = (uint32_t)(time_us_64() - a);
        imu_n++, imu_sum += d;
        if (d > imu_max) imu_max = d;
        int64_t ep = t0 + next_fix * 1000000LL;
        if (t < ep + late_us) continue;
        int32_t tow_ms = (int32_t)((ep / 1000) % (604800LL * 1000));
        /* the solver's questions for this epoch: one prediction, four rotations (a stack of five) */
        a = time_us_64();
        fx_pred_t pr;
        fxu_predict(&fu, tow_ms, &pr);
        for (int k = 1; k <= 4; k++) {
            double M[3][3], u1[3];
            n_rot_ok += fxu_rotation(&fu, tow_ms - 1000 * k, tow_ms, M, u1) == 0;
        }
        d = (uint32_t)(time_us_64() - a);
        aid_n++, aid_sum += d;
        if (d > aid_max) aid_max = d;
        double hdg = hdg0 + rate * fmax(0.0, (double)(ep - t0 - still_us) / 1e6), az = (hdg + 90.0) * PI_ / 180.0;
        fx_solution_t sol;
        memset(&sol, 0, sizeof sol);
        sol.tow_ms = tow_ms, sol.state = FX_TRACK, sol.has_fix = 1;
        sol.sigma_heading_deg = sol.sigma_roll_deg = 0.2;
        sol.baseline[0] = 0.893 * sin(az), sol.baseline[1] = 0.893 * cos(az), sol.baseline[2] = 0.0;
        a = time_us_64();
        fxu_on_solution(&fu, &sol);
        d = (uint32_t)(time_us_64() - a);
        fix_n++, fix_sum += d;
        if (d > fix_max) fix_max = d;
        next_fix++;
    }
    double h = 0.0, sg = 0.0, truth = fmod(hdg0 + rate * (60.0 - still_us / 1e6), 360.0);
    int has = fxu_heading(&fu, &h, &sg);
    printf("fusion: 60 s, filter state %d, fixes %d accepted %d, rotations %d of %lu, heading %s%.3f (truth %.3f) "
           "sigma %.3f deg\n", fu.filter.state, fu.counts.fixes, fu.counts.accepted, n_rot_ok,
           (unsigned long)(4 * aid_n), has ? "" : "none ", h, truth, sg);
    printf("  per IMU sample mean %lu us worst %lu us (%lu samples, %.1f%% of a core at 104 Hz); per fix mean %lu "
           "worst %lu us; aid per epoch (predict + 4 rotations) mean %lu worst %lu us\n",
           (unsigned long)(imu_sum / imu_n), (unsigned long)imu_max, (unsigned long)imu_n,
           100.0 * (double)imu_sum / (double)imu_n * 104.0 / 1e6, (unsigned long)(fix_sum / fix_n),
           (unsigned long)fix_max, (unsigned long)(aid_sum / aid_n), (unsigned long)aid_max);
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
        fx_solver_step(&solver, solver_bench_dd[k].tow_ms, &solver_bench_dd[k], NULL, &sol);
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

/* -- the pipeline from raw bytes -------------------------------------------------------------------------- */
static fx_compass_t comp;
static struct {
    int k, same;
    double max_dh;
    uint32_t step_us, step_max[3], step_sum[3], step_n[3], geom_us;
} sr;

static void paired(void *ctx, const fx_epoch_t *base, const fx_epoch_t *rover) {
    (void)ctx;
    int before = comp.solver.state;
    uint64_t t0 = time_us_64();
    fx_compass_step(&comp, base, rover);
    uint32_t dt = (uint32_t)(time_us_64() - t0);
    sr.step_us += dt;
    if (dt > sr.step_max[before]) sr.step_max[before] = dt;
    sr.step_sum[before] += dt;
    sr.step_n[before]++;
    if (sr.k < STREAM_EPOCHS) {
        const char *names[3] = {"SEARCH", "TRACK", "HOLD"};
        sr.same += !strcmp(names[comp.sol.state], stream_state[sr.k]);
        if (comp.sol.has_fix && !isnan(stream_heading[sr.k])) {
            double d = fabs(fmod(comp.sol.heading_deg - stream_heading[sr.k] + 540.0, 360.0) - 180.0);
            if (d > sr.max_dh) sr.max_dh = d;
        }
    }
    sr.k++;
    if (comp.has_llh) {                                /* geometry alone, again: */
        uint64_t g0 = time_us_64();
        uint64_t want[3];
        for (int w = 0; w < 3; w++) want[w] = base->sats[w] & rover->sats[w];
        fx_geometry(&comp.store, want, base->tow_ms, comp.llh, &comp.geom);
        sr.geom_us += (uint32_t)(time_us_64() - g0);
    }
}

static void got_epoch(void *ctx, const fx_epoch_t *ep) { fx_pair_add(&comp.pair, (int)(intptr_t)ctx, ep, paired, NULL); }

static void run_stream(void) {
    fx_cfg_t c;
    fx_cfg_default(&c);
    fx_compass_init(&comp, &c, NULL, NULL);
    memset(&sr, 0, sizeof sr);
    uint32_t total = 0;
    for (int i = 0; i < STREAM_FEEDS; i++) {
        int role = stream_feed[i][0];
        const unsigned char *bytes = role ? stream_rover : stream_base;
        uint64_t t0 = time_us_64();
        fx_rx_feed(&comp.rx[role], bytes + stream_feed[i][1], (int)(stream_feed[i][2] - stream_feed[i][1]),
                   got_epoch, (void *)(intptr_t)role);
        total += (uint32_t)(time_us_64() - t0);
    }
    uint32_t decode = total - sr.step_us - sr.geom_us;   /* bytes -> epochs, pairing */
    printf("stream: %d epochs, states as Python %d of %d, max heading diff %.6f deg\n", sr.k, sr.same, STREAM_EPOCHS,
           sr.max_dh);
    printf("  per epoch: decode %lu us, geometry %lu us; step (locks, geometry, double differences, solver) from "
           "SEARCH mean %lu worst %lu us, from TRACK mean %lu worst %lu us\n",
           (unsigned long)(decode / (sr.k ? sr.k : 1)), (unsigned long)(sr.geom_us / (sr.k ? sr.k : 1)),
           (unsigned long)(sr.step_n[0] ? sr.step_sum[0] / sr.step_n[0] : 0), (unsigned long)sr.step_max[0],
           (unsigned long)(sr.step_n[1] ? sr.step_sum[1] / sr.step_n[1] : 0), (unsigned long)sr.step_max[1]);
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
        run_rot();
        run_solver();
        run_stream();
        run_fusion();
    }
}
