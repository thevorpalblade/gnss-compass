#include "compass_core.h"

#include <malloc.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "usb_cdc.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/util/queue.h"

#define PAINT 0xC0FFEE11u
#define PIECE 512

enum { MSG_IMU = 1, MSG_SPEED = 2 };

typedef struct {
    int64_t t_us;
    float g[3], a[3];                  /* MSG_SPEED: g[0] is the speed, m/s */
    uint8_t kind;
} msg_t;

extern uint32_t __StackOneBottom, __StackOneTop;
extern char __end__, __HeapLimit;

static queue_t in_q, out_q, mount_q;
static fxn_mount_t mount;              /* core 0's copy: the status, and core 1's start */
static uint32_t launched_ms, restarts; /* core 0 */
static ring_t *rings[2];
static fxn_t node;                     /* core 1 only */
static uint8_t piece[PIECE];

/* written by core 1, read by core 0 for the status (32-bit words: torn reads are not possible) */
static volatile struct {
    uint32_t alive_ms, epochs, fed, published, out_dropped, imu_samples;
    uint32_t lost[2];
    uint32_t worst_bytes_us, worst_imu_us, sum_bytes_us, n_bytes;
    uint32_t in_high;
    int32_t state, last_tow;
} st;
static volatile uint32_t imu_dropped;  /* core 0 */

static void on_out(void *ctx, const fxn_out_t *o) {
    (void)ctx;
    if (o->kind == FXN_FIX) {
        st.state = o->state;
        st.last_tow = o->tow_ms;
    }
    if (!queue_try_add(&out_q, o)) st.out_dropped++;
}

static void drain_inputs(void) {
    uint32_t level = queue_get_level(&in_q);
    if (level > st.in_high) st.in_high = level;
    msg_t m;
    while (queue_try_remove(&in_q, &m)) {
        if (m.kind == MSG_SPEED) {
            fxn_speed(&node, m.g[0]);
            continue;
        }
        fx_imu_t s = {.t_us = m.t_us};
        for (int i = 0; i < 3; i++) s.gyro[i] = m.g[i], s.acc[i] = m.a[i];
        uint32_t t0 = time_us_32();
        fxn_imu(&node, &s);
        uint32_t dt = time_us_32() - t0;
        if (dt > st.worst_imu_us) st.worst_imu_us = dt;
        st.imu_samples++;
    }
}

static void core1_main(void) {
    flash_safe_execute_core_init();    /* so core 0 can still save the settings to flash */
    fxn_mount_t m = mount;             /* written before the launch, which orders it */
    fxn_init(&node, &m, on_out, NULL);
    uint32_t cur[2] = {ring_head(rings[0]), ring_head(rings[1])};
    for (;;) {
        st.alive_ms = to_ms_since_boot(get_absolute_time());
        if (queue_try_remove(&mount_q, &m)) {      /* a new mount: start the chain over */
            fxn_init(&node, &m, on_out, NULL);
            st.state = -1;
        }
        drain_inputs();
        /* one piece per receiver per pass: the IMU queue is drained between pieces, so the filter has the samples
           up to now before a piece completes an epoch */
        for (int r = 0; r < 2; r++) {
            st.lost[r] += ring_sync(rings[r], &cur[r]);
            uint32_t n = ring_peek(rings[r], cur[r], piece, sizeof piece);
            if (!n) continue;
            uint32_t e0 = node.epochs, t0 = time_us_32();
            fxn_bytes(&node, r, piece, (int)n);
            uint32_t dt = time_us_32() - t0;
            cur[r] += n;
            if (node.epochs != e0) {   /* the piece completed an epoch: time the step */
                if (dt > st.worst_bytes_us) st.worst_bytes_us = dt;
                st.sum_bytes_us += dt;
                st.n_bytes++;
            }
            drain_inputs();
        }
        st.epochs = node.epochs;
        st.fed = node.fed;
        st.published = node.published;
    }
}

/* time since a stamp core 1 may have written just after core 0 read the clock: signed, so that is not a stall */
static int32_t since(uint32_t now_ms, uint32_t stamp_ms) { return (int32_t)(now_ms - stamp_ms); }

static void launch(void) {
    /* core 1's stack is the SDK's, in scratch X (PICO_CORE1_STACK_SIZE, CMakeLists.txt): painted for the status */
    for (uint32_t *p = &__StackOneBottom; p < &__StackOneTop; p++) *p = PAINT;
    launched_ms = to_ms_since_boot(get_absolute_time());
    st.alive_ms = launched_ms;
    st.state = -1;
    multicore_launch_core1(core1_main);
}

void cc_start(ring_t *base, ring_t *rover, const fxn_mount_t *m) {
    rings[0] = base;
    rings[1] = rover;
    mount = *m;
    queue_init(&in_q, sizeof(msg_t), COMPASS_IN_QUEUE);         /* once: queue_init allocates */
    queue_init(&out_q, sizeof(fxn_out_t), COMPASS_OUT_QUEUE);
    queue_init(&mount_q, sizeof(fxn_mount_t), 1);
    launch();
}

void cc_mount(const fxn_mount_t *m) {
    mount = *m;
    fxn_mount_t old;
    queue_try_remove(&mount_q, &old);          /* an older one core 1 has not taken yet is superseded */
    queue_try_add(&mount_q, &mount);
}

/* A core 1 that stopped looping (a bug that never returns) is reset and relaunched with a fresh chain, so the relay
 * itself carries on. Its old inputs and results are dropped; the mount waiting for it is kept (launch reads
 * `mount`). Should core 1 have died holding a queue's lock, core 0 hangs here and stops feeding the hardware
 * watchdog, which reboots the whole relay. */
void cc_watch(uint32_t now_ms) {
    if (since(now_ms, st.alive_ms) < (int32_t)COMPASS_STALL_MS || since(now_ms, launched_ms) < (int32_t)COMPASS_STALL_MS)
        return;
    usb_log("compass: core 1 stalled %ld ms, restarting it\n", (long)since(now_ms, st.alive_ms));
    multicore_reset_core1();
    restarts++;
    msg_t m;
    fxn_out_t o;
    fxn_mount_t mt;
    while (queue_try_remove(&in_q, &m)) {}
    while (queue_try_remove(&out_q, &o)) {}
    while (queue_try_remove(&mount_q, &mt)) {}
    launch();
}

void cc_imu(int64_t t_us, const float g[3], const float a[3]) {
    msg_t m = {.t_us = t_us, .kind = MSG_IMU};
    memcpy(m.g, g, sizeof m.g);
    memcpy(m.a, a, sizeof m.a);
    if (!queue_try_add(&in_q, &m)) imu_dropped++;
}

void cc_speed(double mps) {
    msg_t m = {.kind = MSG_SPEED};
    m.g[0] = (float)mps;
    queue_try_add(&in_q, &m);
}

bool cc_pop(fxn_out_t *o) { return queue_try_remove(&out_q, o); }

static uint32_t stack_used(void) {
    const uint32_t *p = &__StackOneBottom;
    while (p < &__StackOneTop && *p == PAINT) p++;      /* the stack grows down from the top */
    return (uint32_t)(&__StackOneTop - p) * 4;
}

void cc_status(char *out, size_t cap) {
    static const char *const NAME[] = {"SEARCH", "TRACK", "HOLD"};
    uint32_t now = to_ms_since_boot(get_absolute_time());
    struct mallinfo mi = mallinfo();
    uint32_t heap = (uint32_t)(&__HeapLimit - &__end__);
    int s = st.state;
    snprintf(out, cap,
             "compass: core 1 %s (%lu ms ago)  state %s  last epoch %ld  epochs %lu  fixes fed %lu  published %lu\n"
             "  mount %s  baseline %.3f m  offset %.1f deg  core 1 restarts %lu\n"
             "  epoch step worst %lu ms mean %lu ms  imu step worst %lu us  imu %lu (dropped %lu)  in-queue high %lu/%d"
             "  out dropped %lu\n"
             "  bytes lost base %lu rover %lu  core 1 stack %lu/%d B  heap %lu used of %lu B (free now %lu)\n",
             since(now, st.alive_ms) < 2000 ? "running" : "STALLED", (unsigned long)(since(now, st.alive_ms) > 0 ? since(now, st.alive_ms) : 0),
             s >= 0 && s < 3 ? NAME[s] : "-", (long)st.last_tow, (unsigned long)st.epochs, (unsigned long)st.fed,
             (unsigned long)st.published, mount.starboard ? "starboard" : "port", mount.baseline_m,
             mount.heading_offset_deg, (unsigned long)restarts, (unsigned long)(st.worst_bytes_us / 1000),
             (unsigned long)(st.n_bytes ? st.sum_bytes_us / st.n_bytes / 1000 : 0), (unsigned long)st.worst_imu_us,
             (unsigned long)st.imu_samples, (unsigned long)imu_dropped, (unsigned long)st.in_high, COMPASS_IN_QUEUE,
             (unsigned long)st.out_dropped, (unsigned long)st.lost[0], (unsigned long)st.lost[1],
             (unsigned long)stack_used(), (int)((&__StackOneTop - &__StackOneBottom) * 4), (unsigned long)mi.arena, (unsigned long)heap,
             (unsigned long)(heap - mi.arena + mi.fordblks));
}
