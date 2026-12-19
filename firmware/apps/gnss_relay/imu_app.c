/* Glue: sensor polling, time stamps, attitude, compass calibration, raw and SignalK streams, commands. */
#include "imu_app.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "ahrs.h"
#include "clockfit.h"
#include "commands.h"
#include "config.h"
#include "hardware/gpio.h"
#include "i2c_bus.h"
#include "imu.h"
#include "magcal.h"
#include "pico/stdlib.h"
#include "compass_core.h"
#include "rawimu.h"
#include "receiver.h"
#include "settings_flash.h"
#include "skdelta.h"
#include "usb_cdc.h"

#define GYRO_SCALE (17.5e-3f * 3.14159265f / 180.0f)
#define ACC_SCALE (0.122e-3f * 9.80665f)
#define MAG_SCALE (1.0f / 6842.0f)
#define DEG (3.14159265f / 180.0f)
#define HIST 32

static uint8_t raw_mem[IMU_RING_SIZE], sk_mem[SK_RING_SIZE];
static ring_t raw_ring, sk_ring;
static imu_t imu;
static bool imu_ok;
static uint64_t retry_at_us, retry_backoff_us = 1000000;
static uint32_t restarts;
static cf_t chip;          /* LSM6DSO ticks -> Pico us */
static tb_t tb;            /* Pico us -> GPS us */
static ahrs_t att;
static settings_t cfg;
static mc_cal_t cal;
static mc_bins_t bins;
static mc_swing_t swing;
static bool swing_active, recalibrating;
static mc_monitor_t monitor;
static uint32_t truth_ok, truth_rejected, since_fit;
static float mag_boat[3];
static bool have_mag;
static uint64_t last_chip_sync, last_time_frame, last_config_frame, last_env, last_temp, last_us;
static float last_rate_hz[3];
static uint32_t count[3];
static uint64_t count_t0;
static uint32_t pressure_raw;
static int16_t temp_raw;
static int inertial_n;
static float rot_sum;   /* rate of turn summed over the samples since the last delta */
static struct {
    int64_t t;
    float pitch, roll, rot;
    float m[3];
    bool has_m;
} hist[HIST];
static int hist_head, hist_n;
static bool level_active;
static uint64_t level_end;
static double level_sum[3];
static int level_n;
static char level_msg[64] = "never run";
static volatile uint64_t pps_edge_us;
static volatile bool pps_pending;

static void pps_irq(uint gpio, uint32_t events) {
    (void)gpio;
    (void)events;
    pps_edge_us = time_us_64();
    pps_pending = true;
}

static void push(ring_t *r, const void *d, size_t n) {
    const uint8_t *p = d;
    for (size_t i = 0; i < n; i++) ring_put(r, p[i]);
}

static void cal_from_settings(void) {
    memset(&cal, 0, sizeof cal);
    for (int i = 0; i < 9; i++) cal.A[i] = cfg.A[i];
    for (int i = 0; i < 3; i++) cal.b[i] = cfg.b[i];
    cal.dip = cfg.dip;
    cal.kind = cfg.cal_kind;
}

static void config_frame(void) {
    uint8_t f[RAW_MAX_FRAME];
    float scales[3] = {GYRO_SCALE, ACC_SCALE, MAG_SCALE};
    push(&raw_ring, f, raw_config(f, scales, cfg.orient, cfg.level_pitch, cfg.level_roll, cfg.A, cfg.b, cfg.dip, cfg.cal_kind));
}

static void save(void) {
    if (!settings_save(&cfg)) usb_log("imu: settings save failed\n");
    config_frame();
}

/* board raw counts -> boat frame, with orientation and level trim */
static void to_boat(const int16_t raw[3], float scale, float out[3]) {
    float v[3] = {raw[0] * scale, raw[1] * scale, raw[2] * scale}, o[3];
    orient_apply(cfg.orient, v, o);
    float cr = cosf(cfg.level_roll), sr = sinf(cfg.level_roll), cp = cosf(cfg.level_pitch), sp = sinf(cfg.level_pitch);
    float u1 = cr * o[1] - sr * o[2], u2 = sr * o[1] + cr * o[2];   /* Ry(p) Rx(r) */
    out[0] = cp * o[0] + sp * u2;
    out[1] = u1;
    out[2] = -sp * o[0] + cp * u2;
}

void imu_app_init(void) {
    ring_init(&raw_ring, raw_mem, IMU_RING_SIZE);
    ring_init(&sk_ring, sk_mem, SK_RING_SIZE);
    cf_reset(&chip, 25.0);
    tb_reset(&tb);
    ahrs_reset(&att);
    if (!settings_load(&cfg)) usb_log("imu: no saved settings, defaults\n");
    if (cfg.level_pitch != 0 || cfg.level_roll != 0) snprintf(level_msg, sizeof level_msg, "saved");
    cal_from_settings();
    mc_bins_reset(&bins);
    i2cb_init(IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_HZ);
    gpio_init(PPS_PIN);
    gpio_set_dir(PPS_PIN, GPIO_IN);
    gpio_set_irq_enabled_with_callback(PPS_PIN, GPIO_IRQ_EDGE_RISE, true, pps_irq);
    sleep_ms(20);
    imu_ok = imu_start(&imu);
    usb_log("imu: %s (xg 0x%02x mag 0x%02x baro 0x%02x)\n", imu_ok ? "ok" : "not found", imu.xg, imu.mag, imu.baro);
}

void imu_app_on_rmc(const char *rmc, uint64_t now_us) {
    int64_t s = rmc_gps_seconds(rmc);
    if (s > 0) tb_label(&tb, s, now_us);
}

static void hist_push(int64_t t, float pitch, float roll, float rot) {
    hist[hist_head].t = t;
    hist[hist_head].pitch = pitch;
    hist[hist_head].roll = roll;
    hist[hist_head].rot = rot;
    hist[hist_head].has_m = have_mag;
    memcpy(hist[hist_head].m, mag_boat, sizeof mag_boat);
    hist_head = (hist_head + 1) % HIST;
    if (hist_n < HIST) hist_n++;
}

static void on_inertial(const imu_sample_t *s, uint64_t now_us) {
    int64_t pico = chip.valid ? cf_map(&chip, s->ticks) : (int64_t)now_us;
    uint8_t flags;
    int64_t t = tb_time(&tb, (uint64_t)pico, &flags);
    uint8_t f[RAW_MAX_FRAME];
    push(&raw_ring, f, raw_inertial(f, t, flags, s->g, s->a));
    count[0]++;

    float g[3], a[3];
    to_boat(s->g, GYRO_SCALE, g);
    to_boat(s->a, ACC_SCALE, a);
    if (!(flags & RAW_FLAG_PICO_TIME)) cc_imu(t, g, a);   /* GPS-timed only, as compass.fusion.imu_stream */
    float dt = last_us ? (float)(pico - (int64_t)last_us) * 1e-6f : 1.0f / 104.0f;
    if (dt <= 0 || dt > 0.1f) dt = 1.0f / 104.0f;
    last_us = (uint64_t)pico;
    if (!att.initialised) ahrs_init(&att, a);
    float roll, pitch, yaw;
    ahrs_euler(&att, &roll, &pitch, &yaw);
    /* Uncalibrated, the raw compass still gives a steady heading, which is all the filter needs to learn the
       vertical gyro offset; the output is then headingCompass. */
    static const mc_cal_t raw_cal = {.A = {1, 0, 0, 0, 1, 0, 0, 0, 1}, .kind = MC_NONE};
    bool use_mag = have_mag;
    float psi = 0;
    if (use_mag) {
        double m[3] = {mag_boat[0], mag_boat[1], mag_boat[2]};
        psi = (float)mc_heading(cal.kind != MC_NONE ? &cal : &raw_cal, m, pitch, roll);
        use_mag = isfinite(psi);
    }
    ahrs_update(&att, g, a, dt, use_mag, psi);

    if (level_active) {
        float raw[3] = {s->a[0] * ACC_SCALE, s->a[1] * ACC_SCALE, s->a[2] * ACC_SCALE}, o[3];
        orient_apply(cfg.orient, raw, o);
        float c[3] = {g[0] + att.bias[0], g[1] + att.bias[1], g[2] + att.bias[2]};   /* offset-corrected */
        float gn = sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
        if (gn > 5.0f * DEG) {
            level_active = false;
            snprintf(level_msg, sizeof level_msg, "aborted: moving (%.1f deg/s)", (double)(gn / DEG));
            usb_log("imu: level %s\n", level_msg);
        } else {
            for (int i = 0; i < 3; i++) level_sum[i] += o[i];
            level_n++;
            if (now_us >= level_end) {
                double ax = level_sum[0] / level_n, ay = level_sum[1] / level_n, az = level_sum[2] / level_n;
                double n = sqrt(ax * ax + ay * ay + az * az);
                double lr = atan2(-ay, -az), lp = asin(ax / n);
                level_active = false;
                if (fabs(lr) > 20 * DEG || fabs(lp) > 20 * DEG) {
                    snprintf(level_msg, sizeof level_msg, "refused: tilt %.0f/%.0f deg, check orient",
                             lp / DEG, lr / DEG);
                } else {
                    cfg.level_roll = (float)lr;
                    cfg.level_pitch = (float)lp;
                    float bias[3];   /* restart the attitude, keep the learned gyro offsets */
                    memcpy(bias, att.bias, sizeof bias);
                    ahrs_reset(&att);
                    memcpy(att.bias, bias, sizeof bias);
                    save();
                    snprintf(level_msg, sizeof level_msg, "done from %d samples", level_n);
                    usb_log("imu: level trim pitch %.2f roll %.2f deg\n", (double)(cfg.level_pitch / DEG),
                            (double)(cfg.level_roll / DEG));
                }
            }
        }
    }

    rot_sum += att.rot_rate;
    if (++inertial_n % 10 == 0) {
        ahrs_euler(&att, &roll, &pitch, &yaw);
        char line[320];
        float rot = rot_sum / 10;
        rot_sum = 0;
        push(&sk_ring, line, sk_attitude(line, sizeof line, roll, pitch, rot));
        if (have_mag) {
            bool magnetic = cal.kind == MC_TRUTH;
            push(&sk_ring, line, sk_heading(line, sizeof line, magnetic, yaw));
        }
        hist_push(t, pitch, roll, rot);
    }
}

static void try_fit(void) {
    if (mc_bins_filled(&bins) < MC_MIN_BINS || since_fit < 30) return;
    since_fit = 0;
    mc_cal_t c;
    if (!mc_fit(&bins, cal.kind == MC_TRUTH ? &cal : NULL, &c)) return;
    double rms = mc_rms_deg(&c, &bins);
    if (!(rms < 1.5)) return;
    cal = c;
    for (int i = 0; i < 9; i++) cfg.A[i] = (float)c.A[i];
    for (int i = 0; i < 3; i++) cfg.b[i] = (float)c.b[i];
    cfg.dip = (float)c.dip;
    cfg.cal_kind = MC_TRUTH;
    uint8_t fl;
    cfg.cal_gps_s = (uint32_t)(tb_time(&tb, time_us_64(), &fl) / 1000000);
    recalibrating = false;
    memset(&monitor, 0, sizeof monitor);
    save();
    usb_log("imu: compass calibrated, rms %.2f deg, dip %.1f deg\n", rms, c.dip * 180 / M_PI);
}

static const char *truth(const cmd_t *c, uint64_t now_us) {
    if (tb_state(&tb, now_us) != TB_GPS) return "rejected: no GPS time";
    int64_t tms = tb_full_gps_ms(&tb, now_us, c->tow_ms);
    uint8_t fl;
    int64_t now_gps = tb_time(&tb, now_us, &fl);
    if (tms < 0 || now_gps / 1000 - tms > 2000) return "rejected: stale";
    if (!(c->sigma_deg < 1.0f)) return "rejected: sigma";
    int best = -1;
    int64_t bestd = 100000;
    for (int i = 0; i < hist_n; i++) {
        int64_t d = hist[i].t - tms * 1000;
        if (d < 0) d = -d;
        if (d < bestd) {
            bestd = d;
            best = i;
        }
    }
    if (best < 0 || !hist[best].has_m) return "rejected: no attitude at that time";
    float pmin = 1e9f, pmax = -1e9f, rmin = 1e9f, rmax = -1e9f;
    for (int i = 0; i < hist_n; i++) {
        int64_t d = hist[best].t - hist[i].t;
        if (d < 0 || d > 2000000) continue;
        pmin = fminf(pmin, hist[i].pitch);
        pmax = fmaxf(pmax, hist[i].pitch);
        rmin = fminf(rmin, hist[i].roll);
        rmax = fmaxf(rmax, hist[i].roll);
    }
    if (fabsf(hist[best].rot) > 3 * DEG) return "rejected: turning fast";
    if (pmax - pmin > 1 * DEG || rmax - rmin > 1 * DEG) return "rejected: not steady";
    mc_sample_t s = {{hist[best].m[0], hist[best].m[1], hist[best].m[2]},
                     (c->heading_deg - c->variation_deg) * M_PI / 180, hist[best].pitch, hist[best].roll};
    if (cal.kind == MC_TRUTH) {
        double e = remainder(mc_heading(&cal, s.m, s.pitch, s.roll) - s.psi, 2 * M_PI) * 180 / M_PI;
        mc_monitor_add(&monitor, e);
        if (mc_monitor_bad(&monitor) && !recalibrating) {
            recalibrating = true;
            mc_bins_reset(&bins);
            usb_log("imu: compass error > 3 deg, recalibrating\n");
        }
    }
    mc_bins_add(&bins, &s);
    since_fit++;
    try_fit();
    return "ok";
}

static void restart_sensor(uint64_t now_us) {
    if (now_us < retry_at_us) return;
    i2cb_recover();
    imu_ok = imu_start(&imu);
    restarts++;
    if (imu_ok) {
        retry_backoff_us = 1000000;
        cf_reset(&chip, 25.0);
        usb_log("imu: sensor restarted\n");
    } else {
        retry_at_us = now_us + retry_backoff_us;
        if (retry_backoff_us < 60000000) retry_backoff_us *= 2;
    }
}

void imu_app_poll(uint64_t now_us) {
    if (pps_pending) {
        pps_pending = false;
        tb_edge(&tb, pps_edge_us);
    }
    if (!imu_ok) {
        restart_sensor(now_us);
        return;
    }
    if (now_us - last_chip_sync > 100000) {
        int64_t ticks;
        uint64_t t0 = time_us_64();
        if (imu_read_chip_time(&imu, &ticks)) {
            uint64_t t1 = time_us_64();
            cf_add(&chip, ticks, (int64_t)((t0 + t1) / 2), 500);
        }
        last_chip_sync = now_us;
    }
    imu_sample_t sm[16];
    int n = imu_read_fifo(&imu, sm, 16);
    int16_t m[3];
    int mr = n < 0 ? -1 : imu_read_mag(&imu, m);
    uint32_t p;
    int16_t tc;
    int br = mr < 0 ? -1 : imu_read_baro(&imu, &p, &tc);
    if (n < 0 || mr < 0 || br < 0) {
        imu_ok = false;
        retry_at_us = now_us;
        usb_log("imu: bus error\n");
        return;
    }
    uint8_t f[RAW_MAX_FRAME], flags;
    if (mr == 1) {
        int64_t t = tb_time(&tb, now_us, &flags);
        push(&raw_ring, f, raw_magnetic(f, t, flags, m));
        to_boat(m, MAG_SCALE, mag_boat);
        have_mag = true;
        count[1]++;
        if (swing_active) {
            double md[3] = {mag_boat[0], mag_boat[1], mag_boat[2]};
            mc_swing_add(&swing, md, att.rot_rate / 40.0);
            if (mc_swing_done(&swing)) {
                mc_cal_t c;
                swing_active = false;
                if (mc_swing_fit(&swing, &c)) {
                    cal = c;
                    for (int i = 0; i < 9; i++) cfg.A[i] = (float)c.A[i];
                    for (int i = 0; i < 3; i++) cfg.b[i] = (float)c.b[i];
                    cfg.dip = 0;
                    cfg.cal_kind = MC_SWING;
                    save();
                    usb_log("imu: swing calibration done\n");
                } else {
                    usb_log("imu: swing fit failed\n");
                }
            }
        }
    }
    for (int i = 0; i < n; i++) on_inertial(&sm[i], now_us);
    if (br == 1) {
        int64_t t = tb_time(&tb, now_us, &flags);
        push(&raw_ring, f, raw_pressure(f, t, flags, p, tc));
        pressure_raw = p;
        temp_raw = tc;
        count[2]++;
    }
    char line[200];
    if (now_us - last_env >= 1000000 && pressure_raw) {
        last_env = now_us;
        push(&sk_ring, line, sk_pressure(line, sizeof line, pressure_raw * 100.0f / 4096.0f));
    }
    if (now_us - last_temp >= 10000000 && pressure_raw) {
        last_temp = now_us;
        push(&sk_ring, line, sk_temperature(line, sizeof line, temp_raw / 100.0f + 273.15f));
    }
    if (now_us - last_time_frame >= 1000000) {
        last_time_frame = now_us;
        int64_t t = tb_time(&tb, now_us, &flags);
        int32_t drift = tb.fit.valid ? (int32_t)((tb.fit.slope - 1.0) * 1e9) : 0;
        int32_t off = tb.fit.valid ? (int32_t)(t - (int64_t)now_us) : 0;
        push(&raw_ring, f, raw_time(f, t, (uint8_t)tb_state(&tb, now_us), tb.pps_count, off, drift, tb.jitter_us));
    }
    if (now_us - last_config_frame >= 10000000) {
        last_config_frame = now_us;
        config_frame();
    }
    if (now_us - count_t0 >= 10000000) {
        for (int i = 0; i < 3; i++) last_rate_hz[i] = count[i] / ((now_us - count_t0) * 1e-6f);
        count[0] = count[1] = count[2] = 0;
        count_t0 = now_us;
    }
}

static const char *state_name(int s) { return s == TB_GPS ? "GPS" : s == TB_PICO ? "PICO" : "NONE"; }

static void status(char *out, size_t cap) {
    uint64_t now = time_us_64();
    static const char *kinds[] = {"none", "swing", "truth"};
    float roll, pitch, yaw;
    ahrs_euler(&att, &roll, &pitch, &yaw);
    snprintf(out, cap,
             "imu %s  gyro %.1f Hz  mag %.1f Hz  baro %.1f Hz  restarts %lu\n"
             "time %s  pps %lu  jitter %u us  drift %.1f ppm\n"
             "orient %d %d %d / %d %d %d / %d %d %d  level pitch %.2f roll %.2f (%s)\n"
             "attitude roll %.2f pitch %.2f heading %.1f deg  rot %.2f deg/s\n"
             "magcal %s%s%s  bins %d/12  truth ok %lu rejected %lu  dip %.1f\n",
             imu_ok ? "ok" : "DOWN", (double)last_rate_hz[0], (double)last_rate_hz[1], (double)last_rate_hz[2],
             (unsigned long)restarts, state_name(tb_state(&tb, now)), (unsigned long)tb.pps_count, tb.jitter_us,
             tb.fit.valid ? (tb.fit.slope - 1.0) * 1e6 : 0.0, cfg.orient[0], cfg.orient[1], cfg.orient[2],
             cfg.orient[3], cfg.orient[4], cfg.orient[5], cfg.orient[6], cfg.orient[7], cfg.orient[8],
             (double)(cfg.level_pitch / DEG), (double)(cfg.level_roll / DEG), level_active ? "running" : level_msg,
             (double)(roll / DEG),
             (double)(pitch / DEG), (double)(yaw / DEG), (double)(att.rot_rate / DEG), kinds[cfg.cal_kind % 3],
             swing_active ? "  swing running" : "", recalibrating ? "  recalibrating" : "", mc_bins_filled(&bins),
             (unsigned long)truth_ok, (unsigned long)truth_rejected, cfg.dip * 180 / M_PI);
}

void imu_app_mount(bool *starboard, double *baseline_m, double *offset_deg) {
    *starboard = cfg.mount_starboard;
    *baseline_m = cfg.mount_baseline_m;
    *offset_deg = cfg.mount_offset_deg;
}

bool imu_app_command(const char *line, char *out, size_t cap) {
    cmd_t c = cmd_parse(line);
    uint64_t now = time_us_64();
    switch (c.kind) {
    case CMD_NONE:
        return false;
    case CMD_IMU:
        status(out, cap);
        break;
    case CMD_TRUTH: {
        const char *r = truth(&c, now);
        if (!strcmp(r, "ok")) truth_ok++; else truth_rejected++;
        snprintf(out, cap, "truth %s\n", r);
        break;
    }
    case CMD_ORIENT:
        memcpy(cfg.orient, c.orient, 9);
        cfg.level_pitch = cfg.level_roll = 0;
        ahrs_reset(&att);
        save();
        snprintf(out, cap, "orient saved; level trim cleared, run 'level' at rest\n");
        break;
    case CMD_LEVEL:
        level_active = true;
        level_end = now + 10000000;
        level_sum[0] = level_sum[1] = level_sum[2] = 0;
        level_n = 0;
        snprintf(level_msg, sizeof level_msg, "running");
        snprintf(out, cap, "level: keep still for 10 s; result in 'imu'\n");
        break;
    case CMD_MAGCAL_SWING:
        mc_swing_reset(&swing);
        swing_active = true;
        snprintf(out, cap, "magcal swing: turn slowly through a full circle\n");
        break;
    case CMD_MOUNT: {
        cfg.mount_starboard = c.starboard;
        cfg.mount_baseline_m = c.baseline_m;
        cfg.mount_offset_deg = c.offset_deg;
        save();
        fxn_mount_t m = {c.starboard, c.baseline_m, c.offset_deg};
        cc_mount(&m);
        snprintf(out, cap, "mount saved: rover to %s, baseline %.3f m, offset %.1f deg; the heading starts over\n",
                 c.starboard ? "starboard" : "port", c.baseline_m, c.offset_deg);
        break;
    }
    case CMD_MAGCAL_RESET:
        cfg.cal_kind = MC_NONE;
        cal_from_settings();
        mc_bins_reset(&bins);
        save();
        snprintf(out, cap, "magcal reset\n");
        break;
    default:
        snprintf(out, cap, "bad command; imu | truth TOW_MS HDG SIGMA VAR | orient x=fwd z=up | level | magcal swing|reset"
                           " | mount starboard|port BASELINE_M OFFSET_DEG\n");
        break;
    }
    return true;
}

ring_t *imu_app_ring_raw(void) { return &raw_ring; }
ring_t *imu_app_ring_sk(void) { return &sk_ring; }
