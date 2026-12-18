/* compass.fusion.filter.AttitudeFilter in C: an error-state Kalman filter for the attitude from the gyro, the GNSS
 * baseline and gravity. Instead of the Python's 8 s of stored states (rewind and replay for a late fix) it clones
 * the attitude at each whole GPS second, keeps the covariance lazily (only the accumulated transition per sample)
 * and keeps one preintegrated rotation per second for relative_world. Design:
 * docs/superpowers/specs/2026-12-17-pico-fusion-design.md (phase 4). Not bit-exact with the Python: compared with
 * tolerances. Body frame FRD, world NED, quaternions (w, x, y, z) rotate body vectors into NED. */
#ifndef FX_FILTER_H
#define FX_FILTER_H

#include <stdint.h>

#define FXF_NCLONE 2                       /* a fix may be up to ~2 epochs late */
#define FXF_N (8 + 3 * FXF_NCLONE)         /* error state: dtheta, dbg, ds, de, then 3 per clone */
#define FXF_NSEG 8                         /* closed one-second segments kept for relative_world (Params.keep_s) */
#define FXF_EPOCH_US 1000000               /* GNSS epochs fall on whole GPS seconds */
#define FXF_MAXACQ 8

enum { FXF_OFF = 0, FXF_TILT = 1, FXF_HEADING = 2 };

typedef struct {
    int64_t t_us;                          /* GPS time, microseconds since the GPS epoch */
    double gyro[3];                        /* rad/s, body FRD */
    double acc[3];                         /* specific force, m/s^2, body FRD */
} fx_imu_t;

typedef struct {                           /* compass.fusion.filter.Params */
    double gyro_noise, bias_rw, scale_rw, bias0, bias0_still, still_max, scale0, tilt0, acc_sigma, acc_gate;
    int64_t gravity_every_us;
    double fix_sigma_floor, fix_tilt_floor, mount0, mount_rw;
    int acq_n;
    double acq_agree;
    int64_t acq_window_us;
    double reset_sigma;
    int64_t gap_hold_us;
    double gap_rate, fix_gate;
    int64_t keep_us, max_gap_us;
} fxf_params_t;

typedef struct {
    int64_t t0;                            /* start (a whole second, or the first sample after a restart) */
    int64_t t1;                            /* end (closed segments) */
    double q0[4];                          /* attitude at the last sample at or before t0 (the Python's hist) */
    double d[4];                           /* body rotation over the segment, with bg_ref and s_ref */
    double J[3][3], j[3];                  /* d(log d) / d(bias), d / d(scale) */
    double bg_ref[3], s_ref;
} fxf_seg_t;

typedef struct {
    fxf_params_t p;
    int state;
    double b0[3], c[3];                    /* baseline in the body frame (untilted) and b0 turned +90 deg about the
                                              axis across it */
    double speed;                          /* m/s over ground, for the centripetal term */
    double q[4], bg[3], s, e, e_var, w[3];
    int has_t;
    int64_t t;
    /* covariance: P is current up to the pending transition (A, B, c over tau seconds) */
    int nc;                                /* clones in use */
    int64_t clone_t[FXF_NCLONE];
    double clone_q[FXF_NCLONE][4];
    double P[FXF_N][FXF_N];
    double A[3][3], B[3][3], cv[3], tau;
    /* "hist": the samples relative_world may use */
    int has_hist;
    int64_t hist_start;
    fxf_seg_t open, seg[FXF_NSEG];          /* seg: closed segments, oldest first */
    int nseg;
    /* acquisition */
    int n_acq;
    int64_t acq_t[FXF_MAXACQ];
    double acq_d[FXF_MAXACQ];
    int has_last_fix;
    int64_t last_fix_t;
    /* gravity window */
    int has_win, win_n;
    int64_t win_t0;
    double win_g[3], win_g2[3], win_a[3], win_res[3], win_fp[3];
    double win_r0[3], win_r1[3];            /* sums of R's rows 0 and 1: the gravity update's Jacobian */
} fxf_t;

enum { FXF_ACCEPTED = 0, FXF_NO_IMU, FXF_STALE, FXF_ACQUIRE, FXF_GATE };
extern const char *const fxf_reason[];      /* "", "no-imu", "stale", "acquire", "gate" */

typedef struct {
    int accepted, reason;                  /* reason: FXF_* */
    double nis;                            /* NAN unless the update was evaluated */
} fxf_fix_t;

void fxf_params_default(fxf_params_t *p);
void fxf_init(fxf_t *f, const double b_body[3], const fxf_params_t *p);
void fxf_step(fxf_t *f, const fx_imu_t *smp);
/* A GNSS baseline (ENU, any length) at its epoch, 1-sigma azimuth and tilt in rad. reset_first: the caller doubts
 * the heading (Fusion's "aid-disagree"): reset_heading() before the fix, kept as the Python keeps it (see .c). */
fxf_fix_t fxf_update_fix(fxf_t *f, int32_t tow_ms, const double b_enu[3], double sigma_az, double sigma_tilt,
                         int gate, int reset_first);
void fxf_reset_heading(fxf_t *f);
int64_t fxf_abs_time(const fxf_t *f, int32_t tow_ms);

/* outputs */
void fxf_attitude_deg(const fxf_t *f, double rph[3]);            /* roll, pitch, heading 0..360 */
double fxf_sigma_heading_deg(fxf_t *f);
double fxf_baseline_azimuth_deg(const fxf_t *f);
void fxf_bias_sigma(fxf_t *f, double out[3]);
void fxf_baseline_body(const fxf_t *f, double b[3]);           /* b tilted by the mount elevation */
/* M maps world baseline directions at t1 to t0 (gyro only, current bias), u1 the baseline at t1 (NED).
 * Returns 0, or -1 where the Python returns None. */
int fxf_relative_world(const fxf_t *f, int64_t t0, int64_t t1, double M[3][3], double u1[3]);
/* predict_baseline: u (NED unit) at t, 1-sigma azimuth and tilt (rad); -1 where the Python returns None */
int fxf_predict_baseline(fxf_t *f, int64_t t, double u[3], double *sigma_az, double *sigma_tilt);

/* compass.fusion.rot.baseline_body */
void fx_baseline_body(int starboard, double heading_offset_deg, double tilt_offset_deg, double out[3]);

#endif
