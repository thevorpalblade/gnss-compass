/* Compass calibration; the C twin of compass/imu/magcal.py (double precision). */
#ifndef FW_MAGCAL_H
#define FW_MAGCAL_H
#include <stdbool.h>
#include <stdint.h>

#define MC_NBINS 12
#define MC_PER_BIN 32
#define MC_MIN_PER_BIN 4
#define MC_MIN_BINS 8

enum { MC_NONE = 0, MC_SWING = 1, MC_TRUTH = 2 };

typedef struct {
    double m[3];              /* boat frame, gauss */
    double psi, pitch, roll;  /* magnetic heading truth and attitude, rad */
} mc_sample_t;

typedef struct {
    double A[9], b[3], dip;   /* m = A g + b; A row-major */
    uint8_t kind;
} mc_cal_t;

typedef struct {
    mc_sample_t s[MC_NBINS][MC_PER_BIN];
    uint8_t n[MC_NBINS], head[MC_NBINS];
} mc_bins_t;

typedef struct {
    double N[16], r[4], angle;
    int n;
} mc_swing_t;

typedef struct {
    double ms;   /* exponential mean of squared heading error, deg^2 */
    int count;
} mc_monitor_t;

void mc_bins_reset(mc_bins_t *b);
void mc_bins_add(mc_bins_t *b, const mc_sample_t *s);
int mc_bins_filled(const mc_bins_t *b);
bool mc_fit(const mc_bins_t *b, const mc_cal_t *prior, mc_cal_t *out);   /* prior NULL or MC_NONE: default */
double mc_heading(const mc_cal_t *c, const double m[3], double pitch, double roll);
double mc_rms_deg(const mc_cal_t *c, const mc_bins_t *b);

void mc_swing_reset(mc_swing_t *s);
void mc_swing_add(mc_swing_t *s, const double m[3], double dangle);
bool mc_swing_done(const mc_swing_t *s);
bool mc_swing_fit(const mc_swing_t *s, mc_cal_t *out);

void mc_monitor_add(mc_monitor_t *m, double err_deg);   /* time constant 600 samples */
bool mc_monitor_bad(const mc_monitor_t *m);             /* RMS > 3 deg after >= 600 samples */

#endif
