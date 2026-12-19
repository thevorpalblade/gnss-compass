/* compass.fusion.filter.AttitudeFilter with clones, a lazy covariance and preintegrated rotations (fx_filter.h). */
#include "fx_filter.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846
#define G0 9.80665
#define WEEK_US 604800000000LL
#define RAD(d) ((d) * (PI / 180.0))
#define DEG(r) ((r) * (180.0 / PI))

const char *const fxf_reason[] = {"", "no-imu", "stale", "acquire", "gate"};

/* -- small vector and quaternion helpers ------------------------------------------------------------------ */
static double dot3(const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static double norm3(const double a[3]) { return sqrt(dot3(a, a)); }
static void cross3(const double a[3], const double b[3], double o[3]) {
    double x = a[1] * b[2] - a[2] * b[1], y = a[2] * b[0] - a[0] * b[2], z = a[0] * b[1] - a[1] * b[0];
    o[0] = x, o[1] = y, o[2] = z;
}

static void qmul(const double a[4], const double b[4], double o[4]) {
    double w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    double x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    double y = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    double z = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
    o[0] = w, o[1] = x, o[2] = y, o[3] = z;
}

/* Quaternion of the rotation vector v: Taylor series through a^6 below 0.05 rad (truncation < 1e-16, so no
 * trig or square root per sample: 0.05 rad in one 9.5 ms sample is 5 rad/s), sin/cos above. */
static void qexp(const double v[3], double o[4]) {
    double a2 = dot3(v, v), c, s;
    if (a2 < 0.0025) {
        /* Horner, multiplying by the reciprocals: soft-float division is the slowest operation on the M0+ */
        c = 1.0 + a2 * (-1.0 / 8.0 + a2 * (1.0 / 384.0 - a2 * (1.0 / 46080.0)));
        s = 0.5 + a2 * (-1.0 / 48.0 + a2 * (1.0 / 3840.0 - a2 * (1.0 / 645120.0)));
    } else {
        double a = sqrt(a2);
        c = cos(a / 2), s = sin(a / 2) / a;
    }
    o[0] = c, o[1] = s * v[0], o[2] = s * v[1], o[3] = s * v[2];
}

static void qnorm(double q[4]) {           /* exact, after updates */
    double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; i++) q[i] /= n;
}

static void qrenorm(double q[4]) {         /* per sample: one Newton step for 1/|q|, |q| within 1e-15 of 1 */
    double k = (3.0 - (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])) * 0.5;
    for (int i = 0; i < 4; i++) q[i] *= k;
}

static void qmat(const double q[4], double R[3][3]) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z), R[0][1] = 2 * (x * y - w * z), R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z), R[1][1] = 1 - 2 * (x * x + z * z), R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y), R[2][1] = 2 * (y * z + w * x), R[2][2] = 1 - 2 * (x * x + y * y);
}

static void q_from_euler(double roll, double pitch, double yaw, double q[4]) {
    double cr = cos(roll / 2), sr = sin(roll / 2), cp = cos(pitch / 2), sp = sin(pitch / 2);
    double cy = cos(yaw / 2), sy = sin(yaw / 2);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy - cr * sp * sy;
    q[2] = cr * sp * cy + sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

static void mv3(const double R[3][3], const double v[3], double o[3]) {
    double x = dot3(R[0], v), y = dot3(R[1], v), z = dot3(R[2], v);
    o[0] = x, o[1] = y, o[2] = z;
}

static double pymod(double x, double m) {
    double r = fmod(x, m);
    if (r != 0.0 && ((r < 0) != (m < 0))) r += m;
    return r;
}

void fx_baseline_body(int starboard, double heading_offset_deg, double tilt_offset_deg, double out[3]) {
    double a = RAD((starboard ? 90.0 : -90.0) + heading_offset_deg), t = RAD(tilt_offset_deg);
    out[0] = cos(t) * cos(a), out[1] = cos(t) * sin(a), out[2] = -sin(t);
}

void fxf_params_default(fxf_params_t *p) {
    *p = (fxf_params_t){
        .gyro_noise = RAD(0.0064), .bias_rw = RAD(0.0014), .scale_rw = 1e-5, .bias0 = RAD(1.0),
        .bias0_still = RAD(0.05), .still_max = RAD(0.2), .scale0 = 0.02, .tilt0 = RAD(5.0), .acc_sigma = 0.5,
        .acc_gate = 0.5, .gravity_every_us = 1000000, .fix_sigma_floor = RAD(1.0), .fix_tilt_floor = RAD(2.0),
        .mount0 = RAD(10.0), .mount_rw = RAD(0.01), .acq_n = 3, .acq_agree = RAD(3.0),
        .acq_window_us = 10000000, .reset_sigma = RAD(15.0), .gap_hold_us = 5000000, .gap_rate = RAD(3.0),
        .fix_gate = 13.82, .keep_us = 8000000, .max_gap_us = 500000};
}

static int nstate(const fxf_t *f) { return 8 + 3 * f->nc; }

static void accum_reset(fxf_t *f) {
    memset(f->A, 0, sizeof f->A);
    memset(f->B, 0, sizeof f->B);
    memset(f->cv, 0, sizeof f->cv);
    for (int i = 0; i < 3; i++) f->A[i][i] = 1.0;
    f->tau = 0.0;
}

static void win_reset(fxf_t *f) {
    f->has_win = 0, f->win_n = 0;
    memset(f->win_g, 0, sizeof f->win_g), memset(f->win_g2, 0, sizeof f->win_g2);
    memset(f->win_a, 0, sizeof f->win_a), memset(f->win_res, 0, sizeof f->win_res);
    memset(f->win_fp, 0, sizeof f->win_fp);
    memset(f->win_r0, 0, sizeof f->win_r0), memset(f->win_r1, 0, sizeof f->win_r1);
}

static void hist_clear(fxf_t *f) {
    f->has_hist = 0, f->nseg = 0, f->nc = 0;
}

static void off(fxf_t *f) {
    f->state = FXF_OFF;
    f->q[0] = 1.0, f->q[1] = f->q[2] = f->q[3] = 0.0;
    memset(f->bg, 0, sizeof f->bg);
    f->s = 0.0;
    memset(f->P, 0, sizeof f->P);
    accum_reset(f);
    f->has_t = 0;
    f->n_acq = 0;
    memset(f->w, 0, sizeof f->w);
    hist_clear(f);
    f->has_last_fix = 0;
    win_reset(f);
}

void fxf_init(fxf_t *f, const double b_body[3], const fxf_params_t *p) {
    memset(f, 0, sizeof *f);
    f->p = *p;
    double n = norm3(b_body), down[3] = {0, 0, 1}, x[3];
    for (int i = 0; i < 3; i++) f->b0[i] = b_body[i] / n;
    f->e = 0.0, f->e_var = p->mount0 * p->mount0;
    cross3(f->b0, down, x);                 /* the body axis across the baseline */
    double nx = norm3(x);
    for (int i = 0; i < 3; i++) x[i] /= nx;
    cross3(x, f->b0, f->c);
    off(f);
}

void fxf_baseline_body(const fxf_t *f, double b[3]) {
    double ce = cos(f->e), se = sin(f->e);
    for (int i = 0; i < 3; i++) b[i] = ce * f->b0[i] + se * f->c[i];
}

static void db_body(const fxf_t *f, double b[3]) {
    double ce = cos(f->e), se = sin(f->e);
    for (int i = 0; i < 3; i++) b[i] = -se * f->b0[i] + ce * f->c[i];
}

/* -- the lazy covariance ------------------------------------------------------------------------------------ */
/* P <- Phi P Phi^T + Q(tau): Phi is the identity but for the attitude rows [A B c 0 | 0 (clones)]. */
/* Out of line, and with its scratch static, so that core 1's stack stays small (the filter has one instance, on one
 * core): the update paths reach here from deep in the solver (fxf_predict_baseline). */
static __attribute__((noinline)) void flush(fxf_t *f) {
    if (f->tau == 0.0) return;
    int n = nstate(f);
    static double X[3][7], col[FXF_N][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 7; j++) {
            double v = f->cv[i] * f->P[6][j];
            for (int k = 0; k < 3; k++) v += f->A[i][k] * f->P[k][j] + f->B[i][k] * f->P[3 + k][j];
            X[i][j] = v;
        }
    for (int i = 0; i < n; i++) {
        double xi[7];
        if (i < 3) {
            for (int k = 0; k < 7; k++) xi[k] = X[i][k];
        } else {     /* (Phi P)[i] = P[i] for the other rows; only columns 0..6 enter (P Phi^T)[i][0..2] */
            for (int k = 0; k < 7; k++) xi[k] = f->P[i][k];
            /* rows >= 3 of Phi P are P's, but (P Phi^T)[i][jj] for i >= 3 needs P[i] against Phi's row jj */
        }
        for (int jj = 0; jj < 3; jj++) {
            double v = xi[6] * f->cv[jj];
            for (int k = 0; k < 3; k++) v += xi[k] * f->A[jj][k] + xi[3 + k] * f->B[jj][k];
            col[i][jj] = v;
        }
    }
    for (int i = 0; i < n; i++)
        for (int jj = 0; jj < 3; jj++) {
            if (i < 3) {
                if (i <= jj) {
                    double v = 0.5 * (col[i][jj] + col[jj][i]);
                    f->P[i][jj] = f->P[jj][i] = v;
                }
            } else {
                f->P[i][jj] = f->P[jj][i] = col[i][jj];
            }
        }
    const fxf_params_t *p = &f->p;
    double t = f->tau, qg = p->gyro_noise * p->gyro_noise, qb = p->bias_rw * p->bias_rw;
    for (int i = 0; i < 3; i++) {
        f->P[i][i] += qg * t + qb * t * t * t / 3.0;
        f->P[i][3 + i] -= qb * t * t / 2.0;
        f->P[3 + i][i] -= qb * t * t / 2.0;
        f->P[3 + i][3 + i] += qb * t;
    }
    f->P[6][6] += p->scale_rw * p->scale_rw * t;
    f->P[7][7] += p->mount_rw * p->mount_rw * t;
    f->e_var = f->P[7][7];
    accum_reset(f);
}

/* X <- X - dt [w]x X for a 3x3 X */
static void rot_rows(double X[3][3], const double w[3], double dt) {
    for (int k = 0; k < 3; k++) {
        double c[3] = {X[0][k], X[1][k], X[2][k]}, r[3];
        cross3(w, c, r);
        for (int i = 0; i < 3; i++) X[i][k] = c[i] - dt * r[i];
    }
}

/* One propagation step over dt_us with this sample's gyro (Python _propagate). */
static void prop(fxf_t *f, const double gyro[3], int64_t dt_us) {
    double dt = (double)dt_us * 1e-6, m[3], w[3], v[3], dq[4], r[3];
    for (int i = 0; i < 3; i++) m[i] = gyro[i] - f->bg[i], w[i] = m[i];
    w[2] *= 1.0 - f->s;
    memcpy(f->w, w, sizeof w);
    for (int i = 0; i < 3; i++) v[i] = w[i] * dt;
    qexp(v, dq);
    qmul(f->q, dq, f->q);
    qrenorm(f->q);
    /* the transition: A <- (I - [w]dt) A, B <- (I - [w]dt) B - I dt, c <- (I - [w]dt) c + (0, 0, -m_z dt) */
    rot_rows(f->A, w, dt);
    rot_rows(f->B, w, dt);
    for (int i = 0; i < 3; i++) f->B[i][i] -= dt;
    cross3(w, f->cv, r);
    for (int i = 0; i < 3; i++) f->cv[i] -= dt * r[i];
    f->cv[2] -= m[2] * dt;
    f->tau += dt;
    if (f->has_hist) {                      /* the open segment, with its Jacobians */
        fxf_seg_t *o = &f->open;
        qmul(o->d, dq, o->d);
        qrenorm(o->d);
        rot_rows(o->J, w, dt);
        o->J[0][0] -= dt, o->J[1][1] -= dt, o->J[2][2] -= dt * (1.0 - f->s);
        cross3(w, o->j, r);
        for (int i = 0; i < 3; i++) o->j[i] -= dt * r[i];
        o->j[2] -= m[2] * dt;
    }
}

static void open_start(fxf_t *f, int64_t t, const double q0[4]) {
    fxf_seg_t *o = &f->open;
    memset(o, 0, sizeof *o);
    o->t0 = t;
    memcpy(o->q0, q0, sizeof o->q0);
    o->d[0] = 1.0;
    memcpy(o->bg_ref, f->bg, sizeof o->bg_ref);
    o->s_ref = f->s;
}

static void clone_at(fxf_t *f, int64_t T) {
    flush(f);
    if (f->nc == FXF_NCLONE) {                 /* drop the oldest clone: rows and columns 8..10 */
        int n = nstate(f);
        for (int i = 8; i < n - 3; i++)
            for (int j = 0; j < n; j++) f->P[i][j] = f->P[i + 3][j];
        for (int i = 0; i < n - 3; i++)
            for (int j = 8; j < n - 3; j++) f->P[i][j] = f->P[i][j + 3];
        for (int c = 0; c + 1 < f->nc; c++) {
            f->clone_t[c] = f->clone_t[c + 1];
            memcpy(f->clone_q[c], f->clone_q[c + 1], sizeof f->clone_q[c]);
        }
        f->nc--;
    }
    int b = nstate(f);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < b; j++) f->P[b + i][j] = f->P[j][b + i] = f->P[i][j];
        for (int k = 0; k < 3; k++) f->P[b + i][b + k] = f->P[i][k];
    }
    f->clone_t[f->nc] = T;
    memcpy(f->clone_q[f->nc], f->q, sizeof f->q);
    f->nc++;
}

static void seg_close(fxf_t *f, int64_t T, const double q_at[4]) {
    f->open.t1 = T;
    if (f->nseg == FXF_NSEG) {
        memmove(&f->seg[0], &f->seg[1], sizeof f->seg[0] * (FXF_NSEG - 1));
        f->nseg--;
    }
    f->seg[f->nseg++] = f->open;
    open_start(f, T, q_at);
}

/* Python _propagate over [t, smp.t], split at whole GPS seconds: there the attitude is cloned and a segment ends. */
static void propagate(fxf_t *f, const fx_imu_t *smp) {
    int64_t t = f->t, T = (t / FXF_EPOCH_US + 1) * FXF_EPOCH_US;
    double q_prev[4];
    memcpy(q_prev, f->q, sizeof q_prev);
    while (T <= smp->t_us) {
        prop(f, smp->gyro, T - t);
        if (f->has_hist) {
            clone_at(f, T);
            seg_close(f, T, T == smp->t_us ? f->q : q_prev);   /* the Python's last state at or before T */
        }
        t = T;
        T += FXF_EPOCH_US;
    }
    if (smp->t_us > t) prop(f, smp->gyro, smp->t_us - t);
}

/* -- updates ------------------------------------------------------------------------------------------------- */
/* one scalar measurement z = h . dx + noise(r), sequentially (dx carries the earlier ones) */
/* One scalar measurement z = h dx + noise (variance r), dx accumulating the corrections of this update.
 * yaw: NULL, or the world yaw axis in the body frame of the attitude (yaw[0]) and of each clone (yaw[1 + c]): the
 * gain is then kept from turning any of them (a Schmidt / consider update while the heading is unknown, as the
 * Python's _correct), and P follows the Joseph form for that gain: with k = Ph / s and k' = k - m (m: k's yaw
 * parts), P - s k' k'^T - s (k' m^T + m k'^T). */
static void scalar_update(fxf_t *f, int n, const double *h, double z, double r, double *dx,
                          const double (*yaw)[3]) {
    double Ph[FXF_N], s = r, nu = z;
    for (int i = 0; i < n; i++) {
        double v = 0.0;
        for (int k = 0; k < n; k++) v += f->P[i][k] * h[k];
        Ph[i] = v;
        nu -= h[i] * dx[i];
    }
    for (int i = 0; i < n; i++) s += h[i] * Ph[i];
    if (!yaw) {
        for (int i = 0; i < n; i++) dx[i] += Ph[i] * nu / s;
        for (int i = 0; i < n; i++)
            for (int k = 0; k <= i; k++) f->P[i][k] = f->P[k][i] = f->P[i][k] - Ph[i] * Ph[k] / s;
        return;
    }
    double kp[FXF_N], m[FXF_N] = {0};
    for (int i = 0; i < n; i++) kp[i] = Ph[i] / s;
    for (int b = 0; b <= f->nc; b++) {
        int o = b ? 8 + 3 * (b - 1) : 0;
        double a = yaw[b][0] * kp[o] + yaw[b][1] * kp[o + 1] + yaw[b][2] * kp[o + 2];
        for (int i = 0; i < 3; i++) m[o + i] = a * yaw[b][i], kp[o + i] -= m[o + i];
    }
    for (int i = 0; i < n; i++) dx[i] += kp[i] * nu;
    for (int i = 0; i < n; i++)
        for (int k = 0; k <= i; k++)
            f->P[i][k] = f->P[k][i] = f->P[i][k] - s * (kp[i] * kp[k] + kp[i] * m[k] + m[i] * kp[k]);
}

static void apply_dx(fxf_t *f, const double *dx) {
    double dq[4], dbg[3] = {dx[3], dx[4], dx[5]}, v[3];
    qexp(dx, dq);
    qmul(f->q, dq, f->q);
    qnorm(f->q);
    for (int i = 0; i < 3; i++) f->bg[i] += dbg[i];
    f->s += dx[6];
    f->e += dx[7];
    f->e_var = f->P[7][7];
    for (int c = 0; c < f->nc; c++) {
        qexp(dx + 8 + 3 * c, dq);
        qmul(f->clone_q[c], dq, f->clone_q[c]);
        qnorm(f->clone_q[c]);
    }
    if (f->has_hist) {                      /* the open segment, as if integrated with the new bias throughout */
        fxf_seg_t *o = &f->open;
        for (int i = 0; i < 3; i++) v[i] = dot3(o->J[i], dbg) + o->j[i] * dx[6];
        qexp(v, dq);
        qmul(o->d, dq, o->d);
        qnorm(o->d);
        memcpy(o->bg_ref, f->bg, sizeof o->bg_ref);
        o->s_ref = f->s;
    }
}

/* res, fp: the window's mean residual and predicted specific force; r0, r1: the means of R's rows 0 and 1 over it.
 * The Jacobian is (mean R^T) skew(-g) R (the Python's _gravity): exact for a boat rolling within the window, and
 * blind to world yaw. skew(-g) has only two nonzero columns, so only R's rows 0 and 1 are summed. */
static __attribute__((noinline)) void gravity(fxf_t *f, const double res[3], const double fp[3], const double r0[3],
                                               const double r1[3]) {
    double sum[3] = {res[0] + fp[0], res[1] + fp[1], res[2] + fp[2]};
    if (fabs(norm3(sum) - G0) > f->p.acc_gate) return;
    flush(f);
    int n = nstate(f);
    double R[3][3], H[3][3];
    qmat(f->q, R);
    for (int i = 0; i < 3; i++)                        /* (rt skew(-g))[i] = (-g r1[i], g r0[i], 0), times R */
        for (int k = 0; k < 3; k++) H[i][k] = -G0 * r1[i] * R[0][k] + G0 * r0[i] * R[1][k];
    double yaw[1 + FXF_NCLONE][3], Rc[3][3];               /* each attitude's R^T e_z: its R's row 2 */
    for (int b = 0; b <= f->nc; b++) {
        if (b) qmat(f->clone_q[b - 1], Rc);
        for (int i = 0; i < 3; i++) yaw[b][i] = b ? Rc[2][i] : R[2][i];
    }
    double dx[FXF_N] = {0}, h[FXF_N];
    for (int r = 0; r < 3; r++) {
        memset(h, 0, sizeof h);
        for (int k = 0; k < 3; k++) h[k] = H[r][k];
        scalar_update(f, n, h, res[r], f->p.acc_sigma * f->p.acc_sigma, dx,
                      f->state == FXF_TILT ? (const double(*)[3])yaw : NULL);
    }
    apply_dx(f, dx);
}

static void init_tilt(fxf_t *f, const double fm[3], const double g_mean[3], const double g_std[3]) {
    double pitch = atan2(fm[0], hypot(fm[1], fm[2])), roll = atan2(-fm[1], -fm[2]), R[3][3];
    q_from_euler(roll, pitch, 0.0, f->q);
    int still = fmax(g_std[0], fmax(g_std[1], g_std[2])) < f->p.still_max;
    for (int i = 0; i < 3; i++) f->bg[i] = still ? g_mean[i] : 0.0;
    double b0 = still ? f->p.bias0_still : f->p.bias0, d[3] = {f->p.tilt0 * f->p.tilt0, f->p.tilt0 * f->p.tilt0,
                                                               PI * PI};
    memset(f->P, 0, sizeof f->P);
    f->nc = 0;
    accum_reset(f);
    for (int i = 3; i < 6; i++) f->P[i][i] = b0 * b0;
    f->P[6][6] = f->p.scale0 * f->p.scale0;
    f->P[7][7] = f->e_var;
    qmat(f->q, R);
    for (int i = 0; i < 3; i++)                /* R^T diag(d) R */
        for (int j = 0; j < 3; j++) {
            double v = 0.0;
            for (int k = 0; k < 3; k++) v += R[k][i] * d[k] * R[k][j];
            f->P[i][j] = v;
        }
    f->n_acq = 0;
    f->state = FXF_TILT;
}

static void window(fxf_t *f, const fx_imu_t *smp) {
    if (!f->has_win) f->has_win = 1, f->win_t0 = smp->t_us;
    f->win_n++;
    for (int i = 0; i < 3; i++) {
        f->win_g[i] += smp->gyro[i];
        f->win_g2[i] += smp->gyro[i] * smp->gyro[i];
        f->win_a[i] += smp->acc[i];
    }
    if (f->state != FXF_OFF) {
        double w[3], vx[3] = {f->speed, 0.0, 0.0}, cw[3], R[3][3];
        for (int i = 0; i < 3; i++) w[i] = smp->gyro[i] - f->bg[i];
        cross3(w, vx, cw);
        qmat(f->q, R);
        for (int i = 0; i < 3; i++) {
            double fp = -G0 * R[2][i];         /* R^T (0, 0, -g) */
            f->win_res[i] += smp->acc[i] - cw[i] - fp;
            f->win_fp[i] += fp;
            f->win_r0[i] += R[0][i];
            f->win_r1[i] += R[1][i];
        }
    }
    if (smp->t_us - f->win_t0 < f->p.gravity_every_us) return;
    double n = f->win_n;
    if (f->state == FXF_OFF) {
        double gm[3], gs[3], fm[3];
        for (int i = 0; i < 3; i++) {
            gm[i] = f->win_g[i] / n;
            gs[i] = sqrt(fmax(f->win_g2[i] / n - gm[i] * gm[i], 0.0));
            fm[i] = f->win_a[i] / n;
        }
        if (fabs(norm3(fm) - G0) < f->p.acc_gate) init_tilt(f, fm, gm, gs);
    } else {
        double res[3], fp[3], r0[3], r1[3];
        for (int i = 0; i < 3; i++)
            res[i] = f->win_res[i] / n, fp[i] = f->win_fp[i] / n, r0[i] = f->win_r0[i] / n, r1[i] = f->win_r1[i] / n;
        gravity(f, res, fp, r0, r1);
    }
    win_reset(f);
}

void fxf_step(fxf_t *f, const fx_imu_t *smp) {
    if (f->has_t) {
        int64_t dt = smp->t_us - f->t;
        if (dt <= 0) return;
        if (dt > f->p.gap_hold_us) {
            off(f);
        } else if (dt > f->p.max_gap_us && f->state != FXF_OFF) {
            /* samples missing (a dropped link): keep the attitude, allow for unseen rotation; the history
             * cannot cross the gap */
            flush(f);
            double g = f->p.gap_rate * (double)dt * 1e-6;
            for (int i = 0; i < 3; i++) f->P[i][i] += g * g;
            hist_clear(f);
        } else if (f->state != FXF_OFF) {
            propagate(f, smp);
        }
    }
    f->t = smp->t_us;
    f->has_t = 1;
    if (f->state != FXF_OFF && !f->has_hist) {        /* _record: the first sample the history holds */
        f->has_hist = 1;
        f->hist_start = smp->t_us;
        f->nseg = 0;
        open_start(f, smp->t_us, f->q);
    }
    window(f, smp);
}

/* -- heading resets ---------------------------------------------------------------------------------------- */
/* Python _set_yaw_var on the main attitude and every clone as one common world-yaw offset: in world coordinates
 * their yaw rows and columns are cleared, and the yaw block set to var (fully correlated). */
/* T for set_yaw_var is block-diagonal: a 3x3 rotation on the attitude (block 0) and on each clone (block 1 + c),
 * 1 elsewhere, so it is kept as its blocks Rb. tblock: index i's block and the block's first index, or -1. */
static int tblock(const fxf_t *f, int i, int *s) {
    if (i < 3) return *s = 0, 0;
    if (i >= 8 && i < 8 + 3 * f->nc) return *s = 8 + 3 * ((i - 8) / 3), 1 + (i - 8) / 3;
    return -1;
}

/* out = A T (tr 0) or A T^T (tr 1): at most 3 terms per entry */
static void mul_t(const fxf_t *f, int n, double A[FXF_N][FXF_N], double Rb[][3][3], int tr,
                  double out[FXF_N][FXF_N]) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            int s, b = tblock(f, j, &s);
            if (b < 0) {
                out[i][j] = A[i][j];
                continue;
            }
            double v = 0.0;
            for (int k = 0; k < 3; k++) v += A[i][s + k] * (tr ? Rb[b][j - s][k] : Rb[b][k][j - s]);
            out[i][j] = v;
        }
}

/* out = T A (tr 0) or T^T A (tr 1) */
static void t_mul(const fxf_t *f, int n, double Rb[][3][3], int tr, double A[FXF_N][FXF_N],
                  double out[FXF_N][FXF_N]) {
    for (int i = 0; i < n; i++) {
        int s, b = tblock(f, i, &s);
        for (int j = 0; j < n; j++) {
            if (b < 0) {
                out[i][j] = A[i][j];
                continue;
            }
            double v = 0.0;
            for (int k = 0; k < 3; k++) v += (tr ? Rb[b][k][i - s] : Rb[b][i - s][k]) * A[s + k][j];
            out[i][j] = v;
        }
    }
}

static void set_yaw_var(fxf_t *f, double var) {
    flush(f);
    int n = nstate(f), nb = 1 + f->nc;
    static double W[FXF_N][FXF_N], X[FXF_N][FXF_N];   /* static: off the Pico's small stack */
    double Rb[1 + FXF_NCLONE][3][3];
    for (int b = 0; b < nb; b++) qmat(b ? f->clone_q[b - 1] : f->q, Rb[b]);
    t_mul(f, n, Rb, 0, f->P, X);                       /* W = T P T^T */
    mul_t(f, n, X, Rb, 1, W);
    for (int b = 0; b < nb; b++) {
        int y = (b ? 8 + 3 * (b - 1) : 0) + 2;
        for (int k = 0; k < n; k++) W[y][k] = W[k][y] = 0.0;
    }
    for (int b = 0; b < nb; b++)
        for (int b2 = 0; b2 < nb; b2++) W[(b ? 8 + 3 * (b - 1) : 0) + 2][(b2 ? 8 + 3 * (b2 - 1) : 0) + 2] = var;
    t_mul(f, n, Rb, 1, W, X);                          /* P = T^T W T */
    mul_t(f, n, X, Rb, 0, f->P);
    f->e_var = f->P[7][7];
}

double fxf_sigma_heading_deg(fxf_t *f) {
    flush(f);
    double R[3][3], v = 0.0;
    qmat(f->q, R);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) v += R[2][i] * f->P[i][j] * R[2][j];
    return DEG(sqrt(fmax(v, 0.0)));
}

void fxf_reset_heading(fxf_t *f) {
    if (f->state == FXF_HEADING && fxf_sigma_heading_deg(f) < DEG(f->p.reset_sigma))
        set_yaw_var(f, f->p.reset_sigma * f->p.reset_sigma);
}

/* -- fixes ---------------------------------------------------------------------------------------------------- */
int64_t fxf_abs_time(const fxf_t *f, int32_t tow_ms) {
    int64_t ws = f->t / WEEK_US * WEEK_US, t = ws + (int64_t)tow_ms * 1000;
    if (t - f->t > WEEK_US / 2)
        t -= WEEK_US;
    else if (f->t - t > WEEK_US / 2)
        t += WEEK_US;
    return t;
}

static double azimuth(const double u[3]) { return atan2(u[1], u[0]); }

/* Python _apply_fix against the main state (clone < 0) or a clone; t_now: the Python's self.t at that point */
static fxf_fix_t apply_fix(fxf_t *f, int clone, int64_t t_now, const double um[3], double sa, double st, int gate) {
    const fxf_params_t *p = &f->p;
    flush(f);
    int n = nstate(f), o = clone < 0 ? 0 : 8 + 3 * clone;
    double R[3][3], b[3], u[3];
    fxf_baseline_body(f, b);
    qmat(clone < 0 ? f->q : f->clone_q[clone], R);
    mv3(R, b, u);
    if (f->state == FXF_TILT) {
        double d = remainder(azimuth(um) - azimuth(u), 2 * PI);
        int k = 0;
        for (int i = 0; i < f->n_acq; i++)
            if (t_now - f->acq_t[i] <= p->acq_window_us) f->acq_t[k] = f->acq_t[i], f->acq_d[k++] = f->acq_d[i];
        if (k == FXF_MAXACQ) {
            memmove(f->acq_t, f->acq_t + 1, sizeof f->acq_t[0] * (FXF_MAXACQ - 1));
            memmove(f->acq_d, f->acq_d + 1, sizeof f->acq_d[0] * (FXF_MAXACQ - 1));
            k--;
        }
        f->acq_t[k] = t_now, f->acq_d[k++] = d;
        f->n_acq = k;
        int agree = k >= p->acq_n;
        for (int i = k - p->acq_n; agree && i < k; i++)
            if (fabs(remainder(f->acq_d[i] - d, 2 * PI)) > p->acq_agree) agree = 0;
        if (!agree) return (fxf_fix_t){0, FXF_ACQUIRE, NAN};
        double qz[4];
        q_from_euler(0.0, 0.0, d, qz);                 /* a world yaw turn: the same for every stored attitude */
        qmul(qz, f->q, f->q);
        for (int c = 0; c < f->nc; c++) qmul(qz, f->clone_q[c], f->clone_q[c]);
        double fl = p->fix_sigma_floor, sv = fmax(sa, fl);
        set_yaw_var(f, sv * sv + fl * fl);
        f->state = FXF_HEADING;
        f->n_acq = 0;
        gate = 0;
        qmat(clone < 0 ? f->q : f->clone_q[clone], R);
        mv3(R, b, u);
    }
    double e1[3] = {-u[1], u[0], 0.0}, e2[3], ne = norm3(e1);
    for (int i = 0; i < 3; i++) e1[i] /= ne;
    cross3(u, e1, e2);
    const double *E[2] = {e1, e2};
    double z[2] = {dot3(e1, um), dot3(e2, um)}, H[2][FXF_N] = {{0}}, RB[3][3], db[3], Rdb[3];
    for (int i = 0; i < 3; i++) {                     /* R [b]x */
        double col[3] = {0}, ek[3] = {0};
        ek[i] = 1.0;
        cross3(b, ek, col);                            /* [b]x e_i */
        for (int r = 0; r < 3; r++) RB[r][i] = dot3(R[r], col);
    }
    db_body(f, db);
    mv3(R, db, Rdb);
    for (int r = 0; r < 2; r++) {
        for (int k = 0; k < 3; k++) H[r][o + k] = -(E[r][0] * RB[0][k] + E[r][1] * RB[1][k] + E[r][2] * RB[2][k]);
        H[r][7] = dot3(E[r], Rdb);
    }
    double cos_t = hypot(u[0], u[1]), ra = fmax(sa, p->fix_sigma_floor) * cos_t, rt = fmax(st, p->fix_tilt_floor);
    double Rm[2] = {ra * ra, rt * rt}, S[2][2];
    for (int r = 0; r < 2; r++)
        for (int c = 0; c < 2; c++) {
            double v = r == c ? Rm[r] : 0.0;
            for (int i = 0; i < n; i++)
                for (int k = 0; k < n; k++) v += H[r][i] * f->P[i][k] * H[c][k];
            S[r][c] = v;
        }
    double det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
    double nis = (z[0] * z[0] * S[1][1] - z[0] * z[1] * (S[0][1] + S[1][0]) + z[1] * z[1] * S[0][0]) / det;
    if (gate && nis > p->fix_gate) return (fxf_fix_t){0, FXF_GATE, nis};
    double dx[FXF_N] = {0};
    for (int r = 0; r < 2; r++) scalar_update(f, n, H[r], z[r], Rm[r], dx, NULL);
    apply_dx(f, dx);
    return (fxf_fix_t){1, FXF_ACCEPTED, nis};
}

/* The Python's reset_heading() just before a late fix is lost in its rewind when the fix is accepted and kept when
 * the fix is refused (the saved state is restored) or never reaches the rewind; reset_first reproduces that. */
fxf_fix_t fxf_update_fix(fxf_t *f, int32_t tow_ms, const double b_enu[3], double sigma_az, double sigma_tilt,
                         int gate, int reset_first) {
    if (f->state == FXF_OFF || !f->has_hist) {
        if (reset_first) fxf_reset_heading(f);
        return (fxf_fix_t){0, FXF_NO_IMU, NAN};
    }
    int64_t t = fxf_abs_time(f, tow_ms);
    double um[3] = {b_enu[1], b_enu[0], -b_enu[2]}, nu = norm3(um);
    for (int i = 0; i < 3; i++) um[i] /= nu;
    fxf_fix_t r;
    if (t >= f->t) {
        if (reset_first) fxf_reset_heading(f);
        if (t - f->t > 200000) return (fxf_fix_t){0, FXF_NO_IMU, NAN};
        r = apply_fix(f, -1, f->t, um, sigma_az, sigma_tilt, gate);
    } else {
        int c = -1;
        for (int i = 0; i < f->nc; i++)
            if (f->clone_t[i] == t) c = i;
        /* the Python keeps 8 s of states; the C has its clones (a fix at another time, or more than FXF_NCLONE
         * epochs late, is refused as stale) */
        if (t < f->hist_start || t < f->t - f->p.keep_us || c < 0) {
            if (reset_first) fxf_reset_heading(f);
            return (fxf_fix_t){0, FXF_STALE, NAN};
        }
        r = apply_fix(f, c, t, um, sigma_az, sigma_tilt, gate);
        if (!r.accepted && reset_first) fxf_reset_heading(f);
    }
    if (r.accepted) f->has_last_fix = 1, f->last_fix_t = t;
    return r;
}

/* -- outputs ------------------------------------------------------------------------------------------------- */
void fxf_attitude_deg(const fxf_t *f, double rph[3]) {
    double R[3][3];
    qmat(f->q, R);
    rph[0] = DEG(atan2(R[2][1], R[2][2]));
    rph[1] = DEG(-asin(fmax(-1.0, fmin(1.0, R[2][0]))));
    rph[2] = pymod(DEG(atan2(R[1][0], R[0][0])), 360.0);
}

double fxf_baseline_azimuth_deg(const fxf_t *f) {
    double R[3][3], b[3], u[3];
    qmat(f->q, R);
    fxf_baseline_body(f, b);
    mv3(R, b, u);
    return pymod(DEG(azimuth(u)), 360.0);
}

void fxf_bias_sigma(fxf_t *f, double out[3]) {
    flush(f);
    for (int i = 0; i < 3; i++) out[i] = sqrt(fmax(f->P[3 + i][3 + i], 0.0));
}

/* a segment's rotation with the current bias and scale, to first order */
static void seg_rot(const fxf_t *f, const fxf_seg_t *g, double out[4]) {
    double v[3], dq[4], db[3];
    for (int i = 0; i < 3; i++) db[i] = f->bg[i] - g->bg_ref[i];
    for (int i = 0; i < 3; i++) v[i] = dot3(g->J[i], db) + g->j[i] * (f->s - g->s_ref);
    qexp(v, dq);
    qmul(g->d, dq, out);
}

int fxf_relative_world(const fxf_t *f, int64_t t0, int64_t t1, double M[3][3], double u1[3]) {
    if (f->state == FXF_OFF || !f->has_t || !f->has_hist || t0 < f->hist_start || t0 < f->t - f->p.keep_us ||
        t1 > f->t + 50000 || t0 > t1)
        return -1;
    /* segments 0 .. nseg-1 are closed, nseg is the open one; t0 must start one, t1 must end one (or be now) */
    int ns = f->nseg, k = 0, now = t1 >= f->t;
#define SEG(i) ((i) < ns ? &f->seg[i] : &f->open)
    double qd[4] = {1.0, 0.0, 0.0, 0.0}, r[4], R1[3][3], D[3][3], b[3];
    const double *q1;
    if (t0 >= f->t) {                                  /* from the newest sample to now: no rotation */
        q1 = f->q;
        goto out;
    }
    while (k < ns && SEG(k)->t0 != t0) k++;
    if (SEG(k)->t0 != t0) return -1;
    if (now) {
        for (; k <= ns; k++) {
            seg_rot(f, SEG(k), r);
            qmul(qd, r, qd);
        }
        q1 = f->q;
    } else {
        for (; k < ns && SEG(k)->t0 < t1; k++) {
            seg_rot(f, SEG(k), r);
            qmul(qd, r, qd);
        }
        if (SEG(k)->t0 != t1) return -1;
        q1 = SEG(k)->q0;                               /* the Python's last state at or before t1 */
    }
out:
#undef SEG
    qmat(q1, R1);
    qmat(qd, D);
    for (int i = 0; i < 3; i++)                        /* M = R1 D^T R1^T */
        for (int j = 0; j < 3; j++) {
            double v = 0.0;
            for (int k2 = 0; k2 < 3; k2++)
                v += R1[i][k2] * (D[0][k2] * R1[j][0] + D[1][k2] * R1[j][1] + D[2][k2] * R1[j][2]);
            M[i][j] = v;
        }
    fxf_baseline_body(f, b);
    mv3(R1, b, u1);
    return 0;
}

int fxf_predict_baseline(fxf_t *f, int64_t t, double u[3], double *sigma_az, double *sigma_tilt) {
    if (f->state != FXF_HEADING || !f->has_t) return -1;
    double M[3][3], u1[3];
    if (fxf_relative_world(f, t < f->t ? t : f->t, f->t, M, u1)) return -1;
    flush(f);
    double R[3][3], b[3], e1[3] = {-u1[1], u1[0], 0.0}, e2[3], ne = norm3(e1), RB[3][3], db[3], Rdb[3];
    for (int i = 0; i < 3; i++) e1[i] /= ne;
    cross3(u1, e1, e2);
    qmat(f->q, R);
    fxf_baseline_body(f, b);
    for (int i = 0; i < 3; i++) {
        double col[3], ek[3] = {0};
        ek[i] = 1.0;
        cross3(b, ek, col);
        for (int r = 0; r < 3; r++) RB[r][i] = dot3(R[r], col);
    }
    db_body(f, db);
    mv3(R, db, Rdb);
    const double *E[2] = {e1, e2};
    double H[2][8] = {{0}}, C[2];
    for (int r = 0; r < 2; r++) {
        for (int k = 0; k < 3; k++) H[r][k] = -(E[r][0] * RB[0][k] + E[r][1] * RB[1][k] + E[r][2] * RB[2][k]);
        H[r][7] = dot3(E[r], Rdb);
        double v = 0.0;
        for (int i = 0; i < 8; i++)
            for (int k = 0; k < 8; k++) v += H[r][i] * f->P[i][k] * H[r][k];
        C[r] = v;
    }
    double cos_t = fmax(hypot(u1[0], u1[1]), 1e-6);
    mv3(M, u1, u);
    *sigma_az = sqrt(fmax(C[0], 0.0)) / cos_t;
    *sigma_tilt = sqrt(fmax(C[1], 0.0));
    return 0;
}
