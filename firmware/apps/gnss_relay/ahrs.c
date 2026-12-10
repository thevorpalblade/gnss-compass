#include "ahrs.h"

#include <math.h>

#define G0 9.80665f
#define PI_F 3.14159265358979f
#define BIAS_LEARN_MAX (10.0f * PI_F / 180.0f)   /* learn the offset only once compass and filter agree, */
#define BIAS_LEARN_HOLD 10.0f                    /* ... and have for this many seconds */

static float wrapf(float a) {
    a = fmodf(a + PI_F, 2 * PI_F);
    if (a < 0) a += 2 * PI_F;
    return a - PI_F;
}

static void rot(const float q[4], float R[9]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - w * z);     R[2] = 2 * (x * z + w * y);
    R[3] = 2 * (x * y + w * z);     R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - w * x);
    R[6] = 2 * (x * z - w * y);     R[7] = 2 * (y * z + w * x);     R[8] = 1 - 2 * (x * x + y * y);
}

void ahrs_reset(ahrs_t *s) {
    *s = (ahrs_t){.q = {1, 0, 0, 0}, .kp = 1.0f, .ki = 0.02f, .kmag = 0.3f, .kimag = 0.005f};
}

void ahrs_init(ahrs_t *s, const float a[3]) {
    float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float roll = atan2f(-a[1], -a[2]);
    float sp = n > 0 ? a[0] / n : 0;
    float pitch = asinf(sp > 1 ? 1 : sp < -1 ? -1 : sp);
    float cr = cosf(roll / 2), sr = sinf(roll / 2), cp = cosf(pitch / 2), spp = sinf(pitch / 2);
    s->q[0] = cr * cp;
    s->q[1] = sr * cp;
    s->q[2] = cr * spp;
    s->q[3] = -sr * spp;
    s->initialised = true;
}

void ahrs_update(ahrs_t *s, const float g[3], const float a[3], float dt, bool has_mag, float mag_psi) {
    float R[9], e[3] = {0, 0, 0}, c[3];
    rot(s->q, R);
    float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    float wgt = n > 0 ? 1.0f - fabsf(n - G0) / (0.2f * G0) : 0.0f;
    if (wgt > 0) {
        float ax = a[0] / n, ay = a[1] / n, az = a[2] / n;
        float vx = -R[6], vy = -R[7], vz = -R[8];
        e[0] = wgt * (ay * vz - az * vy);
        e[1] = wgt * (az * vx - ax * vz);
        e[2] = wgt * (ax * vy - ay * vx);
        for (int i = 0; i < 3; i++) s->bias[i] += s->ki * e[i] * dt;
    }
    for (int i = 0; i < 3; i++) c[i] = s->kp * e[i];
    if (has_mag) {
        float d = wrapf(mag_psi - atan2f(R[3], R[0]));
        s->agree_s = fabsf(d) < BIAS_LEARN_MAX ? s->agree_s + dt : 0.0f;
        bool learn = s->agree_s > BIAS_LEARN_HOLD;   /* a large or recent error is slewing, not gyro offset */
        for (int i = 0; i < 3; i++) {
            float em = d * R[6 + i];          /* heading error about NED down, boat frame */
            c[i] += s->kmag * em;
            if (learn) s->bias[i] += s->kimag * em * dt; /* learns the gyro offset gravity can't see */
        }
    }
    float wx = g[0] + s->bias[0] + c[0], wy = g[1] + s->bias[1] + c[1], wz = g[2] + s->bias[2] + c[2];
    float w = s->q[0], x = s->q[1], y = s->q[2], z = s->q[3];
    float dq[4] = {-x * wx - y * wy - z * wz, w * wx + y * wz - z * wy, w * wy - x * wz + z * wx,
                   w * wz + x * wy - y * wx};
    float nq = 0;
    for (int i = 0; i < 4; i++) {
        s->q[i] += 0.5f * dt * dq[i];
        nq += s->q[i] * s->q[i];
    }
    nq = sqrtf(nq);
    for (int i = 0; i < 4; i++) s->q[i] /= nq;
    rot(s->q, R);
    s->rot_rate = R[6] * (g[0] + s->bias[0]) + R[7] * (g[1] + s->bias[1]) + R[8] * (g[2] + s->bias[2]);
}

void ahrs_euler(const ahrs_t *s, float *roll, float *pitch, float *yaw) {
    float R[9];
    rot(s->q, R);
    float sp = R[6] > 1 ? 1 : R[6] < -1 ? -1 : R[6];
    *roll = atan2f(R[7], R[8]);
    *pitch = -asinf(sp);
    *yaw = atan2f(R[3], R[0]);
}
