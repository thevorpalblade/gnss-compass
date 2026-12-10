/* Mahony attitude filter; the C twin of compass/imu/ahrs.py (same steps, float). Boat frame FRD, NED. */
#ifndef FW_AHRS_H
#define FW_AHRS_H
#include <stdbool.h>

typedef struct {
    float q[4], bias[3];
    float kp, ki, kmag, kimag;
    float agree_s;      /* seconds the compass and filter heading have agreed within 10 deg */
    float rot_rate;     /* rad/s about NED down: + = turning to starboard */
    bool initialised;
} ahrs_t;

void ahrs_reset(ahrs_t *s);                      /* kp 1.0, ki 0.02, kmag 0.3, kimag 0.005, not initialised */
void ahrs_init(ahrs_t *s, const float a[3]);     /* roll/pitch from the accelerometer, yaw 0 */
void ahrs_update(ahrs_t *s, const float g[3], const float a[3], float dt, bool has_mag, float mag_psi);
void ahrs_euler(const ahrs_t *s, float *roll, float *pitch, float *yaw);

#endif
