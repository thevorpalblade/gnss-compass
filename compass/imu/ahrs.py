"""Mahony attitude filter. Reference for firmware/apps/gnss_relay/ahrs.c: same steps in the same order.

Boat frame FRD, world NED, q rotates boat vectors into NED. The accelerometer gives specific force
(about (0, 0, -g) when level)."""
import math

G0 = 9.80665
BIAS_LEARN_MAX = math.radians(10)   # learn the gyro offset only once the compass and filter roughly agree,
BIAS_LEARN_HOLD = 10.0              # ... and have for this many seconds (start-up slewing has settled)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def quat_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def rot(q):
    w, x, y, z = q
    return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]


def euler_of(q):
    R = rot(q)
    return math.atan2(R[7], R[8]), -math.asin(max(-1.0, min(1.0, R[6]))), math.atan2(R[3], R[0])


def rot_zyx_rows(psi, pitch, roll):
    """First and third rows of R = Rz(psi) Ry(pitch) Rx(roll): u = R^T e_x, w = R^T e_z."""
    cy, sy = math.cos(psi), math.sin(psi)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    u = (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr)
    w = (-sp, cp * sr, cp * cr)
    return u, w


class Mahony:
    def __init__(self, kp=1.0, ki=0.02, kmag=0.3, kimag=0.005):
        self.kp, self.ki, self.kmag, self.kimag = kp, ki, kmag, kimag
        self.q = None
        self.bias = [0.0, 0.0, 0.0]
        self.rot_rate = 0.0
        self.agree_s = 0.0

    def init(self, acc):
        n = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        roll = math.atan2(-acc[1], -acc[2])
        pitch = math.asin(max(-1.0, min(1.0, acc[0] / n)))
        self.q = quat_from_euler(roll, pitch, 0.0)

    def update(self, gyro, acc, dt, mag_psi=None):
        q = self.q
        R = rot(q)
        e = [0.0, 0.0, 0.0]
        n = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        wgt = 1.0 - abs(n - G0) / (0.2 * G0) if n > 0 else 0.0
        if wgt > 0:
            ax, ay, az = acc[0] / n, acc[1] / n, acc[2] / n
            vx, vy, vz = -R[6], -R[7], -R[8]
            e = [wgt * (ay * vz - az * vy), wgt * (az * vx - ax * vz), wgt * (ax * vy - ay * vx)]
            for i in range(3):
                self.bias[i] += self.ki * e[i] * dt
        c = [self.kp * e[i] for i in range(3)]
        if mag_psi is not None:
            d = wrap(mag_psi - math.atan2(R[3], R[0]))
            self.agree_s = self.agree_s + dt if abs(d) < BIAS_LEARN_MAX else 0.0
            learn = self.agree_s > BIAS_LEARN_HOLD   # a large or recent error is slewing, not gyro offset
            for i in range(3):
                em = d * R[6 + i]          # heading error about NED down, in the boat frame
                c[i] += self.kmag * em
                if learn:
                    self.bias[i] += self.kimag * em * dt   # learns the gyro offset gravity can't see
        wx, wy, wz = (gyro[i] + self.bias[i] + c[i] for i in range(3))
        w, x, y, z = q
        dq = (-x * wx - y * wy - z * wz, w * wx + y * wz - z * wy,
              w * wy - x * wz + z * wx, w * wz + x * wy - y * wx)
        q = [q[i] + 0.5 * dt * dq[i] for i in range(4)]
        nq = math.sqrt(sum(v * v for v in q))
        self.q = [v / nq for v in q]
        R = rot(self.q)
        self.rot_rate = sum(R[6 + i] * (gyro[i] + self.bias[i]) for i in range(3))

    def euler(self):
        return euler_of(self.q)
