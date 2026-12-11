"""Rotation helpers. Body frame FRD, world NED, quaternions (w, x, y, z) rotate body vectors into NED."""
import math

import numpy as np


def skew(v):
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw])


def qexp(v):
    """Quaternion of the rotation vector v (rad)."""
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.array([1.0, 0.5 * v[0], 0.5 * v[1], 0.5 * v[2]])
    s = math.sin(a / 2) / a
    return np.array([math.cos(a / 2), s * v[0], s * v[1], s * v[2]])


def qnorm(q):
    return q / np.linalg.norm(q)


def qmat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def q_from_euler(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def euler(R):
    """(roll, pitch, yaw) of a body -> NED rotation matrix, ZYX convention."""
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
            math.atan2(R[1, 0], R[0, 0]))


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def enu_to_ned(v):
    v = np.asarray(v, float)
    return np.stack([v[..., 1], v[..., 0], -v[..., 2]], -1)


ned_to_enu = enu_to_ned        # the same swap both ways


def azimuth(u_ned) -> float:
    return math.atan2(u_ned[1], u_ned[0])


def baseline_body(rover_side: str, heading_offset_deg: float = 0.0, tilt_offset_deg: float = 0.0):
    """Unit baseline (base -> rover) in the body frame, matching compass.solver.heading_roll:
    starboard rover: bow heading = baseline azimuth - 90 - offset; port: + 90 - offset."""
    a = math.radians((90.0 if rover_side == "starboard" else -90.0) + heading_offset_deg)
    t = math.radians(tilt_offset_deg)
    return np.array([math.cos(t) * math.cos(a), math.cos(t) * math.sin(a), -math.sin(t)])
