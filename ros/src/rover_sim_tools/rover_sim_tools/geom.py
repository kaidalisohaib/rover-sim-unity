"""Tiny quaternion / pose helpers (no numpy or tf_transformations needed)."""
import math
from typing import Tuple

Quat = Tuple[float, float, float, float]  # x, y, z, w
Vec3 = Tuple[float, float, float]


def q_norm(q: Quat) -> float:
    return math.sqrt(sum(c * c for c in q))


def q_normalize(q: Quat) -> Quat:
    n = q_norm(q)
    if n == 0.0:
        return (0.0, 0.0, 0.0, 1.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def q_mul(a: Quat, b: Quat) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def q_conj(q: Quat) -> Quat:
    return (-q[0], -q[1], -q[2], q[3])


def q_rotate(q: Quat, v: Vec3) -> Vec3:
    r = q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), q_conj(q))
    return (r[0], r[1], r[2])


def yaw_from_q(q: Quat) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def q_from_yaw(yaw: float) -> Quat:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class Pose:
    """Rigid transform: p_parent = R * p_child + t."""

    __slots__ = ("t", "q")

    def __init__(self, t: Vec3 = (0.0, 0.0, 0.0), q: Quat = (0.0, 0.0, 0.0, 1.0)):
        self.t = tuple(float(c) for c in t)
        self.q = q_normalize(tuple(float(c) for c in q))

    def __mul__(self, other: "Pose") -> "Pose":
        r = q_rotate(self.q, other.t)
        return Pose((self.t[0] + r[0], self.t[1] + r[1], self.t[2] + r[2]), q_mul(self.q, other.q))

    def inverse(self) -> "Pose":
        qi = q_conj(self.q)
        r = q_rotate(qi, self.t)
        return Pose((-r[0], -r[1], -r[2]), qi)

    def __repr__(self) -> str:
        return f"Pose(t={self.t}, q={self.q})"


def pose_from_msg(p) -> Pose:
    """geometry_msgs/Pose -> Pose."""
    return Pose((p.position.x, p.position.y, p.position.z),
                (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))


def bearing_deg_to_enu_yaw(bearing_deg: float) -> float:
    """Compass bearing (deg, clockwise from true north) -> ENU yaw (rad, CCW from east)."""
    return wrap_pi(math.radians(90.0 - bearing_deg))


def enu_yaw_to_bearing_deg(yaw: float) -> float:
    return (90.0 - math.degrees(yaw)) % 360.0
