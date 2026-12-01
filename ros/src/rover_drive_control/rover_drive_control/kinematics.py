"""Kinematics of a 4-wheel rover whose wheels each steer about a vertical axis through the wheel centre.

Body frame is REP-103 (x forward, y left, z up). Wheel order everywhere: FL, FR, BL, BR.
Wheel speeds are rad/s (positive rolls the rover forward), steering angles are rad (positive turns the
wheel's heading to the left), both as in /joint_states.

No ROS imports here, so it is easy to test and to reuse on the real rover.
"""

import math

FL, FR, BL, BR = 0, 1, 2, 3
WHEELS = ("fl", "fr", "bl", "br")

SKID = "skid"
FOUR_WS = "4ws"

_MODE_ALIASES = {
    "skid": SKID, "tank": SKID, "diff": SKID, "differential": SKID,
    "4ws": FOUR_WS, "ackermann": FOUR_WS, "point_turn_auto": FOUR_WS, "crab": FOUR_WS,
    "four_wheel_steer": FOUR_WS, "swerve": FOUR_WS,
}


def parse_mode(text):
    """Steering mode from a string; None if it is not a known mode."""
    return _MODE_ALIASES.get((text or "").strip().lower())


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def inverse(mode, vx, vy, wz, wheel_x, wheel_y, radius, max_steer, prev_steer=None):
    """Body twist (vx, vy m/s, wz rad/s) to wheel speeds (rad/s) and steering angles (rad).

    Skid mode ignores vy and keeps the wheels straight. 4WS points each wheel along its own velocity, folds
    the angle into [-pi/2, pi/2] by reversing the wheel, then clamps it to +/- max_steer. A wheel with no
    velocity keeps its previous steering angle (prev_steer, else 0).
    """
    speeds, steers = [0.0] * 4, [0.0] * 4
    for i in range(4):
        if mode == SKID:
            speeds[i] = (vx - wz * wheel_y[i]) / radius
            steers[i] = 0.0
            continue
        wx = vx - wz * wheel_y[i]
        wy = vy + wz * wheel_x[i]
        speed = math.hypot(wx, wy)
        if speed < 1e-6:
            speeds[i] = 0.0
            steers[i] = prev_steer[i] if prev_steer is not None else 0.0
            continue
        delta = math.atan2(wy, wx)
        if delta > math.pi / 2:
            delta -= math.pi
            speed = -speed
        elif delta < -math.pi / 2:
            delta += math.pi
            speed = -speed
        steers[i] = clamp(delta, -max_steer, max_steer)
        speeds[i] = speed / radius
    return speeds, steers


def scale_to_limit(speeds, max_speed):
    """Scale all wheel speeds by the same factor so none exceeds max_speed (keeps the path curvature)."""
    peak = max(abs(s) for s in speeds)
    if peak <= max_speed or peak <= 0.0:
        return list(speeds), 1.0
    k = max_speed / peak
    return [s * k for s in speeds], k


def align_scale(steer_error, threshold, floor):
    """Speed factor for a wheel whose steering is still turning toward its target (does not scrub sideways)."""
    e = abs(steer_error)
    if e <= threshold:
        return 1.0
    return max(floor, math.cos(e))


def forward(speeds, steers, wheel_x, wheel_y, radius, steer_eps=0.02):
    """Wheel speeds and steering angles to the body twist (vx, vy, wz), least squares over the 4 wheels.

    Each wheel gives r*w*cos(d) = vx - wz*y and r*w*sin(d) = vy + wz*x. With every wheel straight, vy is not
    observable and the classic differential-drive solution (vx, wz from the first rows) is used.
    """
    rows, rhs = [], []
    any_steer = False
    for i in range(4):
        v = speeds[i] * radius
        d = steers[i]
        if abs(d) > steer_eps:
            any_steer = True
        rows.append((1.0, 0.0, -wheel_y[i]))
        rhs.append(v * math.cos(d))
        rows.append((0.0, 1.0, wheel_x[i]))
        rhs.append(v * math.sin(d))
    if not any_steer:
        n = 4.0
        sy = sum(-y for y in wheel_y)
        syy = sum(y * y for y in wheel_y)
        b0 = sum(rhs[0::2])
        b2 = sum(-wheel_y[i] * rhs[2 * i] for i in range(4))
        det = n * syy - sy * sy
        if abs(det) < 1e-12:
            return 0.0, 0.0, 0.0
        vx = (b0 * syy - sy * b2) / det
        wz = (n * b2 - sy * b0) / det
        return vx, 0.0, wz
    # Normal equations A^T A u = A^T b (3x3).
    ata = [[0.0] * 3 for _ in range(3)]
    atb = [0.0] * 3
    for row, b in zip(rows, rhs):
        for r in range(3):
            atb[r] += row[r] * b
            for c in range(3):
                ata[r][c] += row[r] * row[c]
    u = _solve3(ata, atb)
    return u if u is not None else (0.0, 0.0, 0.0)


def _solve3(a, b):
    def det3(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det3(a)
    if abs(d) < 1e-12:
        return None
    out = []
    for k in range(3):
        m = [list(r) for r in a]
        for r in range(3):
            m[r][k] = b[r]
        out.append(det3(m) / d)
    return tuple(out)


class Odometry2D:
    """Planar pose integrated from body twists (midpoint heading)."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0

    def reset(self):
        self.x = self.y = self.yaw = 0.0

    def step(self, vx, vy, wz, dt):
        if dt <= 0.0:
            return
        mid = self.yaw + 0.5 * wz * dt
        c, s = math.cos(mid), math.sin(mid)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))


def rate_limit(current, target, max_step):
    return current + clamp(target - current, -max_step, max_step)
