"""Joint trajectory sampling, no ROS imports (unit tested).

A trajectory is a list of (t, positions, velocities-or-None) with t in seconds from the start, increasing.
Between two points with velocities on both ends the sample is a cubic Hermite spline (what the MoveIt time
parameterisation produces); otherwise it is linear. Before the first point it holds the first point; after the
last, the last.
"""

import bisect


class Trajectory:
    def __init__(self, points):
        if not points:
            raise ValueError("empty trajectory")
        times = [p[0] for p in points]
        if any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError("time_from_start must increase")
        n = len(points[0][1])
        for _, pos, vel in points:
            if len(pos) != n or (vel is not None and len(vel) != n):
                raise ValueError("every point needs one value per joint")
        self.points = points
        self.times = times
        self.duration = times[-1]

    def sample(self, t):
        """(positions, velocities) at time t."""
        pts = self.points
        if t <= self.times[0]:
            return list(pts[0][1]), ([0.0] * len(pts[0][1]) if t < self.times[0] else _vel(pts[0]))
        if t >= self.duration:
            return list(pts[-1][1]), [0.0] * len(pts[-1][1])
        i = bisect.bisect_right(self.times, t) - 1
        t0, p0, v0 = pts[i]
        t1, p1, v1 = pts[i + 1]
        h = t1 - t0
        s = (t - t0) / h
        if v0 is not None and v1 is not None:
            h00 = 2 * s ** 3 - 3 * s ** 2 + 1
            h10 = s ** 3 - 2 * s ** 2 + s
            h01 = -2 * s ** 3 + 3 * s ** 2
            h11 = s ** 3 - s ** 2
            d00 = (6 * s ** 2 - 6 * s) / h
            d10 = 3 * s ** 2 - 4 * s + 1
            d01 = (-6 * s ** 2 + 6 * s) / h
            d11 = 3 * s ** 2 - 2 * s
            pos = [h00 * a + h10 * h * va + h01 * b + h11 * h * vb for a, b, va, vb in zip(p0, p1, v0, v1)]
            vel = [d00 * a + d10 * va + d01 * b + d11 * vb for a, b, va, vb in zip(p0, p1, v0, v1)]
            return pos, vel
        pos = [a + (b - a) * s for a, b in zip(p0, p1)]
        vel = [(b - a) / h for a, b in zip(p0, p1)]
        return pos, vel


def _vel(point):
    return list(point[2]) if point[2] is not None else [0.0] * len(point[1])


def with_start(points, start_positions):
    """Prepend the current positions at t=0 when the trajectory does not start at t=0 (as ros2_control does)."""
    if points and points[0][0] > 1e-9:
        return [(0.0, list(start_positions), [0.0] * len(start_positions))] + list(points)
    return list(points)


def grip_fraction(opening_m, max_opening_m):
    """Jaw opening in metres (0 = closed) to the /arm/joint_cmd gripper value (0 = open .. 1 = closed)."""
    if max_opening_m <= 0:
        return 0.0
    f = 1.0 - opening_m / max_opening_m
    return min(1.0, max(0.0, f))
