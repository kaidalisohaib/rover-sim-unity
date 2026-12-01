import math

import pytest

from rover_drive_control import kinematics as k

WX = [0.4388, 0.4388, -0.4388, -0.4388]
WY = [0.3638, -0.3638, 0.3638, -0.3638]
R = 0.1465
MAX = math.pi / 2


def roundtrip(mode, vx, vy, wz):
    s, d = k.inverse(mode, vx, vy, wz, WX, WY, R, MAX)
    return k.forward(s, d, WX, WY, R)


def test_parse_mode():
    assert k.parse_mode("SKID") == k.SKID
    assert k.parse_mode(" crab ") == k.FOUR_WS
    assert k.parse_mode("ackermann") == k.FOUR_WS
    assert k.parse_mode("banana") is None


def test_skid_straight_and_turn():
    s, d = k.inverse(k.SKID, 1.0, 0.5, 0.0, WX, WY, R, MAX)
    assert d == [0.0] * 4
    assert all(v == pytest.approx(1.0 / R) for v in s)          # vy ignored
    s, _ = k.inverse(k.SKID, 0.0, 0.0, 1.0, WX, WY, R, MAX)
    assert s[k.FL] < 0 < s[k.FR] and s[k.BL] < 0 < s[k.BR]          # spin left: left wheels back


@pytest.mark.parametrize("twist", [(0.5, 0.0, 0.0), (0.4, 0.0, 0.3), (0.0, 0.0, 0.8), (-0.3, 0.0, -0.5)])
def test_skid_roundtrip(twist):
    vx, vy, wz = roundtrip(k.SKID, *twist)
    assert (vx, vy, wz) == pytest.approx(twist, abs=1e-9)


@pytest.mark.parametrize("twist", [(0.5, 0.2, 0.0), (0.4, 0.0, 0.3), (0.0, 0.3, 0.0), (0.3, -0.2, 0.4), (-0.5, 0.1, -0.2)])
def test_4ws_roundtrip(twist):
    vx, vy, wz = roundtrip(k.FOUR_WS, *twist)
    assert (vx, vy, wz) == pytest.approx(twist, abs=1e-9)


def test_4ws_point_turn_angles():
    s, d = k.inverse(k.FOUR_WS, 0.0, 0.0, 1.0, WX, WY, R, MAX)
    # Every wheel tangent to the circle around the centre: |angle| = atan(x / y), about 50 deg on this rover.
    assert abs(d[k.FL]) == pytest.approx(math.atan2(WX[0], WY[0]), abs=1e-9)
    assert d[k.FL] == pytest.approx(-d[k.FR]) and d[k.FL] == pytest.approx(-d[k.BL])
    r = math.hypot(WX[0], WY[0])
    assert all(abs(v) == pytest.approx(r / R) for v in s)


def test_4ws_folds_and_clamps():
    # Pure sideways to the right: wheels at -90 deg, or folded to +90 with reversed speed.
    s, d = k.inverse(k.FOUR_WS, 0.0, -0.5, 0.0, WX, WY, R, MAX)
    assert all(abs(abs(a) - math.pi / 2) < 1e-9 for a in d)
    # Limit 30 deg: angles clamp.
    _, d = k.inverse(k.FOUR_WS, 0.1, 0.5, 0.0, WX, WY, R, math.radians(30))
    assert all(abs(a) <= math.radians(30) + 1e-12 for a in d)


def test_stopped_wheel_keeps_previous_angle():
    prev = [0.3, -0.2, 0.1, 0.0]
    s, d = k.inverse(k.FOUR_WS, 0.0, 0.0, 0.0, WX, WY, R, MAX, prev_steer=prev)
    assert s == [0.0] * 4 and d == prev


def test_scale_keeps_ratio():
    s, f = k.scale_to_limit([20.0, 10.0, -5.0, 0.0], 10.0)
    assert f == 0.5 and s == [10.0, 5.0, -2.5, 0.0]
    s, f = k.scale_to_limit([1.0, 2.0, 3.0, 4.0], 10.0)
    assert f == 1.0


def test_align_scale():
    assert k.align_scale(0.05, math.radians(10), 0.35) == 1.0
    assert k.align_scale(math.radians(45), math.radians(10), 0.35) == pytest.approx(math.cos(math.radians(45)))
    assert k.align_scale(math.radians(89), math.radians(10), 0.35) == 0.35


def test_odometry_circle():
    o = k.Odometry2D()
    for _ in range(1000):                       # 1 m/s, 0.5 rad/s for 2*pi/0.5 s = one full circle
        o.step(1.0, 0.0, 0.5, 2 * math.pi / 0.5 / 1000)
    assert (o.x, o.y) == pytest.approx((0.0, 0.0), abs=1e-4)
    assert o.yaw == pytest.approx(0.0, abs=1e-9)


def test_rate_limit():
    assert k.rate_limit(0.0, 1.0, 0.1) == 0.1
    assert k.rate_limit(1.0, 0.0, 0.1) == 0.9
    assert k.rate_limit(0.5, 0.55, 0.1) == 0.55
