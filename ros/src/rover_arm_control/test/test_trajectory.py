import pytest

from rover_arm_control.trajectory import Trajectory, grip_fraction, with_start


def test_linear_between_points():
    t = Trajectory([(0.0, [0.0, 1.0], None), (2.0, [1.0, -1.0], None)])
    pos, vel = t.sample(1.0)
    assert pos == pytest.approx([0.5, 0.0]) and vel == pytest.approx([0.5, -1.0])
    assert t.sample(-1.0)[0] == [0.0, 1.0]
    assert t.sample(5.0) == ([1.0, -1.0], [0.0, 0.0])


def test_cubic_hits_points_and_velocities():
    t = Trajectory([(0.0, [0.0], [0.0]), (1.0, [1.0], [0.0]), (2.0, [0.0], [0.0])])
    assert t.sample(1.0)[0] == pytest.approx([1.0])
    assert t.sample(0.5)[0] == pytest.approx([0.5])          # symmetric smoothstep
    assert t.sample(0.0)[1] == pytest.approx([0.0])
    assert t.sample(0.999)[1][0] == pytest.approx(0.0, abs=0.01)
    # velocity matches the numerical derivative
    p1, v = t.sample(0.3)
    p2, _ = t.sample(0.3001)
    assert (p2[0] - p1[0]) / 0.0001 == pytest.approx(v[0], rel=1e-3)


def test_with_start_prepends_current():
    pts = [(1.0, [1.0], None)]
    out = with_start(pts, [0.2])
    assert out[0] == (0.0, [0.2], [0.0]) and out[1] == pts[0]
    assert with_start([(0.0, [1.0], None)], [0.2]) == [(0.0, [1.0], None)]


def test_rejects_bad_trajectories():
    with pytest.raises(ValueError):
        Trajectory([])
    with pytest.raises(ValueError):
        Trajectory([(1.0, [0.0], None), (1.0, [1.0], None)])
    with pytest.raises(ValueError):
        Trajectory([(0.0, [0.0], None), (1.0, [1.0, 2.0], None)])


def test_grip_fraction():
    assert grip_fraction(0.045, 0.045) == 0.0
    assert grip_fraction(0.0, 0.045) == 1.0
    assert grip_fraction(0.0225, 0.045) == pytest.approx(0.5)
    assert grip_fraction(0.1, 0.045) == 0.0 and grip_fraction(-0.01, 0.045) == 1.0
