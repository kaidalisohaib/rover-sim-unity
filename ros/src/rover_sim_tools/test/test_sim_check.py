"""sim_check helpers on synthetic messages (needs the ROS message packages)."""
import json

import pytest

sensor_msgs = pytest.importorskip("sensor_msgs.msg")
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import Float32MultiArray, String  # noqa: E402

from rover_sim_tools import sim_check as sc  # noqa: E402


def test_measured_rate_ignores_first_sample():
    times = [0.0] + [1.0 + i * 0.1 for i in range(21)]   # latched msg, then 10 Hz
    assert sc.measured_rate(times) == pytest.approx(10.0)
    assert sc.rate_verdict(10.0, times, 3.0)[0] == sc.PASS
    assert sc.rate_verdict(20.0, times, 3.0)[0] == sc.FAIL
    assert sc.rate_verdict(10.0, [0.0], 5.0)[0] == sc.FAIL
    assert sc.rate_verdict(0.5, [0.0], 2.0)[0] == sc.WARN


def test_find_datum_variants():
    assert sc.find_datum({"datum": {"lat": 51.4, "lon": -112.7, "alt": 700}}) == (51.4, -112.7)
    assert sc.find_datum({"datum": {"latitude": 1.0, "longitude": 2.0}}) == (1.0, 2.0)
    assert sc.find_datum({"lat_deg": 3.0, "lon_deg": 4.0}) == (3.0, 4.0)
    assert sc.find_datum({"name": "x"}) is None


def _scenario_ctx():
    ctx = {}
    m = String()
    m.data = json.dumps({"name": "flat", "datum": {"lat": 51.4636, "lon": -112.7103, "alt": 680.0}})
    assert sc.chk_scenario(m, ctx) == []
    return ctx


def test_navsat_near_datum():
    ctx = _scenario_ctx()
    fix = sensor_msgs.NavSatFix()
    fix.latitude, fix.longitude, fix.altitude = 51.46365, -112.71025, 681.0
    fix.position_covariance_type = 2
    assert sc.chk_navsat(fix, ctx) == []
    fix.latitude = 45.5
    assert any(lv == sc.FAIL for lv, _ in sc.chk_navsat(fix, ctx))


def test_legacy_gps():
    ctx = _scenario_ctx()
    m = Float32MultiArray()
    m.data = [9.0, 51.4636, -112.7103, float("nan")]
    assert sc.chk_legacy_gps(m, ctx) == []
    m.data = [9.0, 51.4636]
    assert sc.chk_legacy_gps(m, ctx)[0][0] == sc.FAIL


def test_imu_quaternion_and_gravity():
    imu = sensor_msgs.Imu()
    imu.orientation.w = 1.0
    imu.linear_acceleration.z = 9.81
    imu.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
    assert sc.chk_imu(imu, {}) == []
    imu.orientation.w = 0.5
    assert sc.chk_imu(imu, {})[0][0] == sc.FAIL
    imu.orientation.w = 1.0
    imu.linear_acceleration.z = 0.0  # no gravity
    assert any(lv == sc.WARN for lv, _ in sc.chk_imu(imu, {}))


def test_depth_image_checks():
    img = sensor_msgs.Image()
    img.width, img.height, img.encoding = 4, 2, "16UC1"
    img.step = 8
    img.data = bytes(16)
    assert sc.chk_image(img, {}, encoding="16UC1") == []
    img.encoding = "32FC1"
    assert sc.chk_image(img, {}, encoding="16UC1")[0][0] == sc.FAIL


def test_compressed_jpeg_marker():
    c = sensor_msgs.CompressedImage()
    c.format = "jpeg"
    c.data = b"\xff\xd8\xff\xe0rest"
    assert sc.chk_compressed(c, {}) == []
    c.data = b"\x89PNG"
    assert sc.chk_compressed(c, {})[0][0] == sc.FAIL


def test_joint_states_need_wheels():
    js = sensor_msgs.JointState()
    js.name = sc.WHEEL_JOINTS + sc.OTHER_JOINTS
    js.position = [0.0] * len(js.name)
    assert sc.chk_joints(js, {}) == []
    js.name = js.name[1:]
    assert sc.chk_joints(js, {})[0][0] == sc.FAIL


def test_odom_and_displacement():
    o0, o1 = Odometry(), Odometry()
    o0.pose.pose.orientation.w = 1.0
    # start facing +y (yaw 90 deg), move 2 m along +y -> 2 m forward in the body frame
    import math
    o0.pose.pose.orientation.z, o0.pose.pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
    o1.pose.pose = o0.pose.pose.__class__()
    o1.pose.pose.orientation = o0.pose.pose.orientation
    o1.pose.pose.position.y = 2.0
    fwd, left = sc.body_displacement(o0.pose.pose, o1.pose.pose)
    assert fwd == pytest.approx(2.0) and left == pytest.approx(0.0, abs=1e-9)
    assert sc.chk_odom(o0, {}) == []


def test_every_contract_topic_is_listed():
    topics = {s.topic for s in sc.specs(False)}
    for t in ["/odom/wheels", "/joint_states", "/imu/data", "/gps/fix", "/gps/vel",
              "/camera/camera/depth/image_rect_raw", "/webcam_2/image_raw/compressed",
              "/sim/ground_truth/odom", "/sim/ground_truth/fix", "/sim/scenario/info",
              "/sim/referee/state", "roverGPSData"]:
        assert t in topics


def test_all_topic_names_are_legal_ros2_names():
    from rclpy.validate_topic_name import validate_topic_name
    for spec in sc.specs(False):
        validate_topic_name(spec.topic)   # raises on an illegal name such as /webcam/0/...
