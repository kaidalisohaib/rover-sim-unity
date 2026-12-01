"""Pure-Python tests: pose math (ground_truth_localization), bearings, CLI payloads."""
import json
import math

import pytest

from rover_sim_tools import geom
from rover_sim_tools.mqtt_gamepad_cli import button, neutral, tank
from rover_sim_tools.primitive_demo import parse_plan
from rover_sim_tools.referee_cli import begin_payload, parse_arg, pretty, verdict


def test_map_to_odom_recovers_ground_truth():
    # truth: map->base_link; wheel odom drifted: odom->base_link
    map_base = geom.Pose((10.0, -3.0, 0.5), geom.q_from_yaw(math.radians(30)))
    odom_base = geom.Pose((9.2, -2.1, 0.4), geom.q_from_yaw(math.radians(22)))
    map_odom = map_base * odom_base.inverse()        # what ground_truth_localization publishes
    chained = map_odom * odom_base                    # what TF consumers compute
    assert chained.t == pytest.approx(map_base.t, abs=1e-9)
    assert geom.yaw_from_q(chained.q) == pytest.approx(math.radians(30), abs=1e-9)


def test_pose_inverse_roundtrip():
    p = geom.Pose((1, 2, 3), geom.q_normalize((0.1, -0.2, 0.3, 0.9)))
    i = p * p.inverse()
    assert i.t == pytest.approx((0, 0, 0), abs=1e-12)
    assert abs(i.q[3]) == pytest.approx(1.0)


@pytest.mark.parametrize("bearing,yaw_deg", [(0, 90), (90, 0), (180, -90), (270, 180), (45, 45)])
def test_bearing_conversion(bearing, yaw_deg):
    yaw = geom.bearing_deg_to_enu_yaw(bearing)
    assert math.degrees(geom.wrap_pi(yaw - math.radians(yaw_deg))) == pytest.approx(0.0, abs=1e-9)
    assert geom.enu_yaw_to_bearing_deg(yaw) == pytest.approx(bearing % 360, abs=1e-9)


def test_referee_payloads():
    assert begin_payload("drive_forward", parse_arg("3")) == {"op": "begin", "cmd": "drive_forward", "arg": 3}
    assert parse_arg("2.5") == 2.5 and parse_arg("north") == "north"
    assert parse_arg('{"lat": 51.4}') == {"lat": 51.4}
    res = json.dumps({"cmd": "drive_forward", "arg": 3, "pass": True, "distance_m": 2.97})
    assert verdict(res) is True and pretty(res).startswith("PASS")
    assert verdict("not json") is None


def test_primitive_plan():
    assert parse_plan(["drive_forward", "3", "face_bearing", "90"]) == [("drive_forward", 3.0), ("face_bearing", 90.0)]
    with pytest.raises(ValueError):
        parse_plan(["spin", "1"])
    with pytest.raises(ValueError):
        parse_plan(["drive_forward"])


def test_gamepad_json_matches_team_format():
    # keys of gp_to_dict() in rover-2025 human_control_interface/src/gamepad_input_mqtt_pub.py
    team_keys = {"timestamp", "x_button", "o_button", "triangle_button", "square_button", "l1_button",
                 "r1_button", "l2_button", "r2_button", "select_button", "start_button", "home_button",
                 "l3_button", "r3_button", "l_stick_x", "l_stick_y", "l_stick_analog", "r_stick_x",
                 "r_stick_y", "r_stick_analog", "d_pad_x", "d_pad_y"}
    assert set(neutral()) == team_keys
    t = tank(0.5, -0.25)
    assert t["l_stick_y"] == 0.5 and t["r_stick_y"] == -0.25
    assert button("triangle")["triangle_button"] == 1
    with pytest.raises(ValueError):
        button("turbo")
