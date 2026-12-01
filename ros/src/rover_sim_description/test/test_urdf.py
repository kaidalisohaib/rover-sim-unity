"""URDF contract checks: canonical names, joint types/axes/limits, generated file up to date."""
import math
import os
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "..", "urdf", "rover.urdf")
XACRO = os.path.join(HERE, "..", "urdf", "rover.urdf.xacro")

LINKS = """base_link left_rocker_link right_rocker_link diff_link left_diff_rod_link right_diff_rod_link
fl_steer_link fr_steer_link bl_steer_link br_steer_link fl_wheel_link fr_wheel_link bl_wheel_link
br_wheel_link imu_link gps_link gps_aux_link camera_link camera_color_optical_frame
camera_depth_optical_frame webcam_0_link webcam_0_optical_frame webcam_1_link webcam_1_optical_frame
webcam_2_link webcam_2_optical_frame""".split()
ARM_JOINTS = ["arm_waist_joint", "arm_shoulder_joint", "arm_elbow_joint", "arm_wrist_pitch_joint",
              "arm_wrist_roll_joint"]
GRIPPER_JOINTS = ["arm_gripper_joint", "arm_gripper_mirror_joint"]


@pytest.fixture(scope="module")
def robot():
    return ET.parse(URDF).getroot()


def _joints(robot):
    return {j.get("name"): j for j in robot.findall("joint")}


def test_links_present(robot):
    names = {l.get("name") for l in robot.findall("link")}
    missing = [l for l in LINKS if l not in names]
    assert not missing, missing
    assert all(n.startswith("arm_") for n in names - set(LINKS))


def _axis(j):
    a = j.find("axis")
    return tuple(float(v) for v in a.get("xyz").split()) if a is not None else None


def test_joint_types_axes_limits(robot):
    j = _joints(robot)
    for side in ("left", "right"):
        r = j[f"{side}_rocker_joint"]
        assert r.get("type") == "revolute" and _axis(r) == (0, 1, 0)
        lim = r.find("limit")
        assert float(lim.get("lower")) == -0.8 and float(lim.get("upper")) == 0.8
    assert j["diff_joint"].get("type") == "revolute" and _axis(j["diff_joint"]) == (0, 0, 1)
    for c in ("fl", "fr", "bl", "br"):
        s = j[f"{c}_steer_joint"]
        assert s.get("type") == "revolute" and _axis(s) == (0, 0, 1)
        assert float(s.find("limit").get("upper")) == pytest.approx(math.pi / 2)
        w = j[f"{c}_wheel_joint"]
        assert w.get("type") == "continuous" and _axis(w) == (0, 1, 0)
    for name in ARM_JOINTS:
        assert name in j and j[name].get("type") == "revolute"
    # Parallel gripper: two jaws sliding toward each other, the second mimics the first.
    for name in GRIPPER_JOINTS:
        assert name in j and j[name].get("type") == "prismatic"
        lim = j[name].find("limit")
        assert float(lim.get("lower")) == 0.0 and 0.0 < float(lim.get("upper")) < 0.1
    assert j["arm_gripper_mirror_joint"].find("mimic").get("joint") == "arm_gripper_joint"
    for name, jt in j.items():
        if jt.get("type") == "fixed":
            continue
        ax = _axis(jt)
        assert ax is not None and sorted(abs(v) for v in ax) == [0, 0, 1], f"{name} axis {ax}"


def test_masses_positive(robot):
    total = 0.0
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        assert inertial is not None, f"{link.get('name')} has no inertial (Unity needs one)"
        m = float(inertial.find("mass").get("value"))
        assert m > 0, link.get("name")
        total += m
    assert 30.0 < total < 45.0


def test_wheel_collision_cylinder(robot):
    for c in ("fl", "fr", "bl", "br"):
        link = [l for l in robot.findall("link") if l.get("name") == f"{c}_wheel_link"][0]
        cyl = link.find("collision/geometry/cylinder")
        assert float(cyl.get("radius")) == pytest.approx(0.135)
        assert float(cyl.get("length")) == pytest.approx(0.120)


def test_visuals_and_collisions_use_proxy_primitives(robot):
    for link in robot.findall("link"):
        for geom in link.findall("visual/geometry") + link.findall("collision/geometry"):
            assert not geom.findall("mesh"), link.get("name")
            assert any(geom.find(kind) is not None for kind in ("box", "cylinder", "sphere")), link.get("name")


def test_generated_urdf_up_to_date():
    xacro = pytest.importorskip("xacro")
    gen = ET.fromstring(xacro.process_file(XACRO).toxml())
    cur = ET.parse(URDF).getroot()

    def canon(e):
        return (e.tag, tuple(sorted(e.attrib.items())), tuple(canon(c) for c in e if isinstance(c.tag, str)))
    assert canon(gen) == canon(cur), "rover.urdf is stale: run `ros/sim urdf`"
