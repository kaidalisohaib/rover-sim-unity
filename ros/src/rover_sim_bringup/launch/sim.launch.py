"""ROS side of the Unity rover sim.

    ros2 launch rover_sim_bringup sim.launch.py
    ros2 launch rover_sim_bringup sim.launch.py localization:=ground_truth
    ros2 launch rover_sim_bringup sim.launch.py camera_rtp:=true rtp_host:=192.168.1.50
    ros2 launch rover_sim_bringup sim.launch.py drive_controller:=false   (the sim's built-in /cmd_vel kinematics)

Starts: ROS-TCP-Endpoint (Unity bridge), robot_state_publisher (URDF), foxglove_bridge, the drive
controller (rover_drive_control: /cmd_vel -> /drive/wheel_cmd, /drive/odom), the arm action servers
(rover_arm_control: FollowJointTrajectory + GripperCommand -> /arm/joint_cmd) and the sim helper nodes. Every node runs with use_sim_time:=true (Unity publishes /clock).
Show all arguments with:  ros2 launch rover_sim_bringup sim.launch.py --show-args
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LOCALIZATION_CHOICES = ("none", "ground_truth")


def _as_bool(value: str, name: str) -> bool:
    v = value.strip().lower()
    if v in ("true", "1", "yes", "on"):
        return True
    if v in ("false", "0", "no", "off"):
        return False
    raise RuntimeError(f"launch argument {name}:={value} is not a boolean (use true or false)")


def _load_urdf(path: str) -> str:
    if not os.path.isfile(path):
        raise RuntimeError(f"URDF not found: {path}")
    if path.endswith(".xacro"):
        import xacro  # only needed for .xacro models

        return xacro.process_file(path).toxml()
    with open(path, "r", encoding="utf-8") as f:
        return f.read()


def _setup(context, *args, **kwargs):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        "localization", "foxglove", "foxglove_port", "endpoint_port", "endpoint_ip",
        "tcp_client_timeout", "use_sim_time", "model", "camera_rtp", "rtp_host", "fake_esc",
        "fake_esc_port", "drive_controller", "drive_params", "drive_publish_tf", "arm_actions",
    )}

    localization = cfg["localization"].strip().lower()
    if localization not in LOCALIZATION_CHOICES:
        raise RuntimeError(
            f"localization:={cfg['localization']} is not valid. Choose one of: "
            + ", ".join(LOCALIZATION_CHOICES))
    use_sim_time = _as_bool(cfg["use_sim_time"], "use_sim_time")
    try:
        endpoint_port = int(cfg["endpoint_port"])
        foxglove_port = int(cfg["foxglove_port"])
        tcp_timeout = float(cfg["tcp_client_timeout"])
    except ValueError as e:
        raise RuntimeError(f"bad numeric launch argument: {e}") from e

    common = {"use_sim_time": use_sim_time}
    actions = [
        LogInfo(msg=f"[rover_sim] endpoint {cfg['endpoint_ip']}:{endpoint_port}, "
                    f"localization={localization}, foxglove={cfg['foxglove']} (:{foxglove_port}), "
                    f"use_sim_time={use_sim_time}"),
        Node(
            package="ros_tcp_endpoint",
            executable="default_server_endpoint",
            name="ros_tcp_endpoint",
            emulate_tty=True,
            output="screen",
            parameters=[{
                "ROS_IP": cfg["endpoint_ip"],
                "ROS_TCP_PORT": endpoint_port,
                "TCP_CLIENT_TIMEOUT": tcp_timeout,
                **common,
            }],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": _load_urdf(cfg["model"]), **common}],
        ),
    ]

    if _as_bool(cfg["foxglove"], "foxglove"):
        actions.append(Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[{"port": foxglove_port, "address": "0.0.0.0", **common}],
        ))

    if _as_bool(cfg["drive_controller"], "drive_controller"):
        params = [cfg["drive_params"]] if cfg["drive_params"] else []
        actions.append(Node(
            package="rover_drive_control",
            executable="drive_controller",
            name="drive_controller",
            output="screen",
            parameters=params + [{"publish_tf": _as_bool(cfg["drive_publish_tf"], "drive_publish_tf"),
                                  **common}],
        ))

    if _as_bool(cfg["arm_actions"], "arm_actions"):
        actions.append(Node(
            package="rover_arm_control",
            executable="arm_action_server",
            name="arm_action_server",
            output="screen",
            parameters=[common],
        ))

    if localization == "ground_truth":
        actions.append(Node(
            package="rover_sim_tools",
            executable="ground_truth_localization",
            name="ground_truth_localization",
            output="screen",
            parameters=[common],
        ))

    if _as_bool(cfg["camera_rtp"], "camera_rtp"):
        actions.append(Node(
            package="rover_sim_tools",
            executable="sim_camera_server",
            name="sim_camera_server",
            output="screen",
            parameters=[{"host": cfg["rtp_host"], **common}],
        ))

    if _as_bool(cfg["fake_esc"], "fake_esc"):
        actions.append(Node(
            package="rover_sim_tools",
            executable="fake_esc",
            name="fake_esc",
            output="screen",
            parameters=[{"port": cfg["fake_esc_port"], **common}],
        ))

    return actions


def generate_launch_description():
    default_drive = os.path.join(
        get_package_share_directory("rover_drive_control"), "config", "drive.yaml")
    default_model = os.path.join(
        get_package_share_directory("rover_sim_description"), "urdf", "rover.urdf")
    args = [
        DeclareLaunchArgument("localization", default_value="none",
                              description="map->odom source: none (your EKF provides it) or "
                                          "ground_truth (from /sim/ground_truth/odom)"),
        DeclareLaunchArgument("foxglove", default_value="true",
                              description="start foxglove_bridge (websocket)"),
        DeclareLaunchArgument("foxglove_port", default_value="8765",
                              description="foxglove_bridge websocket port"),
        DeclareLaunchArgument("endpoint_port", default_value="10000",
                              description="ROS-TCP-Endpoint port Unity connects to"),
        DeclareLaunchArgument("endpoint_ip", default_value="0.0.0.0",
                              description="ROS-TCP-Endpoint bind address (0.0.0.0 = all interfaces)"),
        DeclareLaunchArgument("tcp_client_timeout", default_value="10.0",
                              description="seconds of silence from Unity before the endpoint drops "
                                          "the connection (0 = never)"),
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="use /clock from Unity (leave true for the sim)"),
        DeclareLaunchArgument("model", default_value=default_model,
                              description="URDF (or .xacro) for robot_state_publisher"),
        DeclareLaunchArgument("camera_rtp", default_value="false",
                              description="start sim_camera_server (webcams -> H.264 RTP UDP 5000-5002)"),
        DeclareLaunchArgument("rtp_host", default_value=os.environ.get("CAMERA_RTP_HOST", "127.0.0.1"),
                              description="where sim_camera_server sends RTP (base station IP)"),
        DeclareLaunchArgument("drive_controller", default_value="true",
                              description="run rover_drive_control (turns /cmd_vel into /drive/wheel_cmd and "
                                          "publishes /drive/odom); false = the sim does the /cmd_vel kinematics"),
        DeclareLaunchArgument("drive_params", default_value=default_drive,
                              description="parameter file for the drive controller"),
        DeclareLaunchArgument("drive_publish_tf", default_value="false",
                              description="drive controller also publishes odom->base_link (set the sim's "
                                          "tf.publish_odom to false first)"),
        DeclareLaunchArgument("arm_actions", default_value="true",
                              description="run rover_arm_control (/arm_controller/follow_joint_trajectory and "
                                          "/gripper_controller/gripper_cmd actions for MoveIt / arm autonomy)"),
        DeclareLaunchArgument("fake_esc", default_value="false",
                              description="start fake_esc (slcan pty) in this container"),
        DeclareLaunchArgument("fake_esc_port", default_value="/tmp/ttyFAKECAN",
                              description="symlink fake_esc creates for its pty"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
