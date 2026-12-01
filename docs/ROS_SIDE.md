# ROS side of the rover sim (Docker + ROS 2 Humble)

> The checked-in plain URDF is generated from `ros/src/rover_sim_description/urdf/rover.urdf.xacro`.
> It uses approximate primitive geometry and simulation parameters. These values are not hardware measurements.
> Positive wheel joint velocity (axis +y) rolls the rover forward on all four wheels.

The ROS side runs in Docker and talks to the Unity player over **one TCP port (10000)**. Docker files are in
`ros/docker`, and ROS source packages are in `ros/src`; both are part of this simulator repository.
The container provides the ROS-TCP-Endpoint (bridge), the robot model (URDF + `robot_state_publisher`),
Foxglove, an MQTT broker, and helper nodes that let the team's real CIRC 2026 code run against the sim.
The topic contract is [INTERFACES.md](INTERFACES.md). Changes this side needs are under
[Proposed contract changes](#proposed-contract-changes).

---

## 1. Quick start

You need Docker: **Docker Engine** on Linux, **Docker Desktop** on macOS (Apple Silicon or Intel) and Windows.
All commands run from this repository root. No second checkout is needed for normal simulation. Set
`ROVER_2025_DIR=/path/to/rover-2025` in `ros/.env` or the shell environment only when using the optional
`--team-drive` profile.

```bash
ros/sim build        # first time only: builds the image (~10 min) and the ROS workspace
ros/sim up           # starts the endpoint, robot_state_publisher, foxglove_bridge, MQTT
```

Then start the Unity sim (Editor or a built player). It connects to `127.0.0.1:10000`.
From another machine, use `-ros-ip <this machine's IP>`.

```bash
ros/sim check        # smoke test every topic coming from Unity (PASS/FAIL table)
ros/sim teleop       # drive with the keyboard (i = forward, j/l = turn, k = stop)
ros/sim logs         # follow the logs (Ctrl+C to stop following)
ros/sim shell        # a shell inside the container with ROS already sourced
ros/sim down         # stop everything
```

Open Foxglove Studio, choose *Open connection*, then *Foxglove WebSocket* `ws://localhost:8765`.

### Linux

`ros/sim` detects Linux and uses **host networking** (`ros/docker/compose.linux.yaml`). The endpoint, Foxglove
and MQTT listen on the host's own ports, and ROS nodes you run natively on the host can talk to the container
(set `ROS_LOCALHOST_ONLY=1` on the host as well, see [Troubleshooting](#7-troubleshooting)).

### macOS / Windows (Docker Desktop)

`ros/sim` detects Docker Desktop and **publishes ports** instead (`ros/docker/compose.desktop.yaml`):
10000/tcp (endpoint), 8765/tcp (Foxglove), 1883/tcp (MQTT). The Unity player runs natively on the Mac and
connects to `127.0.0.1:10000` as on Linux.

- RTP video (UDP 5000-5002) is **sent from** the container to the host (`host.docker.internal`). Outgoing UDP
  needs no published port. Publishing 5000-5002 would take those ports away from the receiver on the host
  (the base-station backend), so they are deliberately not published.
- DDS (native ROS 2 on the Mac talking to the container) does not work through Docker Desktop. Use Foxglove,
  or run your ROS nodes inside the container (`ros/sim shell`).
- Docker Desktop settings: give it at least 4 CPUs and 8 GB RAM. Nothing else needs changing.
- Windows: run `ros/sim` from WSL2 (Ubuntu) or Git Bash. The script detects Docker Desktop in both.

Force a mode with `SIM_NET=linux` or `SIM_NET=desktop` (environment variable or `ros/.env`).

### Settings (`ros/.env`)

Copy `ros/.env.example` to `ros/.env`. `ros/sim` passes it to docker compose.

| Variable | Default | Meaning |
|---|---|---|
| `ROS_DOMAIN_ID` | 0 | DDS domain. |
| `ROS_LOCALHOST_ONLY` | 1 | DDS stays on this machine. Set 0 to talk to other machines on the LAN (Linux). |
| `SIM_LAUNCH_ARGS` | empty | Extra launch args, the same as `ros/sim up name:=value ...`. |
| `ROVER_2025_DIR` | unset | Optional checkout used only by `ros/sim up --team-drive`. |
| `CAMERA_RTP_HOST` | 127.0.0.1 (Linux), host.docker.internal (Desktop) | Where `sim_camera_server` sends RTP. |
| `SIM_NET` | auto | `linux` or `desktop`. |

---

## 2. Architecture

```
 Unity player (native)                         Docker: rover-sim (compose project)
 ┌──────────────────────────┐   TCP 10000   ┌────────────────────────────────────────────────────────┐
 │ ROS-TCP-Connector (McGill)│◄────────────►│ ros  (rover-sim-ros:humble)                            │
 │  /clock, sensors, truth,  │              │  ros_tcp_endpoint  (McGill fork, pinned commit)        │
 │  referee, /sim/esc/rpm_cmd│              │  robot_state_publisher  (rover.urdf -> /tf, /tf_static)│
 └──────────────────────────┘              │  foxglove_bridge :8765                                 │
                                            │  [ground_truth_localization]   localization:=ground_truth
                                            │  [sim_camera_server] -> RTP UDP 5000-5002  camera_rtp:=true
                                            ├────────────────────────────────────────────────────────┤
                                            │ mqtt  (eclipse-mosquitto 2.0.18) :1883, anonymous, dev only
                                            ├────────────────────────────────────────────────────────┤
                                            │ team-drive  (profile, same image)                       │
                                            │  fake_esc: pty /tmp/ttyFAKECAN speaking slcan           │
                                            │  team's drive_control_MQTT.py (unmodified, read-only)   │
                                            └────────────────────────────────────────────────────────┘
```

- The workspace `ros/src` is bind-mounted into `/ws/src`. Build output lives in Docker volumes
  (`rover-sim_ws_build`, `_ws_install`, `_ws_log`), so no root-owned files appear in your checkout.
  Python packages use `--symlink-install`: editing a `.py` file takes effect on the next node start, with no rebuild.
- `ros/sim up` rebuilds the workspace (a few seconds) and then runs `ros2 launch rover_sim_bringup sim.launch.py`.
- Every node runs with `use_sim_time:=true`.

### Files

```
ros/
  sim                          the student entry point (bash; also works with macOS bash 3.2)
  .env.example
  docker/
    Dockerfile                 FROM ros:humble-ros-base, multi-arch (amd64 + arm64)
    compose.yaml               services ros, mqtt, team-drive (profile)
    compose.linux.yaml         host networking
    compose.desktop.yaml       published ports (macOS / Windows)
    entrypoint.sh, run_bringup.sh, run_team_drive.sh, team_drive_launcher.py
    mosquitto/mosquitto.conf   anonymous on 1883 (dev sim only)
  src/
    rover_sim_description/     urdf/rover.urdf.xacro, urdf/rover.urdf, test/
    rover_sim_bringup/         launch/sim.launch.py
    rover_sim_tools/           helper nodes + CLIs, test/
    rover_arm_control/         arm_action_server node (FollowJointTrajectory, GripperCommand -> /arm/joint_cmd), test/
    rover_drive_control/       drive_controller node (/cmd_vel -> /drive/wheel_cmd, /drive/odom), kinematics.py, config/drive.yaml, test/
```

---

## 3. The `ros/sim` script

| Command | What it does |
|---|---|
| `ros/sim build [--no-cache]` | Build the image, then `colcon build` the workspace. |
| `ros/sim up [name:=value ...] [--team-drive]` | Start (detached). Launch args are passed to `sim.launch.py`. Checks first that ports 10000, 8765 and 1883 are free, and waits until the endpoint listens. |
| `ros/sim down` | Stop and remove the containers (volumes are kept). |
| `ros/sim shell` | Interactive bash in the `ros` container, ROS + workspace sourced. Also accepts piped commands. |
| `ros/sim check [args]` | Runs `sim_check` (see below), e.g. `ros/sim check --drive`. |
| `ros/sim logs [service]` | Follow logs of `ros`, `mqtt`, `team-drive`. |
| `ros/sim teleop` | `teleop_twist_keyboard` on `/cmd_vel` (needs a terminal). |
| `ros/sim test` | `colcon test` + results (unit tests, no Unity needed). |
| `ros/sim urdf` | Regenerate `rover.urdf` from the xacro (runs as your user) and run `check_urdf`. |
| `ros/sim status` | Containers and network mode. |

Without the wrapper (Linux), run from the simulator repository root:

```bash
export ROVER_SIM_UNITY_DIR="$PWD"
env_file=ros/.env.example
[ ! -f ros/.env ] || env_file=ros/.env
docker compose --env-file "$env_file" \
  -f ros/docker/compose.yaml \
  -f ros/docker/compose.linux.yaml up -d
```

---

## 4. Launch file: `rover_sim_bringup/sim.launch.py`

```bash
ros2 launch rover_sim_bringup sim.launch.py --show-args
ros/sim up localization:=ground_truth camera_rtp:=true rtp_host:=192.168.1.50
```

| Arg | Default | Meaning |
|---|---|---|
| `localization` | `none` | `none`: your EKF/navsat provides `map -> odom`. `ground_truth`: start `ground_truth_localization`. Anything else is an error. |
| `foxglove` | `true` | Start `foxglove_bridge`. |
| `foxglove_port` | `8765` | Foxglove websocket port (Linux only; on Docker Desktop the published port is fixed). |
| `endpoint_port` | `10000` | ROS-TCP-Endpoint port. Unity must use the same one (`-ros-port`). |
| `endpoint_ip` | `0.0.0.0` | Endpoint bind address. |
| `tcp_client_timeout` | `10.0` | Seconds without data from Unity before the endpoint drops the connection (0 = never). |
| `use_sim_time` | `true` | Leave it on for the sim. |
| `model` | share/rover_sim_description/urdf/rover.urdf | URDF or `.xacro` for `robot_state_publisher`. |
| `camera_rtp` | `false` | Start `sim_camera_server` (3 x H.264 encode, costs CPU). |
| `rtp_host` | `$CAMERA_RTP_HOST` or 127.0.0.1 | RTP destination (base-station IP). |
| `fake_esc` | `false` | Start `fake_esc` in the `ros` container (to run drive code by hand with `ros/sim shell`). |
| `fake_esc_port` | `/tmp/ttyFAKECAN` | pty symlink created by `fake_esc`. |
| `drive_controller` | `true` | Start `rover_drive_control/drive_controller` (`/cmd_vel` -> `/drive/wheel_cmd`, `/drive/odom`). `false`: the sim does the `/cmd_vel` kinematics itself. |
| `drive_params` | share/rover_drive_control/config/drive.yaml | Controller parameters (geometry, limits, ramps). |
| `drive_publish_tf` | `false` | The controller also publishes `odom -> base_link`. Turn the sim's `tf.publish_odom` off first, or two nodes publish the same transform. |
| `arm_actions` | `true` | Start `rover_arm_control/arm_action_server` (FollowJointTrajectory + GripperCommand actions). |

## 4b. Drive controller (`rover_drive_control`)

The kinematics live on the ROS side, like on the real rover; the sim plays the motors and encoders. The package has no sim code in it and can move to the rover repository as is: on the rover, a hardware driver would take `/drive/wheel_cmd` and publish `/joint_states` instead of Unity.

```
/cmd_vel, /drive/steering_mode --> drive_controller --> /drive/wheel_cmd [4 wheel rad/s, 4 steer rad] --> sim (motors)
                                         ^                                                               |
                                         +------------------- /joint_states (encoders, steering) <-------+
                                         \--> /drive/odom (+ TF with drive_publish_tf:=true)
```

- `rover_drive_control/kinematics.py`: inverse kinematics (skid; 4WS solves vx, vy, wz per wheel, folds angles into +/-90 degrees by reversing the wheel), forward kinematics (least squares over the 4 wheels), odometry integration. Pure Python, unit tested (`ros/sim test`).
- `drive_controller` node: clamps the twist (`max_linear_speed` 1.2 m/s, `max_lateral_speed` 0.8 m/s, `max_angular_speed` 1.5 rad/s), ramps it (`linear_accel` 1.5 m/s^2, `angular_accel` 3 rad/s^2), scales all wheels together if one would pass `max_wheel_speed` (keeps the curvature), and slows a wheel whose steering is still more than 10 degrees from its target (cos of the error, at least 35%). `/cmd_vel` silent for 0.5 s: ramps to zero, sends zeros for 0.5 s, then stops publishing so other sources (the team's CAN drive code, test tools) can drive.
- Odometry is computed from encoder position changes, not the reported joint velocities. Skid turns slip a lot on this wheelbase, so the yaw-rate covariance is loose in skid mode; use the IMU for heading.
- The controller republishes its mode on `/drive/steering_mode_state` at 1 Hz. The sim treats it as a heartbeat: while it arrives, the sim leaves `/cmd_vel` to the controller and the panel's steering buttons (and `T`) are sent to the controller. The panel shows "(ROS controller)" next to the mode and `/sim/status` has `drive_controller: true`.
- Limits are placeholders until the real motor, gearbox and battery numbers are known (see the open questions).

Checked headless on `flat_primitives` (truth vs `/drive/odom`): skid 0.5 m/s x 3 s 1.66 m vs 1.67 m, yaw 0.0 vs 0.0 degrees; 4WS crab 1.22 m left vs 1.23 m; 4WS arc 66.3 vs 68.5 degrees; 4WS point turn 93.1 vs 93.0 degrees; skid point turn 31.0 vs 77.6 degrees (skid slip, expected).

---

## 4c. Arm actions (`rover_arm_control`)

The standard interfaces an arm planner talks to, under the names a MoveIt config uses by default:

| Action | Type | What it does |
|---|---|---|
| `/arm_controller/follow_joint_trajectory` | control_msgs/action/FollowJointTrajectory | Joints `arm_waist_joint`, `arm_shoulder_joint`, `arm_elbow_joint`, `arm_wrist_pitch_joint`, `arm_wrist_roll_joint` (any subset, any order; `arm_gripper_joint` too, in metres). Samples the trajectory at 50 Hz onto `/arm/joint_cmd` (cubic between points with velocities, linear otherwise; starts from the current position if the first point is not at t=0). A new goal replaces the running one. Succeeds when every joint is within the goal tolerance (default 0.05 rad), aborts with `GOAL_TOLERANCE_VIOLATED` 3 s after the end otherwise. Unknown joints are rejected. |
| `/gripper_controller/gripper_cmd` | control_msgs/action/GripperCommand | `position` = opening of each jaw in metres (0 = closed, 0.045 = open, placeholder stroke). Succeeds when the jaws get there, or with `stalled: true` when they stop on an object. `max_effort` is ignored for now. |

The sim limits arm joints to 1 rad/s and the jaws to 50 mm/s, so trajectories faster than that finish late (within the 3 s settle time for normal moves). `rover_arm_control/trajectory.py` has the sampling maths and its unit tests.

Checked headless: a 2-point 5-joint trajectory ends at (0.966, 0.601, 0.421, -0.265, 0.466) for (1.0, 0.6, 0.4, -0.3, 0.5); a reordered subset (elbow, waist) and a return to stow succeed; an unknown joint is rejected; gripper 45 mm / 10 mm / 0 reach 43.2 / 11.7 / 1.7 mm.

There is no MoveIt config yet: the team's `sim/launch/rover_arm_moveit2.launch.py` is still a template, and which arm code runs on the rover is an open question. With a MoveIt config for this URDF, these two actions are all it needs.

## 5. Nodes and tools (`rover_sim_tools`)

All of them: `ros2 run rover_sim_tools <name> --help` (CLIs), or parameters with `--ros-args -p name:=value` (nodes).

### ground_truth_localization (node)

Publishes the TF **`map -> odom`** so that `map -> base_link` equals the true pose from `/sim/ground_truth/odom`:
`map->odom = (map->base_link truth) * inverse(odom->base_link)`. `odom->base_link` comes from `/odom/wheels`
(nearest stamp, within `max_stamp_diff`) or from TF. Autonomy devs can start on navigation before localization works.
Sim only: the rover has no ground truth.

| Param | Default |
|---|---|
| `odom_source` | `topic` (`/odom/wheels`) or `tf` |
| `odom_topic`, `ground_truth_topic` | `/odom/wheels`, `/sim/ground_truth/odom` |
| `map_frame`, `odom_frame`, `base_frame` | `map`, `odom`, `base_link` |
| `max_stamp_diff` | 0.1 s |
| `transform_time_offset` | 0.0 s (like robot_localization) |

Start it with `ros/sim up localization:=ground_truth`. Warns every 10 s while it has no input.

### fake_esc (node)

Emulates a **CANable slcan adapter plus the drive ESCs** on a pseudo-terminal, so the team's drive code runs
unmodified against the sim. It creates a pty (`os.openpty`, raw mode) and the symlink `/tmp/ttyFAKECAN`.

What the team code does (python-can 4.x `slcan`, `driveCANCommunication.py`), and what fake_esc answers:

| Host sends | Meaning | fake_esc |
|---|---|---|
| (open port, 2 s sleep) `C\r` `S6\r` `O\r` | close, 500 kbit/s, open | `\r` each (CR ack), tracks open/bitrate |
| `t020 8 <4 x int16 LE>` | RUN, multi, drive, SPEED: `[RF, LF, LB, RB]` RPM | `\r`, publishes the speeds |
| `t000 4 ...` | RUN, multi, STOP | all zero |
| `t11N 4 <f32>` | RUN, single, ACK_FAULTS, node N | logged |
| `t12N 4 <f32>` / `t10N 4 ...` | RUN, single, SPEED / STOP for one motor | updates that wheel |
| `t1BN 4 <f32>` | RUN, single, steer, POSITION (`run_steer_motor_position`) | `/sim/esc/steer_cmd` |
| `t3sN 4 ...` (READ, spec s) | READ speed/position/voltage/current/faults/state/temp/ping | ESC reply frame with bit 10 (sender) set, float32 value |
| `V`, `v`, `N`, `F`, `Z`, `M`, `m`... | version, serial, status, filters | plausible answers |
| anything malformed, or a frame while closed | | `BEL` (0x07), like the adapter |

CAN ID layout (11 bit): bit10 sender, bit9 action (RUN/READ), bit8 single, bit7 steer, bits6-4 spec, bits3-0 node
(0 RF, 1 LF, 2 LB, 3 RB drive; 4 RF, 5 RB, 6 LB, 7 LF steer).

Published:

| Topic | Type | Content |
|---|---|---|
| `/sim/esc/rpm_cmd` | std_msgs/Float32MultiArray | `[RF, LF, LB, RB]` motor RPM, **sign-corrected**: `rpm_cmd[i] = sign_map[i] * frame[i]`, so + = the team code's "forward". Unity applies `gear_ratio`. |
| `/sim/esc/rpm_raw` | std_msgs/Float32MultiArray | `[RF, LF, LB, RB]` exactly as on the bus. |
| `/sim/esc/steer_cmd` | std_msgs/Float32MultiArray | `[RF, RB, LB, LF]` last steer POSITION values, raw. |

READ replies: speed from `/joint_states` wheel velocity (rad/s to RPM, times `gear_ratio`, sign map applied back),
voltage `bus_voltage`, current 0.5 A + 0.002 A/RPM, faults 0, state 0, temperature 30 C, ping 1.

| Param | Default |
|---|---|
| `port` | `/tmp/ttyFAKECAN` |
| `sign_map` | `[1, 1, -1, -1]` (`drive_control_MQTT.py broadcast_speeds`). `drive_control_node_V2.py` would need `[-1, 1, -1, -1]`. |
| `gear_ratio` | 1.0 |
| `bus_voltage` | 24.0 |
| `tx_ack` | `cr` (`z` = Lawicel `z\r`) |
| `log_frames` | false |

Tests: `rover_sim_tools/test/test_slcan.py` feeds the exact frames the team code builds (formulas copied from
`driveCANCommunication.py`), runs python-can's real `slcan` driver over a pty, and, with
`TEAM_DRIVE_SCRIPTS=/path/to/rover-2025/drive/scripts`, runs the team's own `DriveInterface` against it.

### team-drive profile (the team's unmodified drive script)

```bash
ROVER_2025_DIR=~/rover-2025 ros/sim up --team-drive
ros/sim shell
  ros2 run rover_sim_tools mqtt_gamepad_cli tank 0.5 0.5 --duration 3     # both sticks half forward
  ros2 topic echo /sim/esc/rpm_cmd                                         # -> [400, 400, 400, 400]
```

- Only `rover-2025/drive/scripts` and `rover-2025/utils` are mounted, read-only. The UI and npm code are never
  mounted or run (the repo history contains malware in `teleop/robot-controller-ui/postcss.config.mjs`).
- The script hard-codes `BROKER = "192.168.1.175"` and finds the CANable via `udevadm`.
  `docker/team_drive_launcher.py` imports the unmodified module and replaces those two module-level names
  (`BROKER` becomes `$MQTT_HOST`, `get_ACM_port()` returns the pty). No team file is changed.
- The base-station UI can also publish to this broker (`<sim machine IP>:1883`) instead of `mqtt_gamepad_cli`.

### sim_camera_server (node)

Subscribes `/webcam_{0,1,2}/image_raw/compressed` (JPEG) and sends H.264 RTP to `host:5000+N`, using the
same settings as `teleop/services/camera/jetson_server.py`:

```
appsrc (image/jpeg, 20 fps) ! jpegdec ! videoconvert ! video/x-raw,format=NV12
  ! x264enc tune=zerolatency bitrate=512 ! [h264parse] ! rtph264pay config-interval=1 pt=96
  ! udpsink host=<host> port=5000+N
```

Frames are limited to `fps` in sim time. If GStreamer or a plugin is missing, the node logs what to install and
keeps running without streaming. A pipeline error (for example a corrupt JPEG) restarts that stream after 2 s.
`h264parse` is used only if `gstreamer1.0-plugins-bad` is installed (it is not in the image, to keep it small;
`rtph264pay` does not need it).

| Param | Default | |
|---|---|---|
| `host` | `$CAMERA_RTP_HOST` or 127.0.0.1 | base-station IP (rover default was 192.168.1.50) |
| `base_port`, `cameras` | 5000, `[0, 1, 2]` | |
| `fps`, `bitrate`, `tune`, `payload_type`, `config_interval` | 20, 512 kbps, zerolatency, 96, 1 | as on the rover |
| `speed_preset`, `key_int_max` | x264 defaults | as on the rover. `key_int_max:=40` gives an IDR every 2 s (late viewers see video sooner). |
| `width`, `height` | 0 = keep sim size | |
| `topic_format` | `/webcam_{n}/image_raw/compressed` | |

Receive on the host to check: `gst-launch-1.0 udpsrc port=5000 caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" ! rtph264depay ! avdec_h264 ! autovideosink`.

### sim_check (CLI, CI-friendly)

```bash
ros/sim check                         # or: ros2 run rover_sim_tools sim_check
ros/sim check --drive                 # also drives 0.5 m/s for 4 s
ros/sim check --no-cameras            # Unity started with -physics-only
ros/sim check --json report.json --strict
```

1. Waits for `/clock` (`--clock-timeout`, default 20 s). None: exit code **2** with a hint.
2. Subscribes to every sim->ROS topic of INTERFACES.md (QoS adapted to each publisher, so latched topics work),
   then measures for `--duration` **sim** seconds (default 5).
3. Per topic: present, message type, `frame_id` / `child_frame_id`, rate within +-30% (header stamps, first
   message ignored), stamp vs `/clock`, and sanity:
   NavSatFix (and `roverGPSData`) within 0.02 deg of the datum in `/sim/scenario/info`, quaternions normalized,
   IMU gravity ~9.81 and covariances filled, depth images `16UC1`, colour `rgb8`, `step * height == len(data)`,
   CameraInfo K valid, JPEG markers, all wheel joints in `/joint_states`, valid JSON.
   Optional topics (`/imu/mag`, `/gps/heading`, point cloud) are SKIP when absent.
4. TF: `base_link -> camera_color_optical_frame`, `base_link -> fl_wheel_link`, `odom -> base_link`.
5. `--drive`: publishes `/cmd_vel` 0.5 m/s for 4 sim s, stops, then checks that the true motion
   (`/sim/ground_truth/odom`, in the start body frame) is 2.0 m +-30% forward with little sideways motion,
   and that `/odom/wheels` agrees with the truth within 20% (`--speed`, `--drive-time`, `--drive-tol`, `--odom-tol`).

Prints a PASS/WARN/FAIL/SKIP table. Exit code 0 = no FAIL (with `--strict`, no WARN either), 1 = failures.

### referee_cli (CLI)

```bash
ros2 run rover_sim_tools referee_cli begin drive_forward 3      # {"op":"begin","cmd":"drive_forward","arg":3}
ros2 run rover_sim_tools referee_cli end                        # {"op":"end"}, then prints /sim/referee/result
ros2 run rover_sim_tools referee_cli watch --state              # print results (and live state) as they come
ros2 run rover_sim_tools referee_cli raw '{"op":"begin","cmd":"face_bearing","arg":90}'
```

The argument is parsed as an int, a float or JSON, otherwise kept as a string. A result with a boolean
`pass`/`passed`/`success`/`ok` field is shown as PASS/FAIL. Warns if nobody (Unity) subscribes to the mark topic.

### primitive_demo (CLI, reference for the autonomy team)

```bash
ros2 run rover_sim_tools primitive_demo drive_forward 3
ros2 run rover_sim_tools primitive_demo face_bearing 90
ros2 run rover_sim_tools primitive_demo drive_forward 1 face_bearing 0 drive_forward 5
```

- `drive_forward N`: P-controller on the distance travelled in `/odom/wheels`, holding the start heading.
  Encoder odometry overestimates distance when wheels slip, which is the point: the referee measures the truth.
- `face_bearing X`: turns in place to compass bearing X (degrees clockwise from true north). Heading comes from
  `/gps/heading` when it is publishing (dual antenna), else `/imu/data`, which must be in **ENU orientation mode**
  (`imu.orientation_mode = enu`). ENU yaw = 90 deg - bearing.
- Each primitive is wrapped in `/sim/referee/mark` begin/end and the referee verdict is printed. Exit code 1 if
  the referee says fail. Gains and limits are flags (`--max-speed`, `--kp-turn`, ...).

### mqtt_gamepad_cli (CLI)

Publishes gamepad JSON on `rover/gamepad/drive` in the format of `human_control_interface/src/gamepad_input_mqtt_pub.py`
(all 22 keys, sticks up = +1, 10 Hz), to test the team-drive path without a controller.

```bash
ros2 run rover_sim_tools mqtt_gamepad_cli tank 0.5 0.5 --duration 3   # left/right stick y
ros2 run rover_sim_tools mqtt_gamepad_cli press triangle              # toggle tank / steer mode
ros2 run rover_sim_tools mqtt_gamepad_cli press square                # acknowledge faults
ros2 run rover_sim_tools mqtt_gamepad_cli hold x --duration 3         # steer mode: accelerate
ros2 run rover_sim_tools mqtt_gamepad_cli stop
```

`--host` defaults to `$MQTT_HOST` (set inside the container). Works with paho-mqtt 1.x and 2.x.

---

## 6. Robot description (`rover_sim_description`)

`ros/src/rover_sim_description/urdf/rover.urdf.xacro` defines the link tree, joints, sensor frames, and approximate
visual and collision geometry. The checked-in `rover.urdf` is generated from it. To update the generated file, run
`ros/sim urdf`; the package test checks that the generated file matches the source.

The public model uses primitive proxies and simulation estimates. It contains no rover or arm CAD files or derived
meshes, and it is not suitable for hardware calibration. Wheel, body, arm, mass, and inertia values are approximate.
Sensor and arm mounts are placeholders; update the properties near the top of the xacro when measured values are
available. The frame tree remains useful for ROS visualization and simulation integration.

The Unity prefab is built from the generated URDF with `Rover > Build Rover Prefab From URDF` in the Unity Editor.
Both Unity and `robot_state_publisher` therefore use the same link and joint names. The Unity simulation applies the
rocker differential coupling because a URDF tree cannot represent that closed loop.

---

## 7. Troubleshooting

| Symptom | Fix |
|---|---|
| `cannot start, ports busy: port 8765 ...` | Something else uses the port (another sim, another Foxglove bridge). `sudo ss -ltnp \| grep 8765` (macOS: `lsof -i :8765`). On Linux, `ros/sim up foxglove_port:=8766`. |
| Port 1883 busy | A mosquitto service on the host: `sudo systemctl stop mosquitto` (or use that broker and skip ours). |
| Unity says it cannot connect | `ros/sim status` (is `rover-sim-ros` up?), `ros/sim logs ros` should show `Starting server on 0.0.0.0:10000`. On connect it logs `Connection from <ip>`. From another machine, open TCP 10000 in the firewall: `sudo ufw allow 10000/tcp`. macOS: allow incoming connections for Docker if asked. |
| `sim_check` exits 2, "no /clock" | Unity is not connected, or is paused. |
| Topics visible in the container but not on the host (Linux) | DDS settings must match: on the host, `export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0` (or set `ROS_LOCALHOST_ONLY=0` in `ros/.env` and on the host). |
| Another team's robot shows up in `ros2 topic list` | Different `ROS_DOMAIN_ID` in `ros/.env`, keep `ROS_LOCALHOST_ONLY=1`. |
| macOS: native ROS 2 cannot see the container | Expected (no DDS through Docker Desktop). Use Foxglove or `ros/sim shell`. |
| `ros2 topic echo` prints an xmlrpc `!rclpy.ok()` traceback | ros2 CLI daemon glitch: `ros2 daemon stop; ros2 daemon start`. |
| `--team-drive`: "bind source path does not exist" | `ROVER_2025_DIR` is wrong. It must contain `drive/scripts/drive_control_MQTT.py`. |
| No video on 5000-5002 | Start with `camera_rtp:=true`. Check `rtp_host` points at the receiver. A viewer that joins late waits for the next keyframe (x264 default up to 250 frames, ~12 s; set `key_int_max:=40`). |
| Changed the URDF but nothing changed | `ros/sim urdf`, then `ros/sim down && ros/sim up`. |
| `colcon build failed` on `ros/sim up` | The tail of the log is printed. Fix the package and run `ros/sim up` again. |

---

## 8. Proposed contract changes

These are deviations from INTERFACES.md v0.1. The ROS side implements the first column. Please fold them into INTERFACES.md.

1. **Webcam topic names are illegal in ROS 2.** `/webcam/0/image_raw/compressed` is rejected by rclpy and rcl
   ("topic name token must not start with a number"). The endpoint could not create the publisher either.
   Proposal: **`/webcam_{N}/image_raw/compressed`** and **`/webcam_{N}/camera_info`** (same as the `webcam_N_link` frames).
   `sim_check` and `sim_camera_server` use these. Unity must publish them.
2. **base_link definition.** INTERFACES.md and the URDF use the rover body reference frame. Its precise hardware
   location and height above ground remain approximate until measured.
3. **`/sim/esc/rpm_cmd` sign convention.** Defined as sign-corrected (`sign_map * frame`, + = the team code's
   forward), order `[RF, LF, LB, RB]`. The values as on the bus are added as `/sim/esc/rpm_raw`.
4. **New topic `/sim/esc/steer_cmd`** (Float32MultiArray `[RF, RB, LB, LF]`, raw POSITION values from steer CAN frames).
   Units are unclear (see the open questions).
5. **Extra joints in `/joint_states`.** For `robot_state_publisher` to place every link, Unity should also publish
   `left_diff_rod_joint` and `right_diff_rod_joint` (rod yaw relative to the bar). `arm_gripper_mirror_joint` is a
   `<mimic>` and is computed by robot_state_publisher.
6. **Gripper.** `/arm/joint_cmd` gives the gripper as 0 (open) to 1 (closed). The mapping to joint angle remains a
   simulation placeholder until the arm interface defines it.
7. **Docker Desktop: UDP 5000-5002 are not published.** RTP is outgoing, sent to `host.docker.internal`.
8. **DDS default `ROS_LOCALHOST_ONLY=1`.** It keeps the sim off shared networks and avoids FastDDS shared-memory
   problems between containers. Multi-machine use sets it to 0.
9. **Camera optical frames.** Colour and depth optical frames share the `camera_link` origin. INTERFACES.md
   already says aligned depth is rendered from the colour pose. A real D455 offset can be added later.

---

## 9. Findings and open questions for the team

- **Tank-mode sticks look crossed in `drive_control_MQTT.py`.** Verified in the sim: `mqtt_gamepad_cli tank 0.5 0.0`
  (left stick only) gives `rpm_cmd = [400, 0, 0, 400]`, that is RF and RB in the documented `[RF, LF, LB, RB]` order.
  Either the frame order labels are wrong or the left stick drives the right side. `drive_control_node_V2.py` maps them
  the other way. Ask elec which slot is which motor.
- **Sign flips differ between scripts.** MQTT script `[s0, s1, -s2, -s3]`, V2 node `[-s0, s1, -s2, -s3]`. `fake_esc`
  defaults to the MQTT one (CIRC 2026 code). The `sign_map` parameter covers the other.
- **The MQTT script sends zero RPM every 0.2 s** from its main loop, interleaved with gamepad commands (10 Hz). On the
  bus the motors see 0 between commands (seen in the sim: about half the frames are zeros). The real ESC's ramp probably
  hides this. Unity's motor model should ramp as well, otherwise the sim rover stutters.
- **Steering:** only `RF_STEER` gets a position command, and the value is `wheel_orientation_rot()` output in **radians**
  (pi/2 = straight), although the API says degrees.
- **Gear ratio** motor to wheel is still unknown (`gear_ratio` = 1.0 on both sides).
- **README says 3200 RPM max**, with the CSA limit on (gears 400/800 RPM), so 0.5 stick = 400 RPM.
- **Motors and ESCs are ideal in the sim.** Drive wheels are velocity servos (torque = damping x speed error, capped at
  20 Nm, position hold at zero command); steering motors are position servos (30 Nm, +/-90 degrees). No current limit,
  battery sag, ESC ramp or temperature; `fake_esc` reports a constant 24 V. Needed to model them: motor and ESC part
  numbers (or KV and stall torque), gearbox ratio, ESC acceleration/current limits, battery pack voltage and capacity.
- **Gripper stroke and grip force** are placeholders (45 mm per jaw, 60 N). Needed: real jaw travel and the actuator.
- **Arm joint limits and speeds** come from the team's arm URDF (+/-90 degrees, 10 Nm); the real hard stops may differ.
- **Which arm code runs at competition** (CAN gamepad node, `arm_autonomy.py`, or MoveIt)? The sim offers
  `/arm/joint_cmd` and the standard trajectory/gripper actions; a CAN-level arm path like `fake_esc` for drive is not
  built yet.
- **Sensor mounts** (D455 or not, IMU and heading source, webcam placement) are still placeholders; see section 6.

---

## 10. Verification (2026-11-29, Linux amd64, Docker 29.6.2)

| Check | Command | Result |
|---|---|---|
| Image build (amd64) | `ros/sim build` (Dockerfile in `ros/docker`) | OK. 3.91 GB on disk, 842 MB compressed. Endpoint at `4e53aa9659025c13b7062a4db50a293e2d61a9bb`. |
| arm64 | `docker buildx build --platform linux/arm64 ros/docker` | Resolves the arm64 base image, then stops at the first RUN because this host has no QEMU binfmt (expected). All 31 apt packages exist in the arm64 indexes (packages.ros.org jammy, ports.ubuntu.com jammy main/universe/multiverse/updates); python-can is a pure wheel. **A native arm64 build (a Mac) has not been run yet.** |
| Workspace | `ros/sim build` | 3 packages built. No root-owned files in `ros/`. |
| Unit tests | `ros/sim test` | 43 tests, 0 failures, 1 skip. The skip is the team-code test, which passes separately (2 passed) with `TEAM_DRIVE_SCRIPTS`. Includes a real GStreamer JPEG -> RTP test (PT 96 received). |
| Bringup | `ros/sim up foxglove_port:=8766` | `Starting server on 0.0.0.0:10000`, robot_state_publisher loads 34 links, foxglove on 8766. Port 8765 was busy on this machine (an unrelated container), and the pre-flight check reported it. |
| Static TF | `tf2_echo base_link camera_color_optical_frame` | (0.350, 0, 0.450), RPY (-105, 0, -90) deg. `gps_aux_link` (0.75, 0, 0.60). |
| Joint TF | fake `/clock` + `/joint_states` (fl steer 0.5 rad), `tf2_echo base_link fl_wheel_link` | (0.438, 0.363, -0.468), yaw 0.5. `webcam_1_optical_frame` and `arm_link_7` resolve. |
| sim_check | scratchpad fake sim publishing every contract topic, `sim_check --drive` | 27 PASS, 3 SKIP (optional), exit 0. Drive 1.70 m true / 1.79 m wheels (fake sim). Injected `32FC1` depth: FAIL, exit 1. No sim: exit 2. |
| ground_truth_localization | `localization:=ground_truth` + fake sim | TF map->base_link equals the truth (error 0.000000 m). map->odom = +0.5 m, cancelling the fake odometry offset. |
| sim_camera_server | `camera_rtp:=true`, 640x480 JPEGs on `/webcam_0/...` | 588 RTP packets, PT 96 on udp/5000. It recovered by itself after corrupt frames (3 restarts). |
| team-drive | `ROVER_2025_DIR=... ros/sim up --team-drive`, `mqtt_gamepad_cli tank 0.5 0.5` | Team script connects (MQTT rc=0, `CANStation up on /tmp/ttyFAKECAN`, 4 fault acks). `rpm_raw [400, 400, -400, -400]`, `rpm_cmd [400, 400, 400, 400]`. |

**Not verified yet:** anything with the real Unity player (bridge traffic, real rates, the referee), an actual
arm64/macOS run, Windows/WSL2, `ros/sim teleop` (needs a terminal), and Nav2/robot_localization configs
(they are installed but not configured here).
