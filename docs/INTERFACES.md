# Rover Sim: Interface Contract (v0.3)

Everything in the sim (the Unity side, the ROS/Docker side, tests and docs) is built against this file. Change it first, then the code. v0.3 (2026-11-30) records what is implemented (new: `/sim/command`, `/sim/status`, configurable topic names); items marked **not yet** are still planned.

## Conventions
- ROS 2 Humble. Bridge: McGill ROS-TCP-Connector `v0.7.0-mcgill.3` (Unity, protocol ROS2) + ROS-TCP-Endpoint `main-ros2-optimized` (ROS), one TCP port, **10000**.
- REP-103 body frames (x forward, y left, z up), REP-105 world frames. `map` is ENU with its origin at the scenario **datum** (WGS84 lat/lon/alt). Terrain scenarios put the datum at the lidar tile centre.
- Unity is left-handed, y up: +X = east, +Z = true north, +Y = up. FLU to Unity is `(x, y, z) -> (-y, z, x)` (a reflection, so rotation signs flip; see `Rover.Core.Frames`).
- All stamps come from sim time. `/clock` is published from fixed-step physics time, starting at 0 on each launch. ROS nodes use `use_sim_time:=true`.
- Units are SI. Angles are radians on ROS topics. JSON uses degrees where a field says `_deg`.
- Wheel order on every Unity-side array: **FL, FR, BL, BR**. The team's CAN order `[RF, LF, LB, RB]` only appears on the `/sim/esc/*` topics.

## Frames
`map` → `odom` → `base_link` → { `imu_link`, `gps_link` (+ `gps_aux_link` for the dual-antenna secondary), `camera_link` → `camera_color_optical_frame`, `camera_depth_optical_frame`, `webcam_{0,1,2}_link` → `webcam_{N}_optical_frame`, rocker, differential rod, steering, wheel and arm links }

- `base_link` is the rover body reference frame used by the simulator. Body dimensions and its height above the ground are approximate. The URDF in `ros/src/rover_sim_description` is the source of truth for sensor frames; mount poses are placeholders until measured.
- Who publishes which TF:
  - `robot_state_publisher` (ROS side) publishes the URDF static frames and the joint frames from `/joint_states`.
  - The sim publishes `odom → base_link` on `/tf` from wheel odometry when `tf.publish_odom` is set (default true).
  - `map → odom` is never published by the sim. It comes from the autonomy stack (EKF/navsat) or from the `ground_truth_localization` helper (`localization:=ground_truth`).
- Joint signs follow the URDF: positive wheel velocity drives forward, positive steering turns left.

## Autonomy contract (ROS 2 topics)

| Topic | Type | Dir | Rate | Notes |
|---|---|---|---|---|
| `/clock` | rosgraph_msgs/Clock | sim→ | every physics step (cap 200 Hz) | |
| `/cmd_vel` | geometry_msgs/Twist | →controller | any | Body twist (`linear.x`, `linear.y`, `angular.z`). The ROS drive controller (`rover_drive_control`, see below) turns it into `/drive/wheel_cmd`. Without the controller (`drive_controller:=false`) the sim does the same kinematics itself. Timeout 0.5 s → stop and brake. Non-finite values are dropped. |
| `/drive/steering_mode` | std_msgs/String | →controller | any | `skid` (default) or `4ws`. `ackermann`, `point_turn_auto`, `crab`, `four_wheel_steer` are accepted as `4ws`, which solves the full twist (vx, vy, wz) per wheel with steering limits. The panel's steering buttons (and `T`) publish here while the controller runs. |
| `/drive/steering_mode_state` | std_msgs/String | controller→ | 1 Hz | Mode the controller is in. The sim uses it as the controller's heartbeat: while it arrives, the sim leaves `/cmd_vel` to the controller. |
| `/drive/wheel_cmd` | std_msgs/Float64MultiArray | →sim | 50 Hz from the controller | `[ω_FL, ω_FR, ω_BL, ω_BR (rad/s), δ_FL, δ_FR, δ_BL, δ_BR (rad)]`, the "hardware" interface: speeds and steering go to the motors as given in any steering mode. Wins over `/cmd_vel` and CAN while fresh (0.5 s); stale = brake. |
| `/drive/odom` | nav_msgs/Odometry | controller→ | with `/joint_states` | Wheel odometry computed by the controller from `/joint_states` (encoders + steering angles). TF only with `drive_publish_tf:=true`. |
| `/odom/wheels` | nav_msgs/Odometry | sim→ | 50 Hz | `odom→base_link`, integrated in the sim from the simulated encoders and steering angles (slip ⇒ drift). Twist covariance filled. Same maths as `/drive/odom`; kept so `odom→base_link` exists without the controller. |
| `/joint_states` | sensor_msgs/JointState | sim→ | 50 Hz | wheels, steering, rockers, differential + diff rods (`left_diff_rod_joint`, `right_diff_rod_joint`), arm. |
| `/imu/data` | sensor_msgs/Imu | sim→ | 100 Hz | `imu_link`. Noise from Allan params. `orientation_mode`: `relative` (start = identity yaw) or `enu` (true heading + noise). Covariances filled per axis. |
| `/imu/mag` | sensor_msgs/MagneticField | sim→ | 50 Hz | Optional, off by default. |
| `/gps/fix` | sensor_msgs/NavSatFix | sim→ | 10 Hz | `gps_link`. `gnss.mode`: `off`, `standalone`, `sbas`, `rtk_float`, `rtk_fixed`. Status and covariance follow the mode. Sky-mask raycasts near walls. `off` publishes nothing (GPS-denied tests). |
| `/gps/vel` | geometry_msgs/TwistWithCovarianceStamped | sim→ | 10 Hz | ENU velocity. |
| `/gps/heading` | sensor_msgs/Imu | sim→ | 10 Hz | **Only when `gnss.heading = dual_antenna`.** Orientation = ENU yaw from the antenna baseline. Only orientation covariance is valid (others -1). |
| `/camera/camera/color/image_raw` | sensor_msgs/Image (rgb8) | sim→ | 10 Hz | D455 colour. `/compressed` (jpeg) too. |
| `/camera/camera/color/camera_info` | sensor_msgs/CameraInfo | sim→ | with image | |
| `/camera/camera/depth/image_rect_raw` | sensor_msgs/Image (16UC1, mm) | sim→ | 10 Hz | D455 depth: stereo disparity noise, holes, min 0.4 m, max 6 m (configurable). |
| `/camera/camera/depth/camera_info` | sensor_msgs/CameraInfo | sim→ | with depth | |
| `/camera/camera/aligned_depth_to_color/image_raw` | sensor_msgs/Image (16UC1) | sim→ | 10 Hz | Colour intrinsics. |
| `/camera/camera/depth/color/points` | sensor_msgs/PointCloud2 | sim→ | 5 Hz | Off by default (bandwidth). |
| `/webcam_{0,1}/image_raw/compressed` | sensor_msgs/CompressedImage (jpeg) | sim→ | 10 Hz | Active by default: C920-like, 640×480. 0 = front, 1 = arm. Set `cameras.webcam_count` to 3 to add rear camera 2. (ROS 2 names cannot have a token starting with a digit, so not `/webcam/0`.) |
| `/webcam_{N}/camera_info` | sensor_msgs/CameraInfo | sim→ | with image | |
| `/arm/joint_cmd` | std_msgs/Float64MultiArray | →sim | any | `[waist, shoulder, elbow, wrist_pitch, wrist_roll (rad), gripper (0=open..1=closed)]` position targets, clamped to the joint limits and rate limited to 1 rad/s (gripper 50 mm/s). Joint states are in `/joint_states`: the gripper is two parallel jaws (`arm_gripper_joint`, `arm_gripper_mirror_joint`, prismatic, metres per jaw from closed, 0 to 0.045). The links collide with the rover body and with each other (the waist and shoulder sit in their mount and skip the chassis). Joint limits and gripper stroke are placeholders. |

Sensor cameras render on demand through a per-frame budget. Defaults are 10 Hz for the D455 and webcams, with the front and arm webcams active; the rear webcam can be enabled with `cameras.webcam_count: 3`. With exact rates enabled, the scheduler slows simulation time when rendering cannot keep up instead of dropping sensor frames. Turn off **Exact cam rates** in the SIM tab to prioritize real-time simulation and allow camera frames to be skipped. Change rates, camera count, resolution, and capture budget in `sim_config.json` or in the `SimConfig.CameraSection` defaults in `Assets/Rover/Scripts/Runtime/Core/SimConfig.cs`.

## Sim control and ground truth (test/dev only; never on the real rover)

| Topic | Type | Dir | Notes |
|---|---|---|---|
| `/sim/ground_truth/odom` | nav_msgs/Odometry | sim→ 50 Hz | `map → base_link` true pose and twist (ENU). |
| `/sim/ground_truth/fix` | sensor_msgs/NavSatFix | sim→ 10 Hz | Noise-free WGS84 of `gps_link`. |
| `/sim/scenario/info` | std_msgs/String (JSON) | sim→ latched, 1 Hz sim time | Scenario name, seed, datum, objects (name, type, ids, lat/lon, e/n), marker ids, tasks, referee tolerances, GNSS config, environment preset, steering mode. |
| `/sim/reset` | std_msgs/String | →sim | `""` reloads the current scenario. A name or path loads that scenario. JSON `{"scenario": "...", "seed": N}` (both optional). |
| `/sim/referee/mark` | std_msgs/String (JSON) | →sim | `{"op":"begin","cmd":"drive_forward","arg":3}`, `{"op":"end"}` (with `"answer"` for `read_markers`), `{"op":"reset"}`. Commands and pass rules: `docs/SCENARIOS.md`. |
| `/sim/referee/result` | std_msgs/String (JSON) | sim→ | One per operation: over-terrain distance, progress, yaw change (+ = CCW), start/final true bearing, final lat/lon, target distances, `pass`. |
| `/sim/referee/state` | std_msgs/String (JSON) | sim→ 2 Hz | Live odometer, yaw change, bearing, active command, autonomy timer. |
| `/sim/estop` | std_msgs/Bool | →sim | true = wheel outputs zeroed immediately and brakes on. Space or the E-STOP button toggles it in the sim window. |
| `/sim/esc/rpm_cmd` | std_msgs/Float32MultiArray | →sim | Motor RPM `[RF, LF, LB, RB]` with the team's sign flips undone, from `fake_esc`. Applied through `gear_ratio` (config, unknown, default 1.0). Only non-zero RPM takes the drive: the team script's idle zeros do not block `/cmd_vel`. |
| `/sim/esc/rpm_raw` | std_msgs/Float32MultiArray | fake_esc→ | Values exactly as on the bus (debug). |
| `/sim/esc/steer_cmd` | std_msgs/Float32MultiArray | →sim | Steer position commands `[RF, RB, LB, LF]` (degrees) from `fake_esc`. Applied in both modes, like a real steering motor (the team code sends only RF today). |
| `/sim/command` | std_msgs/String (JSON) | →sim | Control the sim from scripts and tests: `{"cmd": "...", ...}`. Commands below. |
| `/sim/command/result` | std_msgs/String (JSON) | sim→ | One reply per command: `{"ok": true/false, "cmd": "...", "msg": "..."}` (`status` adds `"status"`). |
| `/sim/status` | std_msgs/String (JSON) | sim→ 2 Hz wall time | Sim time, paused, time scale, scenario, seed, environment, steering, drive source, e-stop, GNSS mode/heading, sensors on/off, active faults, true pose (e, n, bearing), referee state. |

### `/sim/command`

| Command | Fields | Effect |
|---|---|---|
| `help`, `status` | | List commands / full state in the reply |
| `pause`, `resume`, `timescale` | `value` (0.125-8) | Freeze, run, speed up or slow down sim time |
| `reset`, `load` | `scenario`, `seed` (optional) | Reload the current scenario / load another. Both clear all faults and restore the scenario's GNSS setup |
| `environment` | `preset`: midday, golden_hour, overcast, wet, night | Light, sky and ground wetness |
| `steering` | `mode`: skid, 4ws | Steering mode |
| `estop` | `on`: true/false | Same as `/sim/estop` |
| `gnss` | `mode`, `heading` (either) | Receiver mode (off, standalone, sbas, rtk_float, rtk_fixed) and heading source (none, dual_antenna, course_over_ground) |
| `sensor` | `name`, `enabled` | Turn one sensor on/off: imu, gnss, odom, joint_states, d455, d455_points, webcam_0/1/2 |
| `teleport` | `e`, `n` (metres from the datum) or `lat`, `lon`; `bearing_deg` | Drop the rover there (on the ground); wheel odometry restarts |
| `arm`, `arm_stow` | `targets` [6] | Same targets as `/arm/joint_cmd` / stow pose |
| `fault` | `type: gnss_outage`, `seconds` | No GNSS messages for that long (0 ends it) |
| | `type: command_dropout`, `seconds` | Drive and arm commands from ROS and CAN are ignored (radio loss); the drive timeout then stops the rover |
| | `type: motor`, `wheel` (fl, fr, bl, br, all), `mode` | `stuck` (locked), `free` (no torque, rolls), `weak` (30% torque), `none` |
| | `type: grip`, `value` (0.05-2) | Tyre friction multiplier (0.3 is about wet clay) |
| | `type: payload`, `kg` (0-50) | Extra mass on the deck |
| | `type: clear` | Remove every fault |

```bash
ros2 topic pub --once /sim/command std_msgs/String "data: '{\"cmd\": \"fault\", \"type\": \"motor\", \"wheel\": \"fl\", \"mode\": \"stuck\"}'"
ros2 topic echo /sim/command/result
```

The TEST tab in the sim window does the same with buttons.

## Hardware contract (runs the team's CIRC 2026 code unchanged)

| Path | How |
|---|---|
| MQTT broker | `mosquitto` container on **1883**. The team's `drive_control_MQTT.py` subscribes to `rover/gamepad/drive` exactly as on the rover (`ros/sim up --team-drive` starts it). `mqtt_gamepad_cli` sends gamepad JSON from a terminal. |
| CAN to motors | `fake_esc` creates a pty that speaks **slcan** (CANable ASCII, 500 kbit/s). The drive script's serial port points at it. Decoded int16 RPM → `/sim/esc/rpm_cmd`. Feedback frames are synthesised from the sim wheel speeds. |
| Legacy GPS | `roverGPSData` std_msgs/Float32MultiArray `[sats, lat, lon, heading]` at 10 Hz (float32 quantisation kept on purpose; heading = NaN unless dual antenna). `gnss.publish_legacy`. |
| Cameras (RTP) | `sim_camera_server` subscribes to `/webcam_{N}/image_raw/compressed` and sends H.264 RTP to UDP **5000-5002** like `jetson_server.py`. Target: `127.0.0.1` on Linux, `host.docker.internal` on Docker Desktop (Mac/Windows); override with `CAMERA_RTP_HOST`. |

## Ports and networking
- 10000 TCP (ROS bridge), 8765 TCP (foxglove_bridge; `ros/sim up foxglove_port:=8766` if 8765 is taken, Linux only), 1883 TCP (MQTT), 5000-5002 UDP (RTP out).
- The containers use `ROS_LOCALHOST_ONLY=1` and Fast DDS so the sim never talks to a real rover on the same network. Linux uses host networking; Docker Desktop publishes the ports above.

## Configuration
- `sim_config.json`: path from `-config <path>`, else `<persistentDataPath>/sim_config.json`, else built-in defaults. Only overrides need to be stored.
- Edit it without running the sim: Editor menu `Rover > Sim Settings`, or the ROS tab in the sim window (topic names, bridge address). Changes to topic names apply at the next start.
- **Overlays (VIEW tab)** subscribe to `/gps/fix`, `/odometry/filtered` (nav_msgs/Odometry, `map` or `odom` frame), `/plan` (nav_msgs/Path) and `/goal_pose` (geometry_msgs/PoseStamped) to draw them in the 3D view; topic keys `localization_odom`, `nav_plan`, `nav_goal`. In the `odom` frame they are placed from where wheel odometry last restarted.
- **Every topic name is configurable** under `topics` (snake_case keys, e.g. `"topics": {"cmd_vel": "/rover/cmd_vel", "gps_fix": "/fix"}`). The names in this document are the defaults.
- CLI flags (player and Editor): `-ros-ip`, `-ros-port`, `-scenario <name|path>`, `-seed <int>`, `-steering <skid|4ws>`, `-gnss-mode <off|standalone|sbas|rtk_float|rtk_fixed>`, `-gnss-heading <none|dual_antenna>`, `-physics-only` (cameras off, works with `-batchmode -nographics`), `-timescale <x>`, `-quality <low|medium|high>`, `-max-fps <n>` (0 = uncapped, default 90), `-config <path>`.
- Scenario files: JSON in `StreamingAssets/Scenarios/`, schema in `docs/SCENARIOS.md`.

## Known model limits (read before tuning autonomy)
- **Skid-steer turning slips.** Wheelbase (0.88 m) is longer than track (0.72 m), so in skid mode the rover yaws at about 35-45% of what wheel odometry reports. The tire model (`WheelGroundContact`) is isotropic friction with a stiff tread spring, so a parked rover holds still on slopes and a spinning tire loses lateral grip; it is realistic in kind but not calibrated. Use IMU yaw or a heading source for turns, not wheel odometry. A 360° spin test on the real rover will calibrate it.
- Ground friction per surface: dry clay 0.75/0.85, gravel 0.6/0.7, sand 0.5/0.6, wet clay 0.25/0.3 (dynamic/static), times tire grip `rover.wheel_friction`.
- Motor limits, gear ratio, mass split and sensor mounts are estimates. See `docs/ASSETS.md` and `docs/SENSORS.md`.
