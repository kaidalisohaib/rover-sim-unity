# Rover Sim (Unity + ROS 2)

A simulator of the McGill Robotics rover for CIRC, so the autonomy, planning, arm and software teams can test their code without the real hardware. Unity runs the physics, the Drumheller terrain (from real lidar), the sensors and the CIRC task props. ROS 2 Humble runs in Docker and talks to Unity over one TCP port.

![The sim on the CIRC compound terrain, with the control panel](docs/images/sim_panel.jpg)

## What is simulated

| Part | In the sim |
|---|---|
| Drive | Rocker suspension, 4 drive motors and 4 steering motors. Skid (tank) or 4-wheel steering. `/cmd_vel`, per-wheel commands, or the team's own CAN drive code through a fake CAN adapter. |
| Arm | 5 joints and the gripper, position targets on `/arm/joint_cmd`, or sliders in the sim window. |
| Sensors | GNSS (standalone to RTK, `/gps/fix` and the team's `roverGPSData`), IMU, wheel odometry, RealSense D455 colour and depth, two active webcams by default (front and arm); the rear camera is optional. |
| World | The CIRC compound (1 m lidar DEM) with rubble, plants and wheel ruts, a flat test field, day, golden hour, overcast, wet and night. |
| Tasks | ArUco towers, GNSS waypoints, marker rows, buttons, objects to place. A referee scores the CIRC primitives (drive N m, rotate, face a bearing, reach a waypoint...). |
| Tools | Ground truth, reset, e-stop, seeds for repeatable runs, a smoke test for every topic. Fault injection (GNSS outage, radio dropout, stuck or weak motors, low grip, payload) and teleport, from the window or from ROS (`/sim/command`). Every topic name is configurable. |

Sensor mounting positions, motor limits, the gear ratio and the arm limits are estimates until mech and elec measure them (see [Known limits](#known-limits)).

## Requirements

- **Operating system:** Unity Editor/player on Linux, macOS, or Windows. The ROS services run on Docker Engine on Linux or Docker Desktop on macOS/Windows (Windows users run `ros/sim` from WSL2 or Git Bash).
- **Git LFS:** required before cloning. The repository stores terrain heightmaps, textures, models, and other large binary assets with Git LFS; a normal Git clone without LFS leaves pointer text files in their place.
- **ROS side:** Docker Engine with the Compose v2 plugin, or current Docker Desktop. On macOS/Windows, allocate Docker at least 4 CPUs and 8 GB RAM. A native ROS 2 install is optional; ROS 2 Humble is inside the image.
- **Unity Editor (only to edit or build):** Unity Hub and exactly **6000.6.11f1**. Install the matching Standalone Build Support module for the platform you want to build. A prebuilt player runs without the Editor, but this source repository does not check in player binaries; builds are git-ignored under `Builds/`.
- **Network:** internet access is needed on first Unity import (pinned UPM packages come from Git) and first `ros/sim build` (Docker image and ROS dependencies). The host must allow TCP ports **10000** (Unity/ROS bridge), **8765** (Foxglove), and **1883** (MQTT). Optional RTP video uses outgoing UDP **5000–5002**.
- **Graphics:** a GPU/driver supported by Unity 6 and URP is required for the windowed player and sensor cameras. No minimum GPU has been validated. The performance section below gives the machine and settings used for the measured reference.

Install Git LFS using your OS package manager or [git-lfs.com](https://git-lfs.com/). Then clone the repository and download its large assets:

```bash
git lfs install                 # once per computer/account
git clone https://github.com/kaidalisohaib/rover-sim-unity.git
cd rover-sim-unity
git lfs pull                    # make sure terrain, models and textures are present
```

If you cloned before installing Git LFS, run `git lfs install` and `git lfs pull` from the repository root before opening Unity. The LFS rules are in `.gitattributes`.

## Quick start

### 1. ROS side (Docker)

The Compose project is included in this repository at `ros/docker`. You do not need the rover-2025 repository to
run the simulator. `ROVER_2025_DIR` is only needed for the optional team drive-control integration.

```bash
ros/sim build          # first time only, about 10 min
ros/sim up             # ROS bridge (10000), robot_state_publisher, Foxglove (8765), MQTT (1883)
```

Linux, macOS and Windows (WSL2) all work. Details and troubleshooting: [docs/ROS_SIDE.md](docs/ROS_SIDE.md).

### 2. Unity side

**Built player** (no Unity Editor install needed; build it first if `Builds/` is empty):

```bash
./Builds/Linux/RoverSim.x86_64                      # Linux
open Builds/macOS/RoverSim.app                      # macOS
Builds/Windows/RoverSim.exe                         # Windows
```

**Editor** (Unity 6000.6.11f1):

1. In Unity Hub, install **Unity 6000.6.11f1**. Add the matching Standalone Build Support module only if you plan to make a player build.
2. Choose **Add project from disk** and select the repository root folder, `rover-sim-unity/` (the folder containing `Assets/`, `Packages/`, and `ProjectSettings/`). Do not select the `Assets/` folder by itself.
3. Open the project with Unity 6000.6.11f1. Let the first package download and asset import finish; it needs internet access and can take several minutes.
4. In Unity's **Project** panel, open `Assets/Rover/Scenes/Sim.unity`, then press **Play**.

The full scene path from the repository root is `Assets/Rover/Scenes/Sim.unity`. The project root itself is `rover-sim-unity/`.

Both start on the competition terrain (`compound_demolition_2027`). They connect to `127.0.0.1:10000`; use `-ros-ip <ip>` when ROS runs on another machine.

The first open downloads two packages from git (internet needed): the McGill [ROS-TCP-Connector](https://github.com/mcgill-robotics/ROS-TCP-Connector) fork and [ros2-unity-sensors](https://github.com/kaidalisohaib/ros2-unity-sensors) (the sensor models), both pinned to a tag in `Packages/manifest.json`. To change the sensor models, clone ros2-unity-sensors into `Packages/com.ros2unity.sensors`: an embedded package there replaces the git one. Commit and tag it there, then bump the tag in the manifest.

On a fresh clone, if the scene or the rover prefab is missing, first confirm Git LFS completed (`git lfs pull`), then run these menus in order: `Rover > Build World Assets`, `Rover > Build Rover Prefab From URDF`, `Rover > Build Sim Scene`.

To build the player, open this project in Unity Hub, then use `Rover > Build > Linux / macOS / Windows Player`. See [Builds](#builds) for the command-line build.

### 3. Check that everything works

```bash
ros/sim check --drive      # every topic, rate, frame and TF, then a 2 m drive checked against ground truth
ros/sim teleop             # keyboard drive on /cmd_vel from ROS
```

Foxglove: open a connection to `ws://localhost:8765`.

## The sim window

![Drive tab while the rover turns in 4-wheel-steer mode](docs/images/drive_4ws.jpg)

**Top bar:** ROS link (green dot when connected), sim time, real-time factor, frame rate, scenario, pause and speed, reset, e-stop.

**Left tabs:**

| Tab | What you can do |
|---|---|
| SIM | Load a scenario and seed, reset, change light and weather, graphics quality, frame cap, camera timing, save your settings as the startup defaults. |
| DRIVE | Switch skid / 4-wheel steering, turn keyboard and gamepad driving on or off, set its speed, see who is driving (manual, ROS, CAN) and each wheel's speed, steering angle and torque. |
| ARM | Move each joint with a slider, stow, zero, open and close the gripper, look through the arm camera. Sliders and `/arm/joint_cmd` set the same targets. |
| SENSORS | Turn each sensor on or off, change the GNSS mode (off, standalone, SBAS, RTK) and heading source. |
| TEST | Inject faults: GNSS outage, command dropout (radio loss), a stuck, free-rolling or weak motor on any wheel, tyre grip, payload. Teleport the rover to E/N/bearing or back to spawn. Clear all faults. |
| ROS | Bridge IP and port with live reconnect, every topic name (saved for the next start), how to drive the sim from scripts with `/sim/command`. |
| VIEW | Viewer camera (chase, orbit, free, top) or look through any rover camera; overlays in the 3D view: true path, wheel odometry, GNSS fixes, your localization estimate (`/odometry/filtered`), your nav plan and goal (`/plan`, `/goal_pose`), camera frustums and link frames; show or hide the side panels; key list. The rover cameras never see the overlays. |

**Right panels:** telemetry (position, bearing, speed, tilt, drive source, GNSS, wheel odometry, referee result) and live thumbnails of active rover cameras. The camera panel starts collapsed because previews render sensor images even when ROS is disconnected; SHOW opens it. Click a thumbnail to look through that camera. HIDE folds a panel to its title bar; SHOW opens it again. Active sensors continue publishing to ROS while their preview panel is hidden.

## Performance and camera settings

The default profile is **Medium** render quality, 10 Hz camera capture, the D455 plus the front and arm webcams.
The rear webcam is off by default. In the SIM tab, choose Low / Medium / High render quality; it changes terrain
detail, grass draw range, shadow distance, and the desktop view's small-scatter draw distance (45 / 90 / 180 m).
Low uses a 257-sample render grid and lighter shading. Medium and High keep the original full-resolution Drumheller
terrain, including per-pixel rill, strata, tracks and procedural detail. The collider and simulation height queries
also keep the full source terrain resolution at every quality. Terrain patches and grass cells are frustum-culled.
The desktop viewer draws small scatter to 45 / 90 / 180 m at Low / Medium / High; 480p rover cameras use coarser
terrain LOD, simplified shading, and their own 16 m scatter limit. Turn off **Exact cam rates** to keep the
simulation clock near wall time when your GPU cannot sustain the requested camera rates.

For a persistent setup, copy `ros/.env.example` to `ros/.env` for Docker/network options. Simulator defaults live in
`Assets/Rover/Scripts/Runtime/Core/SimConfig.cs`; edit `cameras.webcam_count` (1–3), `d455_rate_hz`,
`webcam_rate_hz`, image dimensions, or `quality` in your saved `sim_config.json` to customize cameras and rendering.
The Unity window's **SAVE AS DEFAULTS** button stores the current quality, frame cap, and camera timing at the path
shown in the SIM tab. CLI options such as `-quality low` and `-max-fps 60` override saved values.

Clicking a button or dropdown never keeps the keyboard: W/A/S/D always drive unless you are typing in a text field (Enter, Escape or a click in the 3D view leaves the field).

### Keys

| Key | Action |
|---|---|
| W/S, A/D | drive, turn (Shift = faster). Gamepad sticks work too. |
| Q/E | strafe (4-wheel steering only) |
| Space | e-stop on / off |
| T | skid (tank) / 4-wheel steering |
| R / N | reset scenario / next scenario |
| P, `[` `]` | pause, slower, faster |
| C / V | camera mode / cycle the rover cameras |
| drag, wheel | orbit (chase and orbit cameras), zoom. Top camera: drag pans, wheel zooms from 3 m to 600 m |
| Free camera | right-drag looks, middle-drag pans, wheel and I/J/K/L/U/O move |
| Home | reset the camera view |
| H / F1 | hide the panels / key help |

### Steering modes

The sim starts in **skid** mode: the wheels stay straight and the rover turns by driving the left and right sides at different speeds. This is the tank drive the team used at CIRC 2026, so it is the default. Press T (or the DRIVE tab, or publish `4ws` on `/drive/steering_mode`) for **4-wheel steering**: A/D then point the wheels, Q/E crab sideways, and A/D alone turns on the spot. While a wheel swings to a new angle it slows down a little (to no less than 35% speed, only while it is more than 10° off) so the tyres do not scrub sideways; the wheels keep turning.

### Who drives

`/cmd_vel` goes through a ROS drive controller (`rover_drive_control`, started by `ros/sim up`): it does the skid/4WS kinematics, limits and ramps, sends per-wheel speeds and steering angles on `/drive/wheel_cmd`, and publishes wheel odometry on `/drive/odom`. The sim only plays the motors and encoders, as the real rover would. See [docs/ROS_SIDE.md](docs/ROS_SIDE.md#4b-drive-controller-rover_drive_control).

Holding a key or a gamepad stick overrides ROS, like a person grabbing the controller. Priority: e-stop, manual, `/drive/wheel_cmd`, CAN RPM from the team code (`/sim/esc/rpm_cmd`), `/cmd_vel`. The team's drive script streams zero RPM while its gamepad is idle; those zeros do not block `/cmd_vel`.

### The team's own drive code

The team's unmodified `drive_control_MQTT.py` can drive the sim through a fake CAN adapter:

```bash
ROVER_2025_DIR=~/rover-2025 ros/sim up --team-drive
ros/sim shell
ros2 run rover_sim_tools mqtt_gamepad_cli tank 0.5 0.5 --duration 3     # both sticks half forward
```

See [docs/ROS_SIDE.md](docs/ROS_SIDE.md) for the fake CAN adapter, the RTP camera server and the MQTT gamepad tool.

### Frame rate and real-time factor

The top bar shows the real frame rate and the **real-time factor** (sim seconds per wall-clock second). Camera rates are exact in simulation time by default. The default schedule (D455 at 10 Hz plus two webcams at 10 Hz) needs about 18 simulation frames per second; the SIM tab shows the current minimum. If the renderer falls below it, simulation time slows rather than dropping sensor frames. Turn off **Exact cam rates** to keep wall-clock time and allow camera frames to be skipped.

The window is capped at 90 fps by default (SIM tab or `-max-fps`); raise it only if the machine has spare CPU/GPU capacity and you need a faster viewer. For more throughput, choose **Low** render quality, turn off unused sensors, and keep the thumbnail panel collapsed. Collapsing previews avoids extra preview captures; active ROS sensors still publish at their configured rates.

Built-player measurements on this Linux workstation (AMD Ryzen 5 5500U with integrated Radeon graphics, Ubuntu 22.04, 1600×900, competition scene):

| Quality and sensors | FPS | Real-time factor | Median GPU time | Median triangles |
|---|---:|---:|---:|---:|
| Low with lite terrain shading, cameras off | 62.0 | 1.000× | 15.0 ms | 5.31 M |
| Medium full detail, cameras off | 28.4 | 1.000× | 33.7 ms | 6.37 M |
| Medium full detail, terrain hidden for profiling | 73.2 | 0.999× | 12.7 ms | 5.62 M |

Medium restores the original detailed Drumheller shading and full source terrain resolution. On this machine, full terrain detail costs about 21 ms of GPU time compared with the same run using `-hide-terrain`; this is why the restored appearance runs near 30 FPS. The hidden-terrain run keeps collision and height queries enabled. Low is the faster option at about 62 FPS and uses simplified terrain shading and a smaller render grid. Sensor cameras keep simplified shading at 10 Hz.

In the earlier lite-shading profiling run, scatter isolation at Medium measured 5.69 M triangles / 15.8 ms GPU for the full scene, 0.69 M / 8.4 ms with plants and rocks removed, 4.69 M / 14.5 ms with plants and grass only, and 1.26 M / 9.6 ms with rocks only. Plants and grass account for most scatter triangles, while the detailed terrain shader dominates GPU time in the restored Medium view.

These are reference measurements, not minimum hardware requirements; results depend on GPU, resolution, and sensor schedule. To reproduce them, build the player and start ROS with `ros/sim up`, then run `./Builds/Linux/RoverSim.x86_64 -perf-log /tmp/perf-cameras.json`. For a camera-free run without ROS traffic, use a config with `ros.connect_on_start: false` and `physics_only: true`, or pass `-physics-only` after disconnecting ROS. The log contains 240 frames of FPS, real-time factor, CPU/GPU frame time, triangles and draw calls. Use `-hide-terrain` to compare terrain rendering while keeping its collider and height queries active. For a faster run without reducing the desktop terrain appearance, turn off **Exact cam rates** or set `cameras.webcam_count` to `1` in the SIM tab's saved configuration; Low quality is the mode that intentionally simplifies terrain shading and geometry.

### Driving the sim from scripts and tests

Everything in the TEST and SIM tabs is also on `/sim/command` (JSON on std_msgs/String), with replies on `/sim/command/result` and the full state on `/sim/status` at 2 Hz:

```bash
ros2 topic pub --once /sim/command std_msgs/String "data: '{\"cmd\": \"fault\", \"type\": \"gnss_outage\", \"seconds\": 30}'"
ros2 topic pub --once /sim/command std_msgs/String "data: '{\"cmd\": \"teleport\", \"e\": 20, \"n\": -5, \"bearing_deg\": 90}'"
ros2 topic echo /sim/status
```

Command list: [docs/INTERFACES.md](docs/INTERFACES.md#simcommand).

### Settings without running the sim

Editor menu **Rover > Sim Settings** edits the settings file (ROS address, topic names, scenario, sensors, physics) while the sim is stopped. It is the same file that the SIM tab's SAVE AS DEFAULTS and the ROS tab's SAVE write, and that built players read. Command-line flags still win.

## Command line

| Flag | Effect |
|---|---|
| `-scenario <name or path>` | start scenario (default `compound_demolition_2027`) |
| `-seed <n>` | random seed for noise and props |
| `-steering skid\|4ws` | start steering mode |
| `-gnss-mode off\|standalone\|sbas\|rtk_float\|rtk_fixed`, `-gnss-heading none\|dual_antenna` | GNSS setup |
| `-ros-ip <ip>`, `-ros-port <port>` | where the ROS bridge is |
| `-timescale <x>`, `-quality low\|medium\|high`, `-max-fps <n>` | speed, graphics, frame cap (0 = uncapped) |
| `-config <sim_config.json>` | settings file (the SIM tab's SAVE AS DEFAULTS writes one) |
| `-physics-only` | disable camera rendering for a camera-free performance run |
| `-hide-terrain` | hide only the terrain render mesh for profiling; collider and height queries remain enabled |
| `-ui-shot <png> [-ui-tab SIM,DRIVE,...] [-ui-shot-delay s] [-quit-after-shot]` | screenshot of the window with its panels |
| `-perf-log <json>` | after 4 s, measure 240 frames: frame rate, real-time factor, main/render thread and GPU time, and main-thread time per engine step |

Headless, for CI or a server:

```bash
./RoverSim.x86_64 -batchmode -nographics -physics-only -scenario flat_primitives
```

## Scenarios

| Name | What |
|---|---|
| `compound_demolition_2027` | the CIRC compound terrain with the full 2027 task list (default) |
| `flat_primitives` | flat field for drive and turn tests, fastest to load |
| `night_light_trail` | night: headlights and a red lamp trail to follow |
| `gps_denied` | GNSS off: wheel odometry and IMU only |
| `rtk_dual_antenna` | RTK fix and dual-antenna heading on `/gps/heading` |

Write your own in `Assets/StreamingAssets/Scenarios/` (or next to a built player in `RoverSim_Data/StreamingAssets/Scenarios/`). Schema and referee protocol: [docs/SCENARIOS.md](docs/SCENARIOS.md).

Referee smoke test (drives with a ground-truth controller and prints PASS/FAIL per primitive):

```bash
ros/sim shell
ros2 run rover_sim_tools primitive_demo drive_forward 3 face_bearing 90 drive_forward 1 face_bearing 0
```

## Builds

Editor menu `Rover > Build > Linux / macOS / Windows Player`, or in batch mode:

```bash
Unity -batchmode -quit -projectPath . -executeMethod Rover.EditorTools.BuildScript.BuildLinux [-buildOutput <path>]
```

Output goes to `Builds/<platform>/`. A macOS build has to be made on a Mac with the macOS module installed.

## Docs

### License

This repository does not grant a general license to reuse its original project code. Third-party assets retain
their own terms; see [docs/ASSETS.md](docs/ASSETS.md). Public visibility permits GitHub users to view and fork the
repository through GitHub, but does not grant broader reuse rights.

### First-run troubleshooting

| Symptom | What to check |
|---|---|
| Terrain is flat, textures/models are missing, or files appear as tiny text | Close Unity, run `git lfs install` and `git lfs pull` from the repository root, then reopen the project. Check the LFS rules in `.gitattributes`. |
| Unity Hub will not recognize the project | Add the repository root (`rover-sim-unity/`), not `Assets/`; confirm `ProjectSettings/ProjectVersion.txt` requests Unity 6000.6.11f1. |
| `Sim.unity` or the rover prefab is missing | Finish Git LFS download first, then use `Rover > Build World Assets`, `Rover > Build Rover Prefab From URDF`, and `Rover > Build Sim Scene`, in that order. |
| Unity reports missing packages | Check internet access and open the project with the pinned Unity version so Package Manager can fetch the Git dependencies in `Packages/manifest.json`. Avoid deleting `Packages/` or `Packages/packages-lock.json` as a first fix. |
| ROS indicator stays disconnected | Start Docker, run `ros/sim up`, confirm Unity uses `127.0.0.1:10000`, then inspect `ros/sim status` and `ros/sim logs ros`. |
| `ros/sim up` reports a port is busy | Stop the other service using TCP 10000, 8765, or 1883, or follow the port override instructions in [docs/ROS_SIDE.md](docs/ROS_SIDE.md). |
| Sim is slow or real-time factor is below 1 | Collapse the camera preview panel, turn off unused sensors or **Exact cam rates**, use one webcam, and check the GPU driver's performance mode. Unity Editor is slower than a built player. |

Keep the Unity project open from its repository root and keep the `.meta` files under version control. When adding, moving, or renaming Unity assets, make the change in Unity where possible so its GUID references stay valid.

### Where to make changes

| Area | Location |
|---|---|
| Unity runtime, sensors, physics and UI | `Assets/Rover/Scripts/Runtime/` |
| Rover and world art | `Assets/Rover/Art/`, `Assets/Rover/Models/` |
| Scenario definitions and terrain data | `Assets/StreamingAssets/Scenarios/`, `Assets/StreamingAssets/Terrain/` |
| ROS packages and robot description | `ros/src/` |
| Docker image and compose networking | `ros/docker/` |
| Runtime defaults | `Assets/Rover/Scripts/Runtime/Core/SimConfig.cs` and saved `sim_config.json` |
| ROS topic and frame contract | `docs/INTERFACES.md` |

This repository contains everything needed to run and modify the Unity simulator and its ROS side. An authorized external drive-code checkout is only needed for the optional `ros/sim up --team-drive` integration.

| File | What |
|---|---|
| [docs/INTERFACES.md](docs/INTERFACES.md) | topics, frames and ports. Read this first if you write autonomy code. |
| [docs/ROS_SIDE.md](docs/ROS_SIDE.md) | Docker, bringup, fake CAN, camera server, MQTT tools, troubleshooting |
| [docs/SCENARIOS.md](docs/SCENARIOS.md) | scenario files, task objects, referee |
| [docs/SENSORS.md](docs/SENSORS.md) | sensor noise models and parameters |
| [docs/ASSETS.md](docs/ASSETS.md) | models, terrain, textures and their sources and licences |

## Known limits

- Sensor mounting positions are placeholders. The second GNSS antenna only exists for the optional dual-antenna mode; the real rover has one GNSS receiver on its pan-tilt board.
- Skid-steer turns slip a lot (the wheelbase is longer than the track), so the rover yaws at roughly 40% of what wheel odometry says. Use IMU yaw for turns. Not yet calibrated against the real rover.
- Motor limits, gear ratio and arm limits are estimates until mech and elec measure them.
- The team's CAN drive code sends only the right-front steering motor today, so 4-wheel steering from that path moves one wheel.
