# Unity simulation ROS environment

This Docker Compose project runs ROS 2 Humble with the TCP endpoint and bridge nodes needed by the Unity rover
simulator. The Unity app stays on the host and connects to port `10000`.

## Start

In this repository, copy `ros/.env.example` to `ros/.env` if you need to change the ROS domain or network mode.
The Unity sim, ROS packages and Docker setup are all in this checkout. Then run:

```bash
ros/sim build
ros/sim up
```

The Unity source is detected from this checkout and mounted read/write at `/ws/src` so `ros/sim urdf` can update
the generated description. The rover-2025 checkout is optional; set `ROVER_2025_DIR` only to use
`ros/sim up --team-drive`.

The wrapper selects `compose.linux.yaml` for Linux Docker Engine and `compose.desktop.yaml` for Docker Desktop.
Linux uses host networking. Docker Desktop publishes the ROS-TCP endpoint and Foxglove ports to localhost. It does
not use privileged mode or mount host devices.

Run `ros/sim help` for build, start, stop, shell, smoke-test, and log commands. Use
`ros/sim up --team-drive` to run the rover team's existing 2025 drive script against the simulator's fake CAN
adapter; the script and `utils/` are mounted read-only.

For the separate device-oriented rover Docker image, see the rover-2025 repository.

## Where to make changes

- `compose.yaml` defines the ROS, MQTT and optional `team-drive` services.
- `compose.linux.yaml` and `compose.desktop.yaml` hold only the network differences.
- `Dockerfile` pins and installs the ROS dependencies. Rebuild it with `ros/sim build` after changing it.
- `entrypoint.sh` sources ROS and the generated workspace; `run_bringup.sh` builds the workspace and starts it.
- ROS package source is in `ros/src`, mounted into the container at `/ws/src`.
- Network and ROS domain overrides are in `ros/.env`; the team drive profile additionally needs the external
  rover-2025 checkout via `ROVER_2025_DIR`.
