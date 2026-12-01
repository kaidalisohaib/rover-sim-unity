#!/bin/bash
# Default command of the `ros` service: build the mounted workspace (incremental, a few
# seconds) and start the sim bringup. Extra launch args come from SIM_LAUNCH_ARGS, e.g.
#   SIM_LAUNCH_ARGS="localization:=ground_truth" ros/sim up
set -e
cd "${SIM_WS:-/ws}"
echo "[sim] building workspace in ${SIM_WS:-/ws} ..."
if ! colcon build --symlink-install --event-handlers console_cohesion- >/tmp/colcon_build.log 2>&1; then
  echo "[sim] ERROR: colcon build failed. Last lines of the log:" >&2
  tail -n 40 /tmp/colcon_build.log >&2
  exit 1
fi
source install/setup.bash
echo "[sim] ros2 launch rover_sim_bringup sim.launch.py ${SIM_LAUNCH_ARGS}"
# shellcheck disable=SC2086
exec ros2 launch rover_sim_bringup sim.launch.py ${SIM_LAUNCH_ARGS}
