#!/bin/bash
# Rover sim container entrypoint. Sources ROS Humble, the ROS-TCP-Endpoint overlay and the
# sim workspace (/ws/install, built by `ros/sim build` or on `ros/sim up`).
# Works both as the ENTRYPOINT (exec "$@") and when sourced from ~/.bashrc.

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
source /opt/ros_tcp_ws/install/setup.bash
if [ -f "${SIM_WS:-/ws}/install/setup.bash" ]; then
  source "${SIM_WS:-/ws}/install/setup.bash"
fi
mkdir -p "${ROS_LOG_DIR:-/tmp/ros_logs}"

# Only exec when run as a program, not when sourced.
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  exec "$@"
fi
