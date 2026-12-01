#!/bin/bash
# `team-drive` profile: run fake_esc (slcan pty) + the team's UNMODIFIED drive_control_MQTT.py.
# The team checkout is mounted read-only at /opt/rover-2025 (only drive/scripts and utils).
set -e
TEAM_DIR=/opt/rover-2025
PTY=${FAKE_ESC_PORT:-/tmp/ttyFAKECAN}

if [ ! -f "${TEAM_DIR}/drive/scripts/drive_control_MQTT.py" ]; then
  echo "[team-drive] ERROR: ${TEAM_DIR}/drive/scripts/drive_control_MQTT.py not found." >&2
  echo "[team-drive] Set ROVER_2025_DIR to your rover-2025 checkout, e.g." >&2
  echo "[team-drive]   ROVER_2025_DIR=~/rover-2025 ros/sim up --team-drive" >&2
  exit 1
fi

# Wait for the ros service to have built the workspace (it shares the /ws volumes).
for _ in $(seq 1 120); do
  [ -f /ws/install/rover_sim_tools/share/rover_sim_tools/package.xml ] && break
  sleep 1
done
source /ws/install/setup.bash

ros2 run rover_sim_tools fake_esc --ros-args -p port:="${PTY}" -p use_sim_time:=true &
ESC_PID=$!
trap 'kill ${ESC_PID} 2>/dev/null' EXIT
for _ in $(seq 1 50); do [ -e "${PTY}" ] && break; sleep 0.2; done
if [ ! -e "${PTY}" ]; then echo "[team-drive] ERROR: fake_esc did not create ${PTY}" >&2; exit 1; fi

echo "[team-drive] starting the team's drive_control_MQTT.py (broker ${MQTT_HOST:-127.0.0.1}, CAN port ${PTY})"
python3 /opt/rover_sim/team_drive_launcher.py
