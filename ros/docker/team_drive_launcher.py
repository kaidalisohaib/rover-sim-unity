#!/usr/bin/env python3
"""Run the team's drive_control_MQTT.py without editing it.

The script hard-codes two things that only exist on the real rover:
  * BROKER = "192.168.1.175"           -> replaced by $MQTT_HOST (the sim's mosquitto)
  * get_ACM_port(Subsystem.DRIVE)       -> replaced by $FAKE_ESC_PORT (fake_esc's slcan pty)
Both are module-level names, so they are overridden after import. No file is modified.
"""
import os
import sys

TEAM_SCRIPTS = os.environ.get("TEAM_DRIVE_SCRIPTS", "/opt/rover-2025/drive/scripts")
sys.path.insert(0, TEAM_SCRIPTS)
sys.path.insert(0, os.path.dirname(os.path.dirname(TEAM_SCRIPTS)))  # for `utils.get_acm_port`

import drive_control_MQTT as team  # noqa: E402  (the unmodified team module)

team.BROKER = os.environ.get("MQTT_HOST", "127.0.0.1")
team.PORT = int(os.environ.get("MQTT_PORT", "1883"))
_port = os.environ.get("FAKE_ESC_PORT", "/tmp/ttyFAKECAN")
team.get_ACM_port = lambda subsystem=None: _port

print(f"[team-drive] drive_control_MQTT.py from {team.__file__}")
print(f"[team-drive] BROKER={team.BROKER}:{team.PORT}  CAN={_port}")
team.main()
