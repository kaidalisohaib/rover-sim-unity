"""mqtt_gamepad_cli: pretend to be the base-station gamepad (rover/gamepad/drive, team JSON format).

Tests the team-drive path (MQTT -> drive_control_MQTT.py -> fake_esc -> Unity) without a controller.
The JSON matches human_control_interface/src/gamepad_input_mqtt_pub.py (sticks: up = +1).

    ros2 run rover_sim_tools mqtt_gamepad_cli tank 0.5 0.5 --duration 3   # both sticks half forward
    ros2 run rover_sim_tools mqtt_gamepad_cli tank 0.5 -0.5 --duration 2  # spin (left fwd, right back)
    ros2 run rover_sim_tools mqtt_gamepad_cli press triangle              # toggle tank / steer mode
    ros2 run rover_sim_tools mqtt_gamepad_cli press square                # acknowledge motor faults
    ros2 run rover_sim_tools mqtt_gamepad_cli hold x --duration 3         # steer mode: accelerate
    ros2 run rover_sim_tools mqtt_gamepad_cli stop

drive_control_MQTT.py starts in tank mode: left stick y -> left wheels, right stick y -> right wheels.
Speed = stick * max gear speed (800 RPM with the CSA limit on). Messages go out at 10 Hz like the UI.
"""

import argparse
import json
import os
import socket
import sys
import time

TOPIC = "rover/gamepad/drive"
BUTTONS = ("x", "o", "triangle", "square", "l1", "r1", "l2", "r2", "select", "start", "home", "l3", "r3")


def neutral(ts=None):
    d = {"timestamp": time.time() if ts is None else ts}
    for b in BUTTONS:
        d[f"{b}_button"] = 0
    for a in ("l_stick_x", "l_stick_y", "l_stick_analog", "r_stick_x", "r_stick_y", "r_stick_analog",
              "d_pad_x", "d_pad_y"):
        d[a] = 0.0
    return d


def tank(left, right):
    d = neutral()
    d["l_stick_y"], d["r_stick_y"] = float(left), float(right)
    d["l_stick_analog"], d["r_stick_analog"] = abs(float(left)), abs(float(right))
    return d


def button(name):
    if name not in BUTTONS:
        raise ValueError(f"unknown button '{name}' (choose from {', '.join(BUTTONS)})")
    d = neutral()
    d[f"{name}_button"] = 1
    return d


def make_client(client_id):
    import paho.mqtt.client as mqtt

    try:  # paho-mqtt >= 2.0
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, client_id=client_id)
    except AttributeError:  # paho-mqtt 1.x (Ubuntu 22.04)
        return mqtt.Client(client_id=client_id)


def run(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="mqtt_gamepad_cli", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=os.environ.get("MQTT_HOST", "127.0.0.1"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("MQTT_PORT", "1883")))
    ap.add_argument("--rate", type=float, default=10.0, help="Hz (the team UI sends 10 Hz)")
    sub = ap.add_subparsers(dest="action", required=True)
    t = sub.add_parser("tank", help="left/right stick y in [-1, 1]")
    t.add_argument("left", type=float)
    t.add_argument("right", type=float)
    t.add_argument("--duration", type=float, default=2.0)
    p = sub.add_parser("press", help="one button press (one message pressed, one released)")
    p.add_argument("button")
    h = sub.add_parser("hold", help="hold a button for --duration")
    h.add_argument("button")
    h.add_argument("--duration", type=float, default=2.0)
    sub.add_parser("stop", help="send neutral input for 1 s")
    args = ap.parse_args(argv)

    try:
        if args.action == "tank":
            if not (-1.0 <= args.left <= 1.0 and -1.0 <= args.right <= 1.0):
                ap.error("stick values must be in [-1, 1]")
            frames, duration = tank(args.left, args.right), args.duration
        elif args.action in ("press", "hold"):
            frames = button(args.button)
            duration = 0.0 if args.action == "press" else args.duration
        else:
            frames, duration = neutral(), 1.0
    except ValueError as e:
        ap.error(str(e))

    client = make_client(f"sim_gamepad_cli_{socket.gethostname()}_{os.getpid()}")
    try:
        client.connect(args.host, args.port, keepalive=30)
    except OSError as e:
        print(f"ERROR: cannot connect to MQTT broker {args.host}:{args.port}: {e}. "
              "Is the sim up (ros/sim up)?", file=sys.stderr)
        return 1
    client.loop_start()
    period = 1.0 / args.rate
    n = 0
    try:
        end = time.monotonic() + duration
        while True:
            frames["timestamp"] = time.time()
            client.publish(TOPIC, json.dumps(frames), qos=1)
            n += 1
            if time.monotonic() >= end:
                break
            time.sleep(period)
        for _ in range(3):  # release: neutral sticks / buttons
            client.publish(TOPIC, json.dumps(neutral()), qos=1)
            time.sleep(period)
    except KeyboardInterrupt:
        client.publish(TOPIC, json.dumps(neutral()), qos=1)
    finally:
        time.sleep(0.2)
        client.loop_stop()
        client.disconnect()
    print(f"published {n} + 3 neutral messages on {TOPIC} @ {args.host}:{args.port}")
    return 0


def main(argv=None):
    sys.exit(run(argv))


if __name__ == "__main__":
    main()
