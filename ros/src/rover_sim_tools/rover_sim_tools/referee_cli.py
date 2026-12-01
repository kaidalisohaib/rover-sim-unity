"""referee_cli: mark judged operations for the sim referee and print its verdicts.

    ros2 run rover_sim_tools referee_cli begin drive_forward 3     # {"op":"begin","cmd":"drive_forward","arg":3}
    ros2 run rover_sim_tools referee_cli end                       # {"op":"end"}, waits for the result
    ros2 run rover_sim_tools referee_cli watch                     # print every result (and --state)
    ros2 run rover_sim_tools referee_cli raw '{"op":"begin","cmd":"face_bearing","arg":90}'

Commands from the CIRC 2027 judge panel: drive_forward <m>, rotate <deg>, face_bearing <deg>,
drive_to_waypoint, drive_to_marker, ... (the referee in Unity defines which ones it judges).
"""

import argparse
import json
import sys
import time

MARK_TOPIC = "/sim/referee/mark"
RESULT_TOPIC = "/sim/referee/result"
STATE_TOPIC = "/sim/referee/state"


def parse_arg(text):
    """'3' -> 3, '2.5' -> 2.5, '{"lat":..}' -> dict, anything else stays a string."""
    for conv in (int, float, json.loads):
        try:
            return conv(text)
        except (ValueError, TypeError):
            pass
    return text


def begin_payload(cmd, arg=None):
    d = {"op": "begin", "cmd": cmd}
    if arg is not None:
        d["arg"] = arg
    return d


def verdict(text: str):
    """True/False from a referee result JSON ("pass"/"passed"/"success"/"ok"), None if unknown."""
    try:
        d = json.loads(text)
    except (ValueError, TypeError):
        return None
    if isinstance(d, dict):
        for k in ("pass", "passed", "success", "ok"):
            if isinstance(d.get(k), bool):
                return d[k]
    return None


def pretty(text: str) -> str:
    try:
        d = json.loads(text)
    except ValueError:
        return text
    if not isinstance(d, dict):
        return json.dumps(d, indent=2)
    verdict_ = verdict(text)
    head = ""
    if verdict_ is not None:
        head = ("PASS" if verdict_ else "FAIL") + "  "
    head += " ".join(str(d[k]) for k in ("cmd", "arg") if k in d)
    body = "\n".join(f"  {k:<28} {json.dumps(v) if isinstance(v, (dict, list)) else v}"
                     for k, v in d.items() if k not in ("cmd", "arg"))
    return f"{head}\n{body}" if head else body


class RefereeClient:
    """Small helper used by referee_cli and primitive_demo."""

    def __init__(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self.node = node
        self.String = String
        self.pub = node.create_publisher(String, MARK_TOPIC, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.results = []
        self.states = []
        node.create_subscription(String, RESULT_TOPIC, lambda m: self.results.append(m.data), 10)
        node.create_subscription(String, STATE_TOPIC, lambda m: self.states.append(m.data), 10)

    def wait_for_sim(self, timeout=5.0) -> bool:
        import rclpy

        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.pub.get_subscription_count() > 0:
                return True
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return False

    def mark(self, payload: dict):
        import rclpy

        msg = self.String()
        msg.data = json.dumps(payload)
        self.pub.publish(msg)
        for _ in range(5):  # let it leave before the process exits
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_result(self, timeout=10.0):
        import rclpy

        n = len(self.results)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if len(self.results) > n:
                return self.results[-1]
        return None


def run(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="referee_cli", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="action", required=True)
    b = sub.add_parser("begin", help="start a judged operation")
    b.add_argument("cmd")
    b.add_argument("arg", nargs="?")
    e = sub.add_parser("end", help="end the current operation and print the result")
    e.add_argument("--timeout", type=float, default=10.0)
    w = sub.add_parser("watch", help="print results as they arrive")
    w.add_argument("--state", action="store_true", help="also print /sim/referee/state (2 Hz)")
    r = sub.add_parser("raw", help="publish a raw JSON mark")
    r.add_argument("json")
    args, ros_args = ap.parse_known_args(argv)

    import rclpy
    from rclpy.node import Node

    rclpy.init(args=["referee_cli"] + ros_args)
    node = Node("referee_cli")
    ref = RefereeClient(node)
    code = 0
    try:
        if args.action in ("begin", "end", "raw"):
            if not ref.wait_for_sim():
                print(f"WARNING: nobody subscribes to {MARK_TOPIC} yet (is Unity connected?). "
                      "Publishing anyway.", file=sys.stderr)
        if args.action == "begin":
            payload = begin_payload(args.cmd, parse_arg(args.arg) if args.arg is not None else None)
            ref.mark(payload)
            print(f"sent {json.dumps(payload)}")
        elif args.action == "raw":
            payload = json.loads(args.json)
            ref.mark(payload)
            print(f"sent {json.dumps(payload)}")
        elif args.action == "end":
            ref.mark({"op": "end"})
            print('sent {"op": "end"}, waiting for /sim/referee/result ...')
            res = ref.wait_result(args.timeout)
            if res is None:
                print(f"no result within {args.timeout:.0f} s", file=sys.stderr)
                code = 1
            else:
                print(pretty(res))
        elif args.action == "watch":
            print(f"watching {RESULT_TOPIC}" + (f" and {STATE_TOPIC}" if args.state else "") + " (Ctrl+C to stop)")
            nr, ns = 0, 0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
                for res in ref.results[nr:]:
                    print("=== result ===\n" + pretty(res), flush=True)
                nr = len(ref.results)
                if args.state:
                    for st in ref.states[ns:]:
                        print("state: " + st, flush=True)
                ns = len(ref.states)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


def main(argv=None):
    sys.exit(run(argv))


if __name__ == "__main__":
    main()
