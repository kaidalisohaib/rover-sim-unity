"""primitive_demo: reference closed-loop primitives for the CIRC 2027 judge buttons.

    ros2 run rover_sim_tools primitive_demo drive_forward 3
    ros2 run rover_sim_tools primitive_demo face_bearing 90
    ros2 run rover_sim_tools primitive_demo drive_forward 1 face_bearing 0 drive_forward 5

drive_forward N  drive N metres forward, measured on /odom/wheels (encoder odometry, so wheel slip
                 makes the rover stop short over terrain; the referee measures the truth).
face_bearing X   turn in place until the rover faces compass bearing X deg (clockwise from true
                 north). Heading: /gps/heading (dual antenna) if it is publishing, else /imu/data,
                 which must be in ENU orientation mode (imu.orientation_mode = enu in the sim).

Each primitive is wrapped in /sim/referee/mark begin/end and the referee verdict is printed.
This is an example for the autonomy team: plain P-controllers, no Nav2.
"""

import argparse
import math
import sys
import time

from rover_sim_tools.geom import (bearing_deg_to_enu_yaw, enu_yaw_to_bearing_deg, pose_from_msg,
                                  wrap_pi, yaw_from_q)
from rover_sim_tools.referee_cli import RefereeClient, pretty, verdict

PRIMITIVES = {"drive_forward": float, "face_bearing": float}


def parse_plan(tokens):
    plan, i = [], 0
    while i < len(tokens):
        name = tokens[i]
        if name not in PRIMITIVES:
            raise ValueError(f"unknown primitive '{name}' (choose from {', '.join(PRIMITIVES)})")
        if i + 1 >= len(tokens):
            raise ValueError(f"'{name}' needs a number")
        plan.append((name, PRIMITIVES[name](tokens[i + 1])))
        i += 2
    if not plan:
        raise ValueError("no primitives given")
    return plan


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Primitives:
    def __init__(self, node, args):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu

        self.node, self.args, self.Twist = node, args, Twist
        self.odom = None
        self.imu = None
        self.gps_heading = None
        self.gps_heading_wall = 0.0
        self.cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
        node.create_subscription(Odometry, "/odom/wheels", self._on_odom, qos_profile_sensor_data)
        node.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
        node.create_subscription(Imu, "/gps/heading", self._on_gps_heading, qos_profile_sensor_data)

    def _on_odom(self, m):
        self.odom = m

    def _on_imu(self, m):
        self.imu = m

    def _on_gps_heading(self, m):
        self.gps_heading = m
        self.gps_heading_wall = time.monotonic()

    def spin(self, s=0.02):
        import rclpy

        rclpy.spin_once(self.node, timeout_sec=s)

    def sim_now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def send(self, v=0.0, w=0.0):
        t = self.Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def stop(self, settle=1.0):
        end = self.sim_now() + settle
        wall = time.monotonic() + settle * 4 + 2
        while self.sim_now() < end and time.monotonic() < wall:
            self.send(0.0, 0.0)
            self.spin(0.05)

    def wait_inputs(self, need_heading, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.1)
            if self.odom is not None and (not need_heading or self.heading() is not None):
                return True
        return False

    def heading(self):
        """ENU yaw (rad) and its source, from /gps/heading if fresh, else /imu/data."""
        if self.gps_heading is not None and time.monotonic() - self.gps_heading_wall < 1.0:
            q = self.gps_heading.orientation
            return yaw_from_q((q.x, q.y, q.z, q.w)), "/gps/heading"
        if self.imu is not None:
            q = self.imu.orientation
            return yaw_from_q((q.x, q.y, q.z, q.w)), "/imu/data"
        return None

    # ---------------------------------------------------------------- primitives
    def drive_forward(self, dist):
        a = self.args
        start = pose_from_msg(self.odom.pose.pose)
        yaw0 = yaw_from_q(start.q)
        sign = 1.0 if dist >= 0 else -1.0
        target = abs(dist)
        t_end = self.sim_now() + target / max(a.min_speed, 0.05) * 3 + 10
        travelled = 0.0
        while self.sim_now() < t_end:
            self.spin(0.02)
            cur = pose_from_msg(self.odom.pose.pose)
            d = (start.inverse() * cur).t
            travelled = d[0] * sign
            remaining = target - travelled
            if remaining <= a.dist_tol:
                break
            v = clamp(a.kp_dist * remaining, a.min_speed, a.max_speed) * sign
            yaw_err = wrap_pi(yaw0 - yaw_from_q(cur.q))  # hold the start heading
            self.send(v, clamp(a.kp_yaw * yaw_err, -0.5, 0.5))
        else:
            print("drive_forward: timeout", file=sys.stderr)
        self.stop()
        cur = pose_from_msg(self.odom.pose.pose)
        print(f"drive_forward {dist:g} m: wheel odometry says {(start.inverse() * cur).t[0]:+.3f} m")

    def face_bearing(self, bearing_deg):
        a = self.args
        target = bearing_deg_to_enu_yaw(bearing_deg)
        h = self.heading()
        print(f"face_bearing {bearing_deg:g} deg using {h[1]}"
              + ("" if h[1] == "/gps/heading" else " (needs the sim IMU in 'enu' orientation mode)"))
        t_end = self.sim_now() + 30.0
        settled_since = None
        while self.sim_now() < t_end:
            self.spin(0.02)
            yaw, _ = self.heading()
            err = wrap_pi(target - yaw)
            if abs(err) < math.radians(a.yaw_tol_deg):
                settled_since = settled_since or self.sim_now()
                self.send(0.0, 0.0)
                if self.sim_now() - settled_since > 0.5:
                    break
                continue
            settled_since = None
            w = a.kp_turn * err
            w = math.copysign(clamp(abs(w), a.min_turn, a.max_turn), w)
            self.send(0.0, w)
        else:
            print("face_bearing: timeout", file=sys.stderr)
        self.stop()
        yaw, src = self.heading()
        print(f"face_bearing {bearing_deg:g} deg: {src} says {enu_yaw_to_bearing_deg(yaw):.1f} deg")


def run(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="primitive_demo", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("plan", nargs="+", help="e.g. drive_forward 3 face_bearing 90")
    ap.add_argument("--no-referee", action="store_true", help="do not send /sim/referee/mark")
    ap.add_argument("--max-speed", type=float, default=0.5)
    ap.add_argument("--min-speed", type=float, default=0.08)
    ap.add_argument("--kp-dist", type=float, default=0.8)
    ap.add_argument("--kp-yaw", type=float, default=1.5)
    ap.add_argument("--dist-tol", type=float, default=0.02)
    ap.add_argument("--kp-turn", type=float, default=1.2)
    ap.add_argument("--max-turn", type=float, default=0.6, help="rad/s")
    ap.add_argument("--min-turn", type=float, default=0.12, help="rad/s")
    ap.add_argument("--yaw-tol-deg", type=float, default=1.5)
    args, ros_args = ap.parse_known_args(argv)
    try:
        plan = parse_plan(args.plan)
    except ValueError as e:
        ap.error(str(e))

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    rclpy.init(args=["primitive_demo"] + ros_args)
    node = Node("primitive_demo",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    prim = Primitives(node, args)
    ref = None if args.no_referee else RefereeClient(node)
    code = 0
    try:
        need_heading = any(p[0] == "face_bearing" for p in plan)
        if not prim.wait_inputs(need_heading):
            print("ERROR: no /odom/wheels" + (" or heading (/imu/data, /gps/heading)" if need_heading else "")
                  + " within 10 s. Is the sim running?", file=sys.stderr)
            return 2
        if ref is not None and not ref.wait_for_sim(3.0):
            print("WARNING: nobody subscribes to /sim/referee/mark; results will not arrive", file=sys.stderr)
        for name, arg in plan:
            print(f"=== {name} {arg:g} ===")
            if ref is not None:
                ref.mark({"op": "begin", "cmd": name, "arg": arg})
            getattr(prim, name)(arg)
            if ref is not None:
                ref.mark({"op": "end"})
                res = ref.wait_result(5.0)
                print("referee: " + (pretty(res) if res else "no result received"))
                if res and verdict(res) is False:
                    code = 1
    except KeyboardInterrupt:
        prim.stop(0.3)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


def main(argv=None):
    sys.exit(run(argv))


if __name__ == "__main__":
    main()
