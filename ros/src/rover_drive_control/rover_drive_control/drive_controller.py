"""Drive controller: /cmd_vel -> per-wheel speed and steering commands, and wheel odometry.

The rover side (the Unity sim, or a hardware driver on the real rover) only has to:
  - take /drive/wheel_cmd  std_msgs/Float64MultiArray  [w_FL, w_FR, w_BL, w_BR (rad/s), d_FL, d_FR, d_BL, d_BR (rad)]
  - publish /joint_states with <w>_wheel_joint velocities and <w>_steer_joint positions.

Subscribes:
  /cmd_vel               geometry_msgs/Twist   linear.x, linear.y (4WS only), angular.z
  /drive/steering_mode   std_msgs/String       skid | 4ws (aliases: ackermann, crab, point_turn_auto, ...)
  /joint_states          sensor_msgs/JointState
Publishes:
  /drive/wheel_cmd       std_msgs/Float64MultiArray (rate_hz while driving, then a short burst of zeros)
  /drive/odom            nav_msgs/Odometry (odom -> base_link from the encoders)
  /drive/steering_mode_state std_msgs/String (latched-ish: republished at 1 Hz)
  odom -> base_link on /tf only when publish_tf is true (turn the sim's own odom TF off first: tf.publish_odom)

What it does to a command: clamps the twist to max_*_speed, ramps it with linear_accel / angular_accel,
solves the wheel speeds and steering angles, scales every wheel down together when one would pass
max_wheel_speed (so the path curvature is kept), and slows a wheel whose steering is still far from its
target (cos of the error, never below steer_align_min_scale). No /cmd_vel for cmd_timeout s -> ramps to zero,
sends zeros for stop_hold s, then goes quiet so other drive sources (teleop over CAN, test tools) can take over.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from rover_drive_control import kinematics as k

try:
    from tf2_ros import TransformBroadcaster
except ImportError:  # tf2_ros is only needed with publish_tf
    TransformBroadcaster = None


class DriveController(Node):
    def __init__(self):
        super().__init__("drive_controller")
        p = self.declare_parameter
        # Geometry: wheel contact points in base_link (FL, FR, BL, BR) and wheel radius. Defaults: rover.urdf.
        p("wheel_x", [0.4388, 0.4388, -0.4388, -0.4388])
        p("wheel_y", [0.3638, -0.3638, 0.3638, -0.3638])
        p("wheel_radius", 0.1465)
        p("max_steer_deg", 90.0)
        # Limits and shaping.
        p("max_wheel_speed", 10.0)        # rad/s at the wheel
        p("max_linear_speed", 1.2)        # m/s
        p("max_lateral_speed", 0.8)       # m/s (4WS)
        p("max_angular_speed", 1.5)       # rad/s
        p("linear_accel", 1.5)            # m/s^2
        p("angular_accel", 3.0)           # rad/s^2
        p("steer_align_threshold_deg", 10.0)
        p("steer_align_min_scale", 0.35)
        p("cmd_timeout", 0.5)             # s
        p("stop_hold", 0.5)               # s of zero commands after a stop, then quiet
        p("rate_hz", 50.0)
        p("steering_mode", "skid")
        # Odometry.
        p("odom_frame", "odom")
        p("base_frame", "base_link")
        p("publish_tf", False)
        # Topics.
        p("cmd_vel_topic", "/cmd_vel")
        p("wheel_cmd_topic", "/drive/wheel_cmd")
        p("steering_mode_topic", "/drive/steering_mode")
        p("joint_states_topic", "/joint_states")
        p("odom_topic", "/drive/odom")

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.wx = [float(v) for v in g("wheel_x")]
        self.wy = [float(v) for v in g("wheel_y")]
        if len(self.wx) != 4 or len(self.wy) != 4:
            raise ValueError("wheel_x and wheel_y need 4 values (FL, FR, BL, BR)")
        self.r = float(g("wheel_radius"))
        self.max_steer = math.radians(float(g("max_steer_deg")))
        self.max_wheel = float(g("max_wheel_speed"))
        self.max_v, self.max_vy, self.max_w = (float(g("max_linear_speed")), float(g("max_lateral_speed")),
                                               float(g("max_angular_speed")))
        self.acc_v, self.acc_w = float(g("linear_accel")), float(g("angular_accel"))
        self.align_thr = math.radians(float(g("steer_align_threshold_deg")))
        self.align_min = float(g("steer_align_min_scale"))
        self.timeout = float(g("cmd_timeout"))
        self.stop_hold = float(g("stop_hold"))
        self.mode = k.parse_mode(g("steering_mode")) or k.SKID
        self.odom_frame, self.base_frame = g("odom_frame"), g("base_frame")

        self._cmd = (0.0, 0.0, 0.0)
        self._cmd_t = None            # time of the last /cmd_vel (s)
        self._twist = [0.0, 0.0, 0.0]  # ramped command
        self._steer_cmd = [0.0] * 4
        self._steer_meas = None
        self._stopped_since = None
        self._last_tick = None

        self._odom = k.Odometry2D()
        self._js_t = None
        self._wheel_pos = None
        self._names = {w: (w + "_wheel_joint", w + "_steer_joint") for w in k.WHEELS}

        self.pub_cmd = self.create_publisher(Float64MultiArray, g("wheel_cmd_topic"), 10)
        self.pub_odom = self.create_publisher(Odometry, g("odom_topic"), 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_mode = self.create_publisher(String, g("steering_mode_topic") + "_state", latched)
        self.tf = TransformBroadcaster(self) if g("publish_tf") and TransformBroadcaster else None
        self.create_subscription(Twist, g("cmd_vel_topic"), self._on_cmd, 10)
        self.create_subscription(String, g("steering_mode_topic"), self._on_mode, 10)
        self.create_subscription(JointState, g("joint_states_topic"), self._on_js, 20)
        self.create_timer(1.0 / float(g("rate_hz")), self._tick)
        self.create_timer(1.0, self._publish_mode)
        self._publish_mode()
        self.get_logger().info(
            f"drive_controller: {self.mode}, r={self.r} m, wheels x={self.wx} y={self.wy}, "
            f"{g('cmd_vel_topic')} -> {g('wheel_cmd_topic')}, odom on {g('odom_topic')}"
            + (" (+tf)" if self.tf else ""))

    # ---- inputs --------------------------------------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, m):
        vals = (m.linear.x, m.linear.y, m.angular.z)
        if not all(math.isfinite(v) for v in vals):
            return
        self._cmd = (k.clamp(vals[0], -self.max_v, self.max_v),
                     k.clamp(vals[1], -self.max_vy, self.max_vy) if self.mode == k.FOUR_WS else 0.0,
                     k.clamp(vals[2], -self.max_w, self.max_w))
        self._cmd_t = self._now()

    def _on_mode(self, m):
        mode = k.parse_mode(m.data)
        if mode is None:
            self.get_logger().warn(f"unknown steering mode '{m.data}' (use skid or 4ws)")
            return
        if mode != self.mode:
            self.get_logger().info(f"steering mode -> {mode}")
            self.mode = mode
            self._publish_mode()

    def _publish_mode(self):
        self.pub_mode.publish(String(data=self.mode))

    def _on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        wheel_pos, steers = [0.0] * 4, [0.0] * 4
        for i, w in enumerate(k.WHEELS):
            wj, sj = self._names[w]
            if wj not in idx or len(m.position) <= idx[wj]:
                return
            wheel_pos[i] = m.position[idx[wj]]
            steers[i] = m.position[idx[sj]] if sj in idx and len(m.position) > idx[sj] else 0.0
        self._steer_meas = steers
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            t = self._now()
        prev_t, prev_pos = self._js_t, self._wheel_pos
        if prev_t is not None and t == prev_t:
            return                    # same sample twice
        self._js_t, self._wheel_pos = t, wheel_pos
        dt = 0.0 if prev_t is None else t - prev_t
        if dt <= 0.0 or dt > 1.0 or prev_pos is None:   # first sample, clock jump (sim reset) or long gap
            return
        # Wheel speed from encoder position change (like real encoders). Reported joint velocities can carry
        # solver artefacts that integrate into heading drift.
        speeds = [math.atan2(math.sin(p - q), math.cos(p - q)) / dt for p, q in zip(wheel_pos, prev_pos)]
        vx, vy, wz = k.forward(speeds, steers, self.wx, self.wy, self.r)
        self._odom.step(vx, vy, wz, dt)
        self._publish_odom(m.header.stamp, vx, vy, wz)

    # ---- output --------------------------------------------------------------------------------------------
    def _tick(self):
        now = self._now()
        if self._last_tick is not None and now < self._last_tick:
            # Sim time went backwards (sim restarted or reset): drop the old timestamps.
            self._cmd_t = None
            self._stopped_since = None
            self._js_t = None
            self._wheel_pos = None
        dt = 0.0 if self._last_tick is None else max(0.0, min(0.1, now - self._last_tick))
        self._last_tick = now
        fresh = self._cmd_t is not None and 0.0 <= now - self._cmd_t <= self.timeout
        target = self._cmd if fresh else (0.0, 0.0, 0.0)
        self._twist[0] = k.rate_limit(self._twist[0], target[0], self.acc_v * dt)
        self._twist[1] = k.rate_limit(self._twist[1], target[1], self.acc_v * dt)
        self._twist[2] = k.rate_limit(self._twist[2], target[2], self.acc_w * dt)
        if self.mode == k.SKID:
            self._twist[1] = 0.0

        moving = any(abs(v) > 1e-4 for v in self._twist)
        if fresh or moving:
            self._stopped_since = None
        elif self._stopped_since is None:
            self._stopped_since = now
        if self._stopped_since is not None and now - self._stopped_since > self.stop_hold:
            return  # quiet: the rover side brakes on its own once /drive/wheel_cmd goes stale

        speeds, steers = k.inverse(self.mode, *self._twist, self.wx, self.wy, self.r, self.max_steer,
                                   prev_steer=self._steer_cmd)
        speeds, _ = k.scale_to_limit(speeds, self.max_wheel)
        meas = self._steer_meas or steers
        for i in range(4):
            speeds[i] *= k.align_scale(meas[i] - steers[i], self.align_thr, self.align_min)
        self._steer_cmd = steers
        self.pub_cmd.publish(Float64MultiArray(data=[float(v) for v in speeds + steers]))

    def _publish_odom(self, stamp, vx, vy, wz):
        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = self._odom.x
        o.pose.pose.position.y = self._odom.y
        o.pose.pose.orientation.z = math.sin(self._odom.yaw / 2)
        o.pose.pose.orientation.w = math.cos(self._odom.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
        # Wheel odometry drifts without bound: pose covariance grows; z/roll/pitch are not observed.
        big = 1e6
        o.pose.covariance = [0.0] * 36
        for i, v in enumerate((0.05, 0.05, big, big, big, 0.1)):
            o.pose.covariance[i * 7] = v
        o.twist.covariance = [0.0] * 36
        # Skid turns slip a lot (yaw rate from wheels is 2-3x too high on the real wheelbase), so wz is loose.
        for i, v in enumerate((0.01, 0.01 if self.mode == k.FOUR_WS else 1e-3, big, big, big,
                               0.3 if self.mode == k.SKID else 0.05)):
            o.twist.covariance[i * 7] = v
        self.pub_odom.publish(o)
        if self.tf is not None:
            t = TransformStamped()
            t.header = o.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self._odom.x
            t.transform.translation.y = self._odom.y
            t.transform.rotation = o.pose.pose.orientation
            self.tf.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = DriveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
