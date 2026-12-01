"""Arm action servers on top of /arm/joint_cmd and /joint_states.

  /arm_controller/follow_joint_trajectory  control_msgs/action/FollowJointTrajectory
      Joints: arm_waist_joint, arm_shoulder_joint, arm_elbow_joint, arm_wrist_pitch_joint, arm_wrist_roll_joint
      (any subset, any order; arm_gripper_joint too, in metres). Same behaviour as ros2_control's
      joint_trajectory_controller: a new goal replaces the running one, a trajectory that does not start at
      t=0 starts from the current position, cubic between points with velocities, linear otherwise.
  /gripper_controller/gripper_cmd          control_msgs/action/GripperCommand
      position = opening of each jaw in metres (0 = closed, arm_gripper_joint in /joint_states).
      Succeeds when it gets there, or with stalled=true when the jaws stop on an object.

These are the names a MoveIt config uses by default, so MoveIt (or any arm autonomy) can drive the sim arm.
On the real rover the same node would sit on top of whatever publishes /joint_states and takes joint targets.
"""

import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint

from rover_arm_control.trajectory import Trajectory, grip_fraction, with_start

ARM_JOINTS = ["arm_waist_joint", "arm_shoulder_joint", "arm_elbow_joint", "arm_wrist_pitch_joint",
              "arm_wrist_roll_joint"]
GRIPPER_JOINT = "arm_gripper_joint"


def _secs(d):
    return d.sec + d.nanosec * 1e-9


class ArmActionServer(Node):
    def __init__(self):
        super().__init__("arm_action_server")
        p = self.declare_parameter
        p("joint_cmd_topic", "/arm/joint_cmd")
        p("joint_states_topic", "/joint_states")
        p("trajectory_action", "/arm_controller/follow_joint_trajectory")
        p("gripper_action", "/gripper_controller/gripper_cmd")
        p("rate_hz", 50.0)
        p("gripper_max_opening", 0.045)     # m per jaw (placeholder stroke, same as the URDF limit)
        p("goal_tolerance", 0.05)           # rad, when the goal gives none
        p("goal_time_tolerance", 3.0)       # s after the last point to settle (the arm is rate limited)
        p("gripper_tolerance", 0.002)       # m
        p("gripper_timeout", 6.0)           # s
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.period = 1.0 / float(g("rate_hz"))
        self.grip_max = float(g("gripper_max_opening"))
        self.goal_tol = float(g("goal_tolerance"))
        self.goal_time_tol = float(g("goal_time_tolerance"))
        self.grip_tol = float(g("gripper_tolerance"))
        self.grip_timeout = float(g("gripper_timeout"))

        self._lock = threading.Lock()
        self._pos = {}              # measured joint positions
        self._hold = None           # last command [5 joints rad, gripper 0..1]
        self._active_traj = None    # goal handle being executed
        self._active_grip = None

        cb = ReentrantCallbackGroup()
        self.pub = self.create_publisher(Float64MultiArray, g("joint_cmd_topic"), 10)
        self.create_subscription(JointState, g("joint_states_topic"), self._on_js, 20, callback_group=cb)
        self._traj_srv = ActionServer(
            self, FollowJointTrajectory, g("trajectory_action"), execute_callback=self._exec_traj,
            goal_callback=self._goal_traj, cancel_callback=lambda _: CancelResponse.ACCEPT,
            handle_accepted_callback=self._accept_traj, callback_group=cb)
        self._grip_srv = ActionServer(
            self, GripperCommand, g("gripper_action"), execute_callback=self._exec_grip,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            handle_accepted_callback=self._accept_grip, callback_group=cb)
        self.get_logger().info(f"arm_action_server: {g('trajectory_action')}, {g('gripper_action')} -> "
                               f"{g('joint_cmd_topic')}")

    # ---- state ---------------------------------------------------------------------------------------------
    def _on_js(self, m):
        with self._lock:
            for n, v in zip(m.name, m.position):
                self._pos[n] = v

    def _measured(self):
        with self._lock:
            if not all(j in self._pos for j in ARM_JOINTS):
                return None
            arm = [self._pos[j] for j in ARM_JOINTS]
            opening = self._pos.get(GRIPPER_JOINT, self.grip_max)
        return arm, opening

    def _ensure_hold(self):
        if self._hold is None:
            m = self._measured()
            if m is None:
                return False
            self._hold = m[0] + [grip_fraction(m[1], self.grip_max)]
        return True

    def _send(self):
        self.pub.publish(Float64MultiArray(data=[float(v) for v in self._hold]))

    def _sleep(self):
        time.sleep(self.period)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- FollowJointTrajectory -----------------------------------------------------------------------------
    def _goal_traj(self, goal):
        names = list(goal.trajectory.joint_names)
        bad = [n for n in names if n not in ARM_JOINTS and n != GRIPPER_JOINT]
        if not names or bad or len(set(names)) != len(names) or not goal.trajectory.points:
            self.get_logger().warn(f"rejected trajectory: joints {names} (unknown: {bad}), "
                                   f"{len(goal.trajectory.points)} points")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _accept_traj(self, handle):
        # A new trajectory replaces the running one.
        old = self._active_traj
        self._active_traj = handle
        if old is not None and old.is_active:
            self.get_logger().info("new trajectory: replacing the running one")
        handle.execute()

    def _exec_traj(self, handle):
        res = FollowJointTrajectory.Result()
        goal = handle.request
        names = list(goal.trajectory.joint_names)
        deadline = time.time() + 2.0
        while not self._ensure_hold():
            if time.time() > deadline:
                handle.abort()
                res.error_code = res.INVALID_GOAL
                res.error_string = "no /joint_states with the arm joints"
                return res
            self._sleep()
        meas = self._measured()
        start = [self._value(n, meas) for n in names]
        try:
            pts = [(_secs(p.time_from_start), list(p.positions),
                    list(p.velocities) if len(p.velocities) == len(names) else None)
                   for p in goal.trajectory.points]
            traj = Trajectory(with_start(pts, start))
        except ValueError as e:
            handle.abort()
            res.error_code = res.INVALID_GOAL
            res.error_string = str(e)
            return res
        tol = {t.name: t.position for t in goal.goal_tolerance if t.position > 0}
        settle = _secs(goal.goal_time_tolerance) or self.goal_time_tol
        idx = [ARM_JOINTS.index(n) if n in ARM_JOINTS else 5 for n in names]
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = names
        t0 = self._now()
        while True:
            if handle.is_cancel_requested:
                self._hold_here()
                handle.canceled()
                res.error_code = res.SUCCESSFUL
                res.error_string = "canceled"
                return res
            if self._active_traj is not handle:
                handle.abort()
                res.error_code = res.INVALID_GOAL
                res.error_string = "replaced by a newer trajectory"
                return res
            t = self._now() - t0
            want, vel = traj.sample(t)
            for k, i in enumerate(idx):
                self._hold[i] = grip_fraction(want[k], self.grip_max) if i == 5 else want[k]
            self._send()
            meas = self._measured()
            actual = [self._value(n, meas) for n in names]
            err = [a - b for a, b in zip(want, actual)]
            fb.desired = JointTrajectoryPoint(positions=want, velocities=vel)
            fb.actual = JointTrajectoryPoint(positions=actual)
            fb.error = JointTrajectoryPoint(positions=err)
            handle.publish_feedback(fb)
            if t >= traj.duration:
                final = traj.points[-1][1]
                ok = all(abs(f - a) <= tol.get(n, self.goal_tol if n != GRIPPER_JOINT else self.grip_tol)
                         for n, f, a in zip(names, final, actual))
                if ok:
                    handle.succeed()
                    res.error_code = res.SUCCESSFUL
                    return res
                if t >= traj.duration + settle:
                    handle.abort()
                    res.error_code = res.GOAL_TOLERANCE_VIOLATED
                    worst = max(zip(names, final, actual), key=lambda x: abs(x[1] - x[2]))
                    res.error_string = (f"{worst[0]} at {worst[2]:.3f}, goal {worst[1]:.3f} "
                                        f"({settle:.1f} s after the trajectory end)")
                    return res
            self._sleep()

    def _value(self, name, meas):
        arm, opening = meas
        return opening if name == GRIPPER_JOINT else arm[ARM_JOINTS.index(name)]

    def _hold_here(self):
        meas = self._measured()
        if meas is not None:
            self._hold[:5] = meas[0]
            self._send()

    # ---- GripperCommand ------------------------------------------------------------------------------------
    def _accept_grip(self, handle):
        self._active_grip = handle
        handle.execute()

    def _exec_grip(self, handle):
        res = GripperCommand.Result()
        target = min(self.grip_max, max(0.0, handle.request.command.position))
        deadline = time.time() + 2.0
        while not self._ensure_hold():
            if time.time() > deadline:
                handle.abort()
                return res
            self._sleep()
        self._hold[5] = grip_fraction(target, self.grip_max)
        t0 = self._now()
        last_move_t, last_pos = t0, None
        fb = GripperCommand.Feedback()
        while True:
            self._send()
            pos = self._measured()[1]
            now = self._now()
            if last_pos is None or abs(pos - last_pos) > 0.0005:
                last_move_t, last_pos = now, pos
            reached = abs(pos - target) <= self.grip_tol
            stalled = not reached and now - last_move_t > 0.5 and now - t0 > 0.5
            fb.position, fb.effort, fb.stalled, fb.reached_goal = pos, 0.0, stalled, reached
            res.position, res.effort, res.stalled, res.reached_goal = pos, 0.0, stalled, reached
            if handle.is_cancel_requested:
                handle.canceled()
                return res
            if self._active_grip is not handle:
                handle.abort()
                return res
            handle.publish_feedback(fb)
            if reached or stalled:
                handle.succeed()       # stalled = holding an object, as gripper_action_controller allows
                return res
            if now - t0 > self.grip_timeout:
                handle.abort()
                return res
            self._sleep()


def main(args=None):
    rclpy.init(args=args)
    node = ArmActionServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
