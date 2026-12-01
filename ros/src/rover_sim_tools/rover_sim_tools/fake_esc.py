"""fake_esc: a pretend CANable (slcan) adapter + drive ESCs on a pseudo-terminal.

The team's drive code opens the pty exactly like the real adapter:
    can.interface.Bus(interface="slcan", channel="/tmp/ttyFAKECAN", bitrate=500000)

Frames are decoded with the rover's ESC protocol (see slcan.py) and published:
  /sim/esc/rpm_cmd    std_msgs/Float32MultiArray  [RF, LF, LB, RB] motor RPM, sign-corrected so
                                                  + = the team code's "forward" (Unity input)
  /sim/esc/rpm_raw    std_msgs/Float32MultiArray  [RF, LF, LB, RB] values exactly as on the bus
  /sim/esc/steer_cmd  std_msgs/Float32MultiArray  [RF, RB, LB, LF] steer POSITION commands, raw
READ requests (speed, voltage, faults, ...) get ESC replies; speed comes from /joint_states.
"""

import math
import os
import threading

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

from rover_sim_tools import slcan
from rover_sim_tools.util import spin_node

WHEEL_JOINTS = {0: "fr_wheel_joint", 1: "fl_wheel_joint", 2: "bl_wheel_joint", 3: "br_wheel_joint"}
STEER_JOINTS = {4: "fr_steer_joint", 5: "br_steer_joint", 6: "bl_steer_joint", 7: "fl_steer_joint"}
RAD_S_TO_RPM = 60.0 / (2.0 * math.pi)


def _array(values, label):
    msg = Float32MultiArray()
    msg.layout.dim = [MultiArrayDimension(label=label, size=len(values), stride=len(values))]
    msg.data = [float(v) for v in values]
    return msg


class FakeEsc(Node):
    def __init__(self):
        super().__init__("fake_esc")
        self.port = self.declare_parameter("port", "/tmp/ttyFAKECAN").value
        self.sign_map = [float(s) for s in self.declare_parameter(
            "sign_map", list(slcan.TEAM_MQTT_SIGN_MAP)).value]
        self.gear_ratio = float(self.declare_parameter("gear_ratio", 1.0).value)
        self.bus_voltage = float(self.declare_parameter("bus_voltage", 24.0).value)
        self.log_frames = bool(self.declare_parameter("log_frames", False).value)
        tx_ack = str(self.declare_parameter("tx_ack", "cr").value).lower()
        if len(self.sign_map) != 4 or any(abs(abs(s) - 1.0) > 1e-9 for s in self.sign_map):
            raise ValueError(f"sign_map must be four values of +1/-1, got {self.sign_map}")

        self.pub_cmd = self.create_publisher(Float32MultiArray, "/sim/esc/rpm_cmd", 10)
        self.pub_raw = self.create_publisher(Float32MultiArray, "/sim/esc/rpm_raw", 10)
        self.pub_steer = self.create_publisher(Float32MultiArray, "/sim/esc/steer_cmd", 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, qos_profile_sensor_data)

        self._lock = threading.Lock()
        self._joint_vel = {}
        self._joint_pos = {}
        self._raw = [0.0, 0.0, 0.0, 0.0]
        self._steer = [0.0, 0.0, 0.0, 0.0]
        self.frames = 0

        self.esc = slcan.DriveEsc(reply_value=self._reply_value)
        self.emu = slcan.SlcanEmulator(
            on_frame=self._on_frame, tx_ack=b"z\r" if tx_ack == "z" else slcan.CR,
            log=lambda s: self.get_logger().warn(s))

        self.master, self.slave, name = slcan.make_pty(self.port)
        self.get_logger().info(
            f"slcan pty ready: {self.port} -> {name}. Point the drive code's CAN channel at "
            f"{self.port} (interface=slcan, bitrate=500000). sign_map={self.sign_map}")
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._io_loop, daemon=True)
        self._thread.start()
        self.create_timer(5.0, self._status)
        self._last_frames = 0

    # ---------------------------------------------------------------- ROS side
    def _on_joints(self, msg: JointState):
        with self._lock:
            for i, n in enumerate(msg.name):
                if i < len(msg.velocity):
                    self._joint_vel[n] = msg.velocity[i]
                if i < len(msg.position):
                    self._joint_pos[n] = msg.position[i]

    def _status(self):
        n = self.emu.stats["frames"]
        if n != self._last_frames:
            self.get_logger().info(
                f"{n - self._last_frames} CAN frames in 5 s, open={self.emu.is_open}, "
                f"bitrate={self.emu.bitrate}, last rpm_cmd={self._logical(self._raw)}")
        self._last_frames = n

    def _logical(self, raw):
        return [r * s + 0.0 for r, s in zip(raw, self.sign_map)]  # + 0.0: no -0.0

    def _publish_speeds(self):
        raw = list(self._raw)
        self.pub_raw.publish(_array(raw, "RF_LF_LB_RB"))
        self.pub_cmd.publish(_array(self._logical(raw), "RF_LF_LB_RB"))

    # ---------------------------------------------------------------- CAN side
    def _on_frame(self, can_id, data, extended):
        if extended:
            self.get_logger().warn(f"ignoring extended frame 0x{can_id:08X}")
            return None
        event, reply = self.esc.handle(can_id, data)
        if self.log_frames:
            self.get_logger().info(f"rx 0x{can_id:03X} {data.hex()} -> {event}")
        if event.kind in ("speed", "stop"):
            self._raw = list(event.raw)
            self._publish_speeds()
        elif event.kind == "single_speed" and event.node in WHEEL_JOINTS:
            self._raw[event.node] = event.raw[0]
            self._publish_speeds()
        elif event.kind == "single_stop" and not event.steer and event.node in WHEEL_JOINTS:
            self._raw[event.node] = 0.0
            self._publish_speeds()
        elif event.kind == "steer" and event.node in STEER_JOINTS:
            self._steer[event.node - 4] = event.raw[0]
            self.pub_steer.publish(_array(self._steer, "RF_RB_LB_LF"))
        elif event.kind == "ack_faults":
            self.get_logger().info(f"fault acknowledge for node {event.node}")
        return reply

    def _reply_value(self, cid: slcan.CanId):
        with self._lock:
            if cid.steer == 0 and cid.node in WHEEL_JOINTS:
                vel = self._joint_vel.get(WHEEL_JOINTS[cid.node])
            else:
                vel = None
            pos = self._joint_pos.get(STEER_JOINTS.get(cid.node, ""), None)
        if cid.spec == slcan.READ_SPEED:
            if vel is None:
                return 0.0
            logical_rpm = vel * RAD_S_TO_RPM * self.gear_ratio
            return logical_rpm * self.sign_map[cid.node] if cid.node < 4 else logical_rpm
        if cid.spec == slcan.READ_POSITION:
            return math.degrees(pos) if pos is not None else 0.0
        if cid.spec == slcan.READ_VOLTAGE:
            return self.bus_voltage
        if cid.spec == slcan.READ_CURRENT:
            return 0.5 + 0.002 * abs(self._raw[cid.node]) if cid.node < 4 else 0.2
        if cid.spec == slcan.READ_FAULTS:
            return 0.0
        if cid.spec == slcan.READ_STATE:
            return 0.0
        if cid.spec == slcan.READ_TEMPERATURE:
            return 30.0
        if cid.spec == slcan.READ_PING:
            return 1.0
        return None

    def _io_loop(self):
        slcan.serve_pty(self.master, self.emu, self._stop, self.get_logger().error)

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            if os.path.islink(self.port):
                os.remove(self.port)
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    spin_node(FakeEsc, args)


if __name__ == "__main__":
    main()
