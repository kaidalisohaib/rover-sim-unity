"""ground_truth_localization: publish map->odom so that map->base_link is the sim's true pose.

    map->odom = (map->base_link from /sim/ground_truth/odom) * inverse(odom->base_link)

odom->base_link comes from /odom/wheels (default) or from TF (odom_source:=tf). The result is what
a perfect EKF + navsat_transform would give, so autonomy work can start before localization.
SIM ONLY: the real rover has no ground truth.
"""

import bisect
from collections import deque

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from rover_sim_tools.geom import Pose, pose_from_msg
from rover_sim_tools.util import spin_node, stamp_to_sec


def map_to_odom(map_base: Pose, odom_base: Pose) -> Pose:
    return map_base * odom_base.inverse()


class GroundTruthLocalization(Node):
    def __init__(self):
        super().__init__("ground_truth_localization")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.odom_source = self.declare_parameter("odom_source", "topic").value  # topic | tf
        self.odom_topic = self.declare_parameter("odom_topic", "/odom/wheels").value
        self.gt_topic = self.declare_parameter("ground_truth_topic", "/sim/ground_truth/odom").value
        self.max_dt = float(self.declare_parameter("max_stamp_diff", 0.1).value)
        # like robot_localization's transform_time_offset: lets consumers look up "now"
        self.time_offset = float(self.declare_parameter("transform_time_offset", 0.0).value)

        if self.odom_source not in ("topic", "tf"):
            raise ValueError("odom_source must be 'topic' or 'tf'")

        self.tfb = TransformBroadcaster(self)
        self.odom_hist = deque(maxlen=200)  # (t, Pose)
        if self.odom_source == "topic":
            self.create_subscription(Odometry, self.odom_topic, self._on_odom, qos_profile_sensor_data)
        else:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, self.gt_topic, self._on_gt, qos_profile_sensor_data)
        self.published = 0
        self.create_timer(10.0, self._status)
        self.get_logger().info(
            f"publishing {self.map_frame}->{self.odom_frame} from {self.gt_topic} and "
            f"{self.odom_topic if self.odom_source == 'topic' else 'TF ' + self.odom_frame + '->' + self.base_frame}")

    def _status(self):
        if self.published == 0:
            self.get_logger().warn(
                f"no map->odom published yet: waiting for {self.gt_topic} and odom->base_link "
                f"({'topic ' + self.odom_topic if self.odom_source == 'topic' else 'TF'}). Is Unity running?")

    def _on_odom(self, msg: Odometry):
        self.odom_hist.append((stamp_to_sec(msg.header.stamp), pose_from_msg(msg.pose.pose)))

    def _odom_at(self, t: float, stamp):
        if self.odom_source == "tf":
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.odom_frame, self.base_frame, Time.from_msg(stamp), timeout=Duration(seconds=0.0))
            except TransformException:
                try:
                    tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
                except TransformException:
                    return None
            tr, q = tf.transform.translation, tf.transform.rotation
            return Pose((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))
        if not self.odom_hist:
            return None
        times = [h[0] for h in self.odom_hist]
        i = bisect.bisect_left(times, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(times)), key=lambda j: abs(times[j] - t))
        if abs(times[best] - t) > self.max_dt:
            return None
        return self.odom_hist[best][1]

    def _on_gt(self, msg: Odometry):
        t = stamp_to_sec(msg.header.stamp)
        odom_base = self._odom_at(t, msg.header.stamp)
        if odom_base is None:
            return
        m2o = map_to_odom(pose_from_msg(msg.pose.pose), odom_base)
        out = TransformStamped()
        stamp = Time.from_msg(msg.header.stamp) + Duration(seconds=self.time_offset)
        out.header.stamp = stamp.to_msg()
        out.header.frame_id = self.map_frame
        out.child_frame_id = self.odom_frame
        out.transform.translation.x, out.transform.translation.y, out.transform.translation.z = m2o.t
        (out.transform.rotation.x, out.transform.rotation.y,
         out.transform.rotation.z, out.transform.rotation.w) = m2o.q
        self.tfb.sendTransform(out)
        self.published += 1


def main(args=None):
    spin_node(GroundTruthLocalization, args)


if __name__ == "__main__":
    main()
