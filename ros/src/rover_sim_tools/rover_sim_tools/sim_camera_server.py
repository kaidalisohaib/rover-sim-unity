"""sim_camera_server: sim webcams -> H.264 RTP over UDP, like the rover's jetson_server.py.

Per camera N (default 0, 1, 2):
  /webcam_N/image_raw/compressed (JPEG) -> appsrc ! jpegdec ! videoconvert ! video/x-raw,format=NV12
  ! x264enc tune=zerolatency bitrate=512 ! [h264parse] ! rtph264pay config-interval=1 pt=96
  ! udpsink host=<host> port=5000+N

Same encoder settings, payload type and 20 fps as rover-2025 teleop/services/camera
(jetson_server.py + config.py), so the base-station backend (central_backend.py) and its ArUco
overlay receive the sim like the real rover. If GStreamer or a plugin is missing, the node logs
what to install and keeps running without streaming.
"""

import os
import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from rover_sim_tools.util import spin_node, stamp_to_sec

# GStreamer is loaded lazily: Gst.init() before the first rclpy Node is created segfaults inside
# rclpy (Humble, Ubuntu 22.04). The node calls load_gst() after super().__init__().
Gst = None
GST_IMPORT_ERROR = None


def load_gst():
    """Import and init GStreamer once. Returns the Gst module or None (see GST_IMPORT_ERROR)."""
    global Gst, GST_IMPORT_ERROR
    if Gst is not None or GST_IMPORT_ERROR is not None:
        return Gst
    try:
        import gi

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst as _Gst

        _Gst.init(None)
        Gst = _Gst
    except Exception as e:  # pragma: no cover - depends on the system
        GST_IMPORT_ERROR = e
    return Gst


REQUIRED = ("appsrc", "jpegdec", "videoconvert", "x264enc", "rtph264pay", "udpsink")
OPTIONAL = ("h264parse", "videoscale")
INSTALL_HINT = ("apt install python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-plugins-base "
                "gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly")


def missing_elements():
    if load_gst() is None:
        return list(REQUIRED)
    return [e for e in REQUIRED if Gst.ElementFactory.find(e) is None]


def build_pipeline_description(host, port, fps, bitrate, tune, pt, config_interval,
                               width=0, height=0, speed_preset="", have_h264parse=True,
                               have_videoscale=True, key_int_max=0):
    caps = "video/x-raw,format=NV12"
    scale = ""
    if width > 0 and height > 0:
        if have_videoscale:
            scale = "videoscale ! "
        caps += f",width={width},height={height}"
    preset = f" speed-preset={speed_preset}" if speed_preset else ""
    if key_int_max > 0:
        preset += f" key-int-max={key_int_max}"
    parse = "h264parse ! " if have_h264parse else ""
    return (
        f"appsrc name=src is-live=true do-timestamp=true format=time block=false max-bytes=2000000 "
        f"caps=image/jpeg,framerate={fps}/1 ! "
        f"jpegdec max-errors=-1 ! videoconvert ! {scale}{caps} ! "
        f"x264enc tune={tune} bitrate={bitrate}{preset} ! "
        f"{parse}rtph264pay config-interval={config_interval} pt={pt} ! "
        f"udpsink host={host} port={port} sync=false async=false"
    )


class CameraStream:
    """One appsrc -> RTP pipeline. Restarts itself after a pipeline error (e.g. a corrupt frame)."""

    RESTART_DELAY = 2.0

    def __init__(self, node, index, desc):
        self.node, self.index, self.desc = node, index, desc
        self.pushed = 0
        self.errors = 0
        self.last_push = None
        self.failed_at = None
        self._start()

    def _start(self):
        self.pipeline = Gst.parse_launch(self.desc)
        self.src = self.pipeline.get_by_name("src")
        self.bus = self.pipeline.get_bus()
        self.pipeline.set_state(Gst.State.PLAYING)
        self.failed_at = None

    @property
    def failed(self):
        return self.failed_at is not None

    def push(self, data: bytes):
        if self.failed:
            return
        buf = Gst.Buffer.new_wrapped(bytes(data))
        ret = self.src.emit("push-buffer", buf)
        if ret != Gst.FlowReturn.OK:
            self.node.get_logger().warn(f"webcam {self.index}: push-buffer returned {ret}",
                                        throttle_duration_sec=5.0)
        self.pushed += 1

    def poll_bus(self):
        if self.failed:
            if time.monotonic() - self.failed_at > self.RESTART_DELAY:
                self.node.get_logger().info(f"webcam {self.index}: restarting pipeline")
                self._start()
            return
        while True:
            msg = self.bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.WARNING)
            if msg is None:
                return
            if msg.type == Gst.MessageType.ERROR:
                err, dbg = msg.parse_error()
                self.errors += 1
                self.node.get_logger().error(
                    f"webcam {self.index} pipeline error: {err.message} ({dbg}); restarting in "
                    f"{self.RESTART_DELAY:.0f} s", throttle_duration_sec=10.0)
                self.pipeline.set_state(Gst.State.NULL)
                self.failed_at = time.monotonic()
                return
            w, _ = msg.parse_warning()
            self.node.get_logger().warn(f"webcam {self.index} pipeline warning: {w.message}",
                                        throttle_duration_sec=10.0)

    def stop(self):
        try:
            self.src.emit("end-of-stream")
        except Exception:
            pass
        self.pipeline.set_state(Gst.State.NULL)


class SimCameraServer(Node):
    def __init__(self):
        super().__init__("sim_camera_server")
        p = self.declare_parameter
        self.host = p("host", os.environ.get("CAMERA_RTP_HOST", "127.0.0.1")).value
        self.base_port = int(p("base_port", 5000).value)
        self.cameras = [int(c) for c in p("cameras", [0, 1, 2]).value]
        self.fps = int(p("fps", 20).value)
        self.bitrate = int(p("bitrate", 512).value)            # kbps, jetson_server default
        self.tune = p("tune", "zerolatency").value
        self.pt = int(p("payload_type", 96).value)
        self.config_interval = int(p("config_interval", 1).value)
        self.width = int(p("width", 0).value)                  # 0 = keep the sim image size
        self.height = int(p("height", 0).value)
        self.speed_preset = p("speed_preset", "").value        # "" = x264enc default (as on the rover)
        # 0 = x264enc default (as on the rover: an IDR only every 250 frames). 40 = every 2 s at 20 fps.
        self.key_int_max = int(p("key_int_max", 0).value)
        # /webcam/{n}/... in INTERFACES.md v0.1 is not a legal ROS 2 name; see docs/ROS_SIDE.md
        self.topic_fmt = p("topic_format", "/webcam_{n}/image_raw/compressed").value

        self.streams = {}
        missing = missing_elements()
        if missing:
            why = f"import failed: {GST_IMPORT_ERROR}" if GST_IMPORT_ERROR else "missing elements"
            self.get_logger().error(
                f"GStreamer not usable ({why}: {', '.join(missing)}). RTP streaming is DISABLED; "
                f"the rest of the sim is unaffected. Install: {INSTALL_HINT}")
            return
        have_parse = Gst.ElementFactory.find("h264parse") is not None
        have_scale = Gst.ElementFactory.find("videoscale") is not None
        if not have_parse:
            self.get_logger().info("h264parse not installed (gstreamer1.0-plugins-bad); "
                                   "streaming without it, rtph264pay does not need it")
        for n in self.cameras:
            port = self.base_port + n
            desc = build_pipeline_description(
                self.host, port, self.fps, self.bitrate, self.tune, self.pt, self.config_interval,
                self.width, self.height, self.speed_preset, have_parse, have_scale, self.key_int_max)
            try:
                self.streams[n] = CameraStream(self, n, desc)
            except Exception as e:
                self.get_logger().error(f"webcam {n}: could not build pipeline: {e}\n  {desc}")
                continue
            self.create_subscription(
                CompressedImage, self.topic_fmt.format(n=n),
                lambda msg, n=n: self._on_image(n, msg), qos_profile_sensor_data)
            self.get_logger().info(f"webcam {n}: {self.topic_fmt.format(n=n)} -> rtp://{self.host}:{port}")
        # wall-clock timers: they must keep running when /clock pauses or stops
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self._poll, clock=steady)
        self.create_timer(10.0, self._status, clock=steady)

    def _on_image(self, n, msg: CompressedImage):
        s = self.streams.get(n)
        if s is None:
            return
        if "jpeg" not in msg.format.lower() and "jpg" not in msg.format.lower():
            self.get_logger().warn(f"webcam {n}: format '{msg.format}' is not jpeg, frame skipped",
                                   throttle_duration_sec=10.0)
            return
        t = stamp_to_sec(msg.header.stamp)
        # keep the stream at <= fps (sim time), like the camera caps on the rover
        if s.last_push is not None and 0.0 <= t - s.last_push < (1.0 / self.fps) * 0.9:
            return
        s.last_push = t
        s.push(msg.data)

    def _poll(self):
        for s in self.streams.values():
            s.poll_bus()

    def _status(self):
        info = ", ".join(f"{n}: {s.pushed} frames" + (" FAILED" if s.failed else "")
                         for n, s in self.streams.items())
        if info:
            self.get_logger().info(f"RTP to {self.host}: {info}", throttle_duration_sec=60.0)

    def destroy_node(self):
        for s in self.streams.values():
            s.stop()
        super().destroy_node()


def main(args=None):
    spin_node(SimCameraServer, args)


if __name__ == "__main__":
    main()
