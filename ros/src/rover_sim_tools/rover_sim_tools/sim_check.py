"""sim_check: smoke test of the Unity sim -> ROS interface (docs/INTERFACES.md).

    ros2 run rover_sim_tools sim_check                 # topics, types, frames, rates, sanity, TF
    ros2 run rover_sim_tools sim_check --drive         # + drive 0.5 m/s for 4 s and check odometry
    ros2 run rover_sim_tools sim_check --no-cameras    # sim started with -physics-only
    ros2 run rover_sim_tools sim_check --json out.json # machine-readable report for CI

Exit code: 0 = all PASS (WARN/SKIP allowed), 1 = at least one FAIL, 2 = no /clock (sim not running).
"""

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"
RATE_TOL = 0.30
WHEEL_JOINTS = ["fl_wheel_joint", "fr_wheel_joint", "bl_wheel_joint", "br_wheel_joint"]
OTHER_JOINTS = ["fl_steer_joint", "fr_steer_joint", "bl_steer_joint", "br_steer_joint",
                "left_rocker_joint", "right_rocker_joint", "diff_joint"]

Issue = Tuple[str, str]  # (level, text)


@dataclass
class Spec:
    topic: str
    type: str
    rate: Optional[float]            # Hz in sim time, None = presence only
    frame: Optional[str] = None
    child: Optional[str] = None
    optional: Optional[str] = None   # reason it may be absent (SKIP instead of FAIL)
    camera: bool = False
    sanity: Optional[Callable] = None
    kwargs: dict = field(default_factory=dict)


# ------------------------------------------------------------------ sanity checks
def _finite(*vals) -> bool:
    return all(math.isfinite(v) for v in vals)


def _quat_issue(q, what="orientation") -> List[Issue]:
    n = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
    if not math.isfinite(n) or abs(n - 1.0) > 0.01:
        return [(FAIL, f"{what} quaternion norm {n:.4f} (must be 1)")]
    return []


def chk_imu(msg, ctx, heading_only=False) -> List[Issue]:
    out = []
    if msg.orientation_covariance[0] != -1.0:
        out += _quat_issue(msg.orientation)
    if heading_only:
        return out
    a = msg.linear_acceleration
    w = msg.angular_velocity
    if not _finite(a.x, a.y, a.z, w.x, w.y, w.z):
        return out + [(FAIL, "non-finite acceleration / angular velocity")]
    g = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
    if not 7.0 <= g <= 12.5:
        out.append((WARN, f"|accel| = {g:.2f} m/s^2; at rest it should be ~9.81 (REP-145: +z up)"))
    if all(c == 0.0 for c in msg.angular_velocity_covariance):
        out.append((WARN, "angular_velocity_covariance is all zero (contract: filled per axis)"))
    return out


def chk_mag(msg, ctx) -> List[Issue]:
    f = msg.magnetic_field
    if not _finite(f.x, f.y, f.z):
        return [(FAIL, "non-finite field")]
    m = math.sqrt(f.x ** 2 + f.y ** 2 + f.z ** 2)
    if not 2e-5 <= m <= 8e-5:
        return [(WARN, f"|B| = {m:.2e} T; Earth field is ~5.7e-5 T (units must be tesla)")]
    return []


def _near_datum(lat, lon, ctx, tol_deg=0.02) -> List[Issue]:
    d = ctx.get("datum")
    if d is None:
        return [(WARN, "no datum in /sim/scenario/info, lat/lon not checked")]
    dlat, dlon = abs(lat - d[0]), abs(lon - d[1])
    if dlat > tol_deg or dlon > tol_deg:
        return [(FAIL, f"lat/lon {lat:.6f},{lon:.6f} is {dlat:.4f}/{dlon:.4f} deg from datum "
                       f"{d[0]:.6f},{d[1]:.6f} (tolerance {tol_deg} deg)")]
    return []


def chk_navsat(msg, ctx) -> List[Issue]:
    if not _finite(msg.latitude, msg.longitude, msg.altitude):
        return [(FAIL, "non-finite lat/lon/alt")]
    if abs(msg.latitude) > 90 or abs(msg.longitude) > 180:
        return [(FAIL, f"lat/lon out of range: {msg.latitude}, {msg.longitude}")]
    out = _near_datum(msg.latitude, msg.longitude, ctx)
    if msg.status.status < -1 or msg.status.status > 2:
        out.append((FAIL, f"status.status = {msg.status.status} (valid -1..2)"))
    if msg.position_covariance_type == 0:
        out.append((WARN, "position_covariance_type UNKNOWN (contract: realistic covariance)"))
    return out


def chk_legacy_gps(msg, ctx) -> List[Issue]:
    if len(msg.data) != 4:
        return [(FAIL, f"expected [sats, lat, lon, heading], got {len(msg.data)} values")]
    sats, lat, lon, _ = msg.data
    if not _finite(sats, lat, lon):
        return [(FAIL, "non-finite sats/lat/lon")]
    return _near_datum(lat, lon, ctx, tol_deg=0.03)


def chk_odom(msg, ctx, want_cov=False) -> List[Issue]:
    out = _quat_issue(msg.pose.pose.orientation)
    p = msg.pose.pose.position
    if not _finite(p.x, p.y, p.z):
        out.append((FAIL, "non-finite position"))
    if want_cov and all(c == 0.0 for c in msg.twist.covariance):
        out.append((WARN, "twist covariance is all zero (contract: filled)"))
    return out


def chk_twist_cov(msg, ctx) -> List[Issue]:
    v = msg.twist.twist.linear
    return [] if _finite(v.x, v.y, v.z) else [(FAIL, "non-finite velocity")]


def chk_image(msg, ctx, encoding=None) -> List[Issue]:
    out = []
    if encoding and msg.encoding != encoding:
        out.append((FAIL, f"encoding '{msg.encoding}', expected '{encoding}'"))
    bpp = {"rgb8": 3, "bgr8": 3, "16UC1": 2, "mono8": 1, "32FC1": 4, "rgba8": 4}.get(msg.encoding)
    if msg.width == 0 or msg.height == 0:
        return out + [(FAIL, "empty image")]
    if bpp and msg.step < msg.width * bpp:
        out.append((FAIL, f"step {msg.step} < width*{bpp}"))
    if len(msg.data) != msg.step * msg.height:
        out.append((FAIL, f"data size {len(msg.data)} != step*height {msg.step * msg.height}"))
    return out


def chk_caminfo(msg, ctx) -> List[Issue]:
    if msg.width == 0 or msg.height == 0:
        return [(FAIL, "width/height is 0")]
    if msg.k[0] <= 0 or msg.k[4] <= 0:
        return [(FAIL, f"fx/fy not positive (K = {list(msg.k)})")]
    return []


def chk_compressed(msg, ctx) -> List[Issue]:
    out = []
    if "jpeg" not in msg.format.lower() and "jpg" not in msg.format.lower():
        out.append((FAIL, f"format '{msg.format}', expected jpeg"))
    if bytes(msg.data[:2]) != b"\xff\xd8":
        out.append((FAIL, "data does not start with a JPEG marker (FF D8)"))
    return out


def chk_points(msg, ctx) -> List[Issue]:
    names = {f.name for f in msg.fields}
    if not {"x", "y", "z"} <= names:
        return [(FAIL, f"fields {sorted(names)} lack x/y/z")]
    return []


def chk_joints(msg, ctx) -> List[Issue]:
    out = []
    if len(msg.position) != len(msg.name):
        out.append((FAIL, f"{len(msg.name)} names but {len(msg.position)} positions"))
    missing = [j for j in WHEEL_JOINTS if j not in msg.name]
    if missing:
        out.append((FAIL, f"missing wheel joints: {', '.join(missing)}"))
    if msg.velocity and len(msg.velocity) != len(msg.name):
        out.append((FAIL, f"{len(msg.name)} names but {len(msg.velocity)} velocities"))
    other = [j for j in OTHER_JOINTS if j not in msg.name]
    if other:
        out.append((WARN, f"missing joints: {', '.join(other)}"))
    return out


def _json(msg) -> Tuple[Optional[dict], List[Issue]]:
    try:
        return json.loads(msg.data), []
    except (ValueError, TypeError) as e:
        return None, [(FAIL, f"not valid JSON: {e}")]


def find_datum(info: dict) -> Optional[Tuple[float, float]]:
    """Find a datum lat/lon in the scenario JSON, accepting a few spellings."""
    cands = [info.get("datum"), info.get("origin"), info]
    for c in cands:
        if not isinstance(c, dict):
            continue
        lat = next((c[k] for k in ("lat", "latitude", "lat_deg") if k in c), None)
        lon = next((c[k] for k in ("lon", "lng", "longitude", "lon_deg") if k in c), None)
        if isinstance(lat, (int, float)) and isinstance(lon, (int, float)):
            return float(lat), float(lon)
    return None


def chk_scenario(msg, ctx) -> List[Issue]:
    info, out = _json(msg)
    if info is None:
        return out
    if not isinstance(info, dict):
        return [(FAIL, "scenario info is not a JSON object")]
    d = find_datum(info)
    if d is None:
        return [(WARN, "no datum lat/lon found in scenario info")]
    ctx["datum"] = d
    return []


def chk_json(msg, ctx) -> List[Issue]:
    return _json(msg)[1]


def specs(no_cameras: bool) -> List[Spec]:
    cam = "/camera/camera"
    s = [
        Spec("/sim/scenario/info", "std_msgs/msg/String", 1.0, sanity=chk_scenario),
        Spec("/odom/wheels", "nav_msgs/msg/Odometry", 50, "odom", "base_link", sanity=chk_odom,
             kwargs={"want_cov": True}),
        Spec("/joint_states", "sensor_msgs/msg/JointState", 50, sanity=chk_joints),
        Spec("/imu/data", "sensor_msgs/msg/Imu", 100, "imu_link", sanity=chk_imu),
        Spec("/imu/mag", "sensor_msgs/msg/MagneticField", 50, "imu_link", sanity=chk_mag,
             optional="off by default"),
        Spec("/gps/fix", "sensor_msgs/msg/NavSatFix", 10, "gps_link", sanity=chk_navsat),
        Spec("/gps/vel", "geometry_msgs/msg/TwistWithCovarianceStamped", 10, sanity=chk_twist_cov),
        Spec("/gps/heading", "sensor_msgs/msg/Imu", 10, sanity=chk_imu,
             optional="only with gnss.heading = dual_antenna", kwargs={"heading_only": True}),
        Spec(f"{cam}/color/image_raw", "sensor_msgs/msg/Image", 15, "camera_color_optical_frame",
             camera=True, sanity=chk_image, kwargs={"encoding": "rgb8"}),
        Spec(f"{cam}/color/image_raw/compressed", "sensor_msgs/msg/CompressedImage", 15,
             "camera_color_optical_frame", camera=True, sanity=chk_compressed),
        Spec(f"{cam}/color/camera_info", "sensor_msgs/msg/CameraInfo", 15,
             "camera_color_optical_frame", camera=True, sanity=chk_caminfo),
        Spec(f"{cam}/depth/image_rect_raw", "sensor_msgs/msg/Image", 15, "camera_depth_optical_frame",
             camera=True, sanity=chk_image, kwargs={"encoding": "16UC1"}),
        Spec(f"{cam}/depth/camera_info", "sensor_msgs/msg/CameraInfo", 15,
             "camera_depth_optical_frame", camera=True, sanity=chk_caminfo),
        Spec(f"{cam}/aligned_depth_to_color/image_raw", "sensor_msgs/msg/Image", 15,
             "camera_color_optical_frame", camera=True, sanity=chk_image, kwargs={"encoding": "16UC1"}),
        Spec(f"{cam}/depth/color/points", "sensor_msgs/msg/PointCloud2", 5, camera=True,
             sanity=chk_points, optional="off by default"),
    ]
    # NOTE: INTERFACES.md v0.1 says /webcam/{N}/..., which is not a legal ROS 2 name (a token may
    # not start with a digit). docs/ROS_SIDE.md proposes /webcam_{N}/... (same as the frame names).
    for n in range(3):
        s.append(Spec(f"/webcam_{n}/image_raw/compressed", "sensor_msgs/msg/CompressedImage", 20,
                      f"webcam_{n}_optical_frame", camera=True, sanity=chk_compressed))
        s.append(Spec(f"/webcam_{n}/camera_info", "sensor_msgs/msg/CameraInfo", 20,
                      f"webcam_{n}_optical_frame", camera=True, sanity=chk_caminfo))
    s += [
        Spec("/sim/ground_truth/odom", "nav_msgs/msg/Odometry", 50, "map", "base_link", sanity=chk_odom),
        Spec("/sim/ground_truth/fix", "sensor_msgs/msg/NavSatFix", 10, "gps_link", sanity=chk_navsat),
        Spec("/sim/referee/state", "std_msgs/msg/String", 2, sanity=chk_json),
        Spec("roverGPSData", "std_msgs/msg/Float32MultiArray", 10, sanity=chk_legacy_gps),
    ]
    if no_cameras:
        for sp in s:
            if sp.camera:
                sp.optional = "--no-cameras"
    return s


TF_CHECKS = [
    ("base_link", "camera_color_optical_frame", "robot_state_publisher (URDF static frames)"),
    ("base_link", "fl_wheel_link", "robot_state_publisher + /joint_states"),
    ("odom", "base_link", "sim wheel odometry TF (tf.publish_odom)"),
]


# ------------------------------------------------------------------ helpers
def measured_rate(times: List[float]) -> Optional[float]:
    """Rate from receive/stamp times, ignoring the first message (latched / startup)."""
    t = times[1:] if len(times) > 3 else times
    if len(t) < 3:
        return None
    span = t[-1] - t[0]
    return (len(t) - 1) / span if span > 0 else None


def rate_verdict(expected: Optional[float], times: List[float], window: float) -> Tuple[str, str]:
    if expected is None:
        return PASS, f"{len(times)} msgs"
    r = measured_rate(times)
    if r is None:
        if expected * window < 3:
            return WARN, f"{len(times)} msgs (window too short for {expected:g} Hz)"
        return FAIL, f"only {len(times)} msgs in {window:.1f} s (exp {expected:g} Hz)"
    ok = abs(r - expected) <= RATE_TOL * expected
    return (PASS if ok else FAIL), f"{r:.1f}/{expected:g} Hz"


def worst(levels) -> str:
    for lv in (FAIL, WARN, PASS, SKIP):
        if lv in levels:
            return lv
    return PASS


def colour(level: str, text: str, enable: bool) -> str:
    if not enable:
        return text
    c = {PASS: "32", WARN: "33", FAIL: "31", SKIP: "90"}.get(level, "0")
    return f"\033[{c}m{text}\033[0m"


def print_table(rows, use_colour):
    headers = ("RESULT", "TOPIC / CHECK", "TYPE", "RATE", "FRAME", "DETAILS")
    widths = [6, 44, 32, 16, 30, 0]
    line = "  ".join(h.ljust(w) if w else h for h, w in zip(headers, widths))
    print(line)
    print("-" * min(len(line) + 40, 180))
    for r in rows:
        cells = [r["result"], r["topic"], r["type"].replace("/msg/", "/"), r["rate"], r["frame"], r["details"]]
        txt = "  ".join(str(c)[:w].ljust(w) if w else str(c) for c, w in zip(cells, widths))
        print(colour(r["result"], txt, use_colour))


# ------------------------------------------------------------------ main logic
def run(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="sim_check", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--clock-timeout", type=float, default=20.0, help="seconds to wait for /clock")
    ap.add_argument("--duration", type=float, default=5.0, help="measurement window, sim seconds")
    ap.add_argument("--no-cameras", action="store_true", help="camera topics may be absent (-physics-only)")
    ap.add_argument("--drive", action="store_true", help="also drive forward and check odometry")
    ap.add_argument("--speed", type=float, default=0.5, help="--drive speed, m/s")
    ap.add_argument("--drive-time", type=float, default=4.0, help="--drive duration, sim seconds")
    ap.add_argument("--drive-tol", type=float, default=0.30, help="--drive distance tolerance (fraction)")
    ap.add_argument("--odom-tol", type=float, default=0.20, help="/odom/wheels vs ground truth tolerance")
    ap.add_argument("--strict", action="store_true", help="treat WARN as FAIL")
    ap.add_argument("--json", metavar="PATH", help="write the report as JSON")
    ap.add_argument("--no-color", action="store_true")
    args, ros_args = ap.parse_known_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=["sim_check"] + ros_args)
    node = Node("sim_check", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    use_colour = sys.stdout.isatty() and not args.no_color
    rows = []

    def spin_for(wall_s):
        end = time.monotonic() + wall_s
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def sim_now():
        return node.get_clock().now().nanoseconds * 1e-9

    # 1. /clock
    from rosgraph_msgs.msg import Clock
    clock_msgs = []
    node.create_subscription(Clock, "/clock", lambda m: clock_msgs.append(m),
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
    print(f"[sim_check] waiting up to {args.clock_timeout:.0f} s for /clock ...", flush=True)
    t0 = time.monotonic()
    while not clock_msgs and time.monotonic() - t0 < args.clock_timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not clock_msgs:
        print(colour(FAIL, "FAIL: no /clock. Is Unity running and connected to the ROS-TCP-Endpoint "
                     "(port 10000)? Check `ros/sim logs ros` for 'Connection from'.", use_colour))
        node.destroy_node()
        rclpy.shutdown()
        return 2
    print("[sim_check] /clock OK, discovering topics ...", flush=True)
    spin_for(2.0)

    graph = dict(node.get_topic_names_and_types())
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    ctx = {}
    stats = {}
    all_specs = specs(args.no_cameras)

    def make_cb(sp):
        st = stats[sp.topic]

        def cb(msg):
            hdr = getattr(msg, "header", None)
            t = None
            if hdr is not None and (hdr.stamp.sec or hdr.stamp.nanosec):
                t = hdr.stamp.sec + hdr.stamp.nanosec * 1e-9
                st["frames"].add(hdr.frame_id)
                st["lag"] = sim_now() - t
            if t is None:
                t = sim_now()
            st["times"].append(t)
            st["last"] = msg
            if sp.child is not None:
                st["children"].add(getattr(msg, "child_frame_id", ""))
        return cb

    for sp in all_specs:
        name = sp.topic if sp.topic.startswith("/") else "/" + sp.topic
        stats[sp.topic] = {"times": [], "frames": set(), "children": set(), "last": None,
                           "lag": None, "types": graph.get(name, [])}
        if not graph.get(name):
            continue
        if sp.type not in graph[name]:
            continue  # reported as a type FAIL below
        pubs = node.get_publishers_info_by_topic(name)
        best_effort = any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in pubs)
        latched = bool(pubs) and all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                                     for p in pubs)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)
        node.create_subscription(get_message(sp.type), name, make_cb(sp), qos)

    # 2. measurement window (sim time, with a wall-clock cap)
    print(f"[sim_check] measuring for {args.duration:.1f} sim seconds ...", flush=True)
    start = sim_now()
    wall_cap = time.monotonic() + args.duration * 4 + 10
    while sim_now() - start < args.duration and time.monotonic() < wall_cap:
        rclpy.spin_once(node, timeout_sec=0.02)
    window = max(sim_now() - start, 1e-3)
    if window < args.duration * 0.9:
        print(colour(WARN, f"[sim_check] sim time advanced only {window:.2f} s "
                     f"(sim slower than real time or paused)", use_colour))

    # sanity needs the datum, so check the scenario first
    order = sorted(all_specs, key=lambda sp: sp.topic != "/sim/scenario/info")
    for sp in order:
        st = stats[sp.topic]
        row = {"topic": sp.topic, "type": sp.type, "rate": "-", "frame": "-", "details": ""}
        if not st["types"]:
            if sp.optional:
                row.update(result=SKIP, details=f"not published ({sp.optional})")
            else:
                row.update(result=FAIL, details="not published")
            rows.append(row)
            continue
        if sp.type not in st["types"]:
            row.update(result=FAIL, details=f"type is {', '.join(st['types'])}")
            rows.append(row)
            continue
        if not st["times"]:
            if sp.optional:
                row.update(result=SKIP, details=f"no messages ({sp.optional})")
            else:
                row.update(result=FAIL, details="advertised but no messages received")
            rows.append(row)
            continue
        levels, details = [], []
        lv, rate_txt = rate_verdict(sp.rate, st["times"], window)
        levels.append(lv)
        row["rate"] = rate_txt
        if sp.frame is not None:
            frames = sorted(st["frames"]) or ["(no header stamp)"]
            row["frame"] = ",".join(frames)
            if st["frames"] != {sp.frame}:
                levels.append(FAIL)
                details.append(f"frame_id {frames}, expected '{sp.frame}'")
        elif st["frames"]:
            row["frame"] = ",".join(sorted(st["frames"]))
        if sp.child is not None and st["children"] != {sp.child}:
            levels.append(FAIL)
            details.append(f"child_frame_id {sorted(st['children'])}, expected '{sp.child}'")
        if st["lag"] is not None and abs(st["lag"]) > 0.5:
            levels.append(WARN)
            details.append(f"stamp is {st['lag']:+.2f} s from /clock")
        if sp.sanity is not None:
            for ilv, txt in sp.sanity(st["last"], ctx, **sp.kwargs):
                levels.append(ilv)
                details.append(txt)
        row.update(result=worst(levels), details="; ".join(details) or "ok")
        rows.append(row)

    # 3. TF
    from rclpy.time import Time
    for parent, child, who in TF_CHECKS:
        row = {"topic": f"TF {parent} -> {child}", "type": "tf2", "rate": "-", "frame": "-"}
        try:
            tf_buffer.lookup_transform(parent, child, Time())
            row.update(result=PASS, details="ok")
        except Exception as e:  # tf2 exceptions
            row.update(result=FAIL, details=f"lookup failed ({who}): {str(e).splitlines()[0][:80]}")
        rows.append(row)

    # 4. optional drive test
    if args.drive:
        rows.extend(drive_test(node, stats, args, sim_now, spin_for))

    print()
    print_table(rows, use_colour)
    counts = {lv: sum(1 for r in rows if r["result"] == lv) for lv in (PASS, WARN, FAIL, SKIP)}
    failed = counts[FAIL] > 0 or (args.strict and counts[WARN] > 0)
    summary = (f"\n{'FAIL' if failed else 'PASS'}: {counts[PASS]} pass, {counts[WARN]} warn, "
               f"{counts[FAIL]} fail, {counts[SKIP]} skip  (window {window:.1f} sim s)")
    print(colour(FAIL if failed else PASS, summary, use_colour))
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump({"result": FAIL if failed else PASS, "counts": counts, "rows": rows,
                       "window_sim_s": window}, f, indent=2)
    node.destroy_node()
    rclpy.shutdown()
    return 1 if failed else 0


def body_displacement(p0, p1) -> Tuple[float, float]:
    """Displacement p0 -> p1 (geometry_msgs/Pose) expressed in p0's body frame: (forward, left)."""
    from rover_sim_tools.geom import pose_from_msg

    d = (pose_from_msg(p0).inverse() * pose_from_msg(p1)).t
    return d[0], d[1]


def drive_test(node, stats, args, sim_now, spin_for):
    from geometry_msgs.msg import Twist

    rows = []
    name = f"DRIVE {args.speed:g} m/s x {args.drive_time:g} s"
    gt, wo = stats["/sim/ground_truth/odom"], stats["/odom/wheels"]
    if gt["last"] is None or wo["last"] is None:
        return [{"topic": name, "type": "-", "rate": "-", "frame": "-", "result": FAIL,
                 "details": "needs /sim/ground_truth/odom and /odom/wheels"}]
    pub = node.create_publisher(Twist, "/cmd_vel", 10)
    print(f"[sim_check] driving forward {args.speed} m/s for {args.drive_time} sim s ...", flush=True)
    spin_for(0.5)
    gt0, wo0 = gt["last"].pose.pose, wo["last"].pose.pose
    cmd = Twist()
    cmd.linear.x = float(args.speed)
    t_start = sim_now()
    wall_cap = time.monotonic() + args.drive_time * 4 + 10
    next_pub = 0.0
    while sim_now() - t_start < args.drive_time and time.monotonic() < wall_cap:
        if time.monotonic() >= next_pub:
            pub.publish(cmd)
            next_pub = time.monotonic() + 0.05
        spin_for(0.01)
    stop = Twist()
    t_stop = sim_now()
    while sim_now() - t_stop < 1.5 and time.monotonic() < wall_cap + 5:
        pub.publish(stop)
        spin_for(0.05)
    gt1, wo1 = gt["last"].pose.pose, wo["last"].pose.pose
    fwd, left = body_displacement(gt0, gt1)
    wfwd, wleft = body_displacement(wo0, wo1)
    expected = args.speed * args.drive_time
    d_gt = math.hypot(fwd, left)
    d_wo = math.hypot(wfwd, wleft)
    ok = abs(fwd - expected) <= args.drive_tol * expected and abs(left) <= 0.25 * expected
    rows.append({"topic": name, "type": "/sim/ground_truth/odom", "rate": "-", "frame": "map",
                 "result": PASS if ok else FAIL,
                 "details": f"true motion {fwd:+.2f} m forward, {left:+.2f} m left "
                            f"(expected ~{expected:.2f} m +-{args.drive_tol:.0%})"})
    agree = d_gt > 0.05 and abs(d_wo - d_gt) <= args.odom_tol * d_gt and wfwd > 0
    rows.append({"topic": "DRIVE /odom/wheels vs truth", "type": "/odom/wheels", "rate": "-",
                 "frame": "odom", "result": PASS if agree else FAIL,
                 "details": f"wheel odom {d_wo:.2f} m (fwd {wfwd:+.2f}), truth {d_gt:.2f} m "
                            f"(tolerance {args.odom_tol:.0%})"})
    return rows


def main(argv=None):
    sys.exit(run(argv))


if __name__ == "__main__":
    main()
