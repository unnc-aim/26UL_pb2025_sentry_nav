#!/usr/bin/env python3
"""Single-pass RMSim slalom with physical RC and ordered map gates."""
from collections import deque
import argparse
import math
from pathlib import Path
import sys
import time
import yaml

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)
from starting_zone_localizer import StartingZoneSpec
from field_alignment import planar, stationary, delta
from geometry_msgs.msg import TwistStamped
from action_msgs.msg import GoalStatus
from custom_msgs.msg import ReadDJIRC
from ament_index_python.packages import get_package_share_directory
from example_interfaces.msg import Float32
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

try:
    from universal_controller.msg import UnifiedInput
except ImportError:
    UnifiedInput = None


def _parse_bool(val):
    if isinstance(val, bool):
        return val
    s = str(val).strip().lower()
    if s in ("1", "true", "t", "yes", "y", "on"):
        return True
    if s in ("0", "false", "f", "no", "n", "off"):
        return False
    raise argparse.ArgumentTypeError(f"Invalid bool: {val!r}")


def _yaw_to_quat(yaw_rad: float):
    half = 0.5 * yaw_rad
    return 0.0, 0.0, math.sin(half), math.cos(half)


def _opt_float(item: dict, key: str):
    val = item.get(key)
    return None if val is None else float(val)


def load_slalom_waypoints(semantics_path: Path):
    data = yaml.safe_load(semantics_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Invalid YAML in {semantics_path}")
    course = data.get("slalom_course")
    if not isinstance(course, dict) or not course.get("waypoints"):
        raise ValueError(f"No slalom_course.waypoints found in {semantics_path}")
    wps = []
    for item in course["waypoints"]:
        wps.append(
            {
                "name": str(item.get("name", f"wp_{len(wps) + 1}")),
                "x": float(item["x"]),
                "y": float(item["y"]),
                "yaw": _opt_float(item, "yaw"),
                "pass_radius": float(item.get("pass_radius", 0.75)),
                "min_x": _opt_float(item, "min_x"),
                "max_x": _opt_float(item, "max_x"),
                "min_y": _opt_float(item, "min_y"),
                "max_y": _opt_float(item, "max_y"),
            }
        )
    return str(course.get("name", semantics_path.stem)), wps


def waypoint_passed(wp: dict, rx: float, ry: float) -> bool:
    """Return True when robot pose (rx, ry) satisfies waypoint's pass gate."""
    if math.hypot(rx - wp["x"], ry - wp["y"]) > wp["pass_radius"]:
        return False
    if wp["min_x"] is not None and rx < wp["min_x"]:
        return False
    if wp["max_x"] is not None and rx > wp["max_x"]:
        return False
    if wp["min_y"] is not None and ry < wp["min_y"]:
        return False
    if wp["max_y"] is not None and ry > wp["max_y"]:
        return False
    return True


def build_pose_list(node: Node, full_wps, start_idx: int, end_idx: int):
    """Build PoseStamped list for full_wps[start_idx:end_idx] with smooth headings."""
    poses = []
    stamp = node.get_clock().now().to_msg()
    n_total = len(full_wps)
    for i in range(start_idx, end_idx):
        wp = full_wps[i]
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = stamp
        pose.pose.position.x = wp["x"]
        pose.pose.position.y = wp["y"]
        pose.pose.position.z = 0.0
        if wp["yaw"] is not None:
            yaw = float(wp["yaw"])
        elif i + 1 < n_total:
            yaw = math.atan2(
                full_wps[i + 1]["y"] - wp["y"], full_wps[i + 1]["x"] - wp["x"]
            )
        elif i > 0:
            yaw = math.atan2(
                wp["y"] - full_wps[i - 1]["y"], wp["x"] - full_wps[i - 1]["x"]
            )
        else:
            yaw = 0.0
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        poses.append(pose)
    return poses


def stationary_window(samples):
    """Stationary despite noisy individual finite differences, after goal success only."""
    if len(samples) < 11 or samples[-1][0] - samples[0][0] < 0.60:
        return False
    if any(not math.isfinite(z) for p in samples for z in p):
        return False
    t, x, y, u, v, speed, cmd = zip(*samples)
    if any(not 0 < b - a <= 0.12 for a, b in zip(t, t[1:])):
        return False
    return (
        max(cmd) < 0.01
        and max(speed) < 0.20
        and math.hypot(x[-1] - x[0], y[-1] - y[0]) < 0.018
        and math.hypot(sum(u), sum(v)) / len(u) < 0.04
        and math.hypot(max(x) - min(x), max(y) - min(y)) < 0.035
    )


def approach_skip(wps, pose):
    if len(wps) < 2 or wps[0]["name"] != "approach_SE" or wps[1]["name"] != "SE_1":
        return 0
    return int(pose[1] <= wps[0]["y"])


class SlalomAssessmentRunner(Node):
    def __init__(self, args):
        super().__init__("rmul_slalom_assessment_runner")
        self.args = args
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.motion_signals = {
            "raw": (math.nan, math.nan, 0),
            "smooth": (math.nan, math.nan, 0),
        }
        self.measured_xy = (math.nan, math.nan)
        for label, topic in (
            ("raw", "cmd_vel_controller"),
            ("smooth", "cmd_vel_nav2_result"),
        ):
            self.create_subscription(
                Twist,
                topic,
                lambda m, k=label: self._cmd_sample(k, m),
                qos_profile_sensor_data,
            )

        self.nav_client = ActionClient(
            self, NavigateThroughPoses, "navigate_through_poses"
        )
        self.bt_state_client = self.create_client(GetState, "bt_navigator/get_state")
        self.speed_limit_pub = self.create_publisher(SpeedLimit, "speed_limit", 10)
        self.spin_pub = self.create_publisher(Float32, "cmd_spin", 10)

        self.start_mono = time.monotonic()
        self.loc_ready = False
        self.loc_probe_last_mono = 0.0
        self.amcl_cov = None
        self.amcl_stamp_mono = 0.0
        self.odom_ns = 0
        self.yaw_rate = 0.0
        self.tf_age = math.inf
        self.odom_speed = 0.0
        self.odom_stamp_mono = 0.0
        self.rc_inputs = {}
        self.rc_stamps = {}
        self.ndj_switches = None
        self.ndj_seen_at = 0.0
        self.create_subscription(
            ReadDJIRC,
            "/ecat/sn4653115/app1/read",
            self._ndj_switch,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        self.create_subscription(
            Bool, "acceptance/localization_ready", self._cb_loc_ready, 10
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "amcl_pose",
            self._cb_amcl_pose,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(
            Odometry, "odometry", self._cb_odom, qos_profile_sensor_data
        )

        if UnifiedInput is not None:
            for src_name, topic in (
                ("vtm", "/universal_controller/input/vtm"),
                ("ndj", "/universal_controller/input/ndj"),
            ):
                self.create_subscription(
                    UnifiedInput,
                    topic,
                    lambda msg, s=src_name: self._cb_rc(s, msg),
                    qos_profile_sensor_data,
                )

        # Only this relay owns /cmd_vel. Until a verified goal is accepted
        # the Hub gets a fresh zero instead of falling back to NDJ spin.
        self.drive_enabled = False
        self.released_at = 0
        self.last_forwarded = 0.0
        self.static_poses = deque()
        self.still = False
        self.still_pub = self.create_publisher(Bool, "field/start_stationary", 1)
        self.velocity_out = self.create_publisher(TwistStamped, "cmd_vel", 1)
        self.create_subscription(
            TwistStamped, "field/velocity_candidate", self._relay, 1
        )
        self.create_timer(0.025, self._guard_tick)
        self.get_logger().info("[FIELD] 等待左上右中；定位和等待发车期间保持零底盘指令")

    def _stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "gimbal_yaw"
        self.velocity_out.publish(msg)

    def _selected(self):
        fresh, conn, estop, enabled, source = self.active_rc_state()
        return fresh and conn and not estop and enabled and source == "ndj"

    def _guard_tick(self):
        now = time.monotonic()
        if self.drive_enabled:
            if (
                not self._selected()
                or not self.motion_fresh()
                or not self.loc_ready
                or now - self.last_forwarded > 0.08
            ):
                self._stop()
            return
        self._stop()
        try:
            if (
                not self.motion_fresh()
                or not self._selected()
                or self.odom_speed > 0.25
            ):
                raise ValueError("not stationary or not selected")
            tf = self.tf_buffer.lookup_transform("odom", "base_footprint", Time())
            t = Time.from_msg(tf.header.stamp).nanoseconds
            if not -0.05 <= (self.get_clock().now().nanoseconds - t) * 1.0e-9 < 0.20:
                raise ValueError("stale base")
            sample = (t * 1.0e-9, planar(tf))
            if not self.static_poses or sample[0] > self.static_poses[-1][0]:
                self.static_poses.append(sample)
            while self.static_poses and sample[0] - self.static_poses[0][0] > 0.8:
                self.static_poses.popleft()
        except Exception:
            self.static_poses.clear()
        self.still = stationary(self.static_poses)
        self.still_pub.publish(Bool(data=self.still))

    def _relay(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds - t) * 1.0e-9
        v = msg.twist
        if (
            not self.drive_enabled
            or not self._selected()
            or not self.motion_fresh()
            or not self.loc_ready
            or self.get_map_pose() is None
            or msg.header.frame_id != "gimbal_yaw"
            or t < self.released_at
            or not -0.01 <= age < 0.10
            or not math.isfinite(v.linear.x + v.linear.y + v.angular.z)
            or abs(v.angular.z) > 1.0e-5
        ):
            self._stop()
            return
        self.velocity_out.publish(msg)
        self.last_forwarded = time.monotonic()

    def _disarm(self):
        self.drive_enabled = False
        self.still = False
        self.static_poses.clear()
        if rclpy.ok():
            self._stop()

    def wait_until_manual(self):
        self._disarm()
        if not rclpy.ok():
            return
        warned = False
        while rclpy.ok():
            raw = self.ndj_switches
            if (
                raw is None
                or raw.online != 1
                or raw.left_switch != 1
                or time.monotonic() - self.ndj_seen_at > 0.2
            ):
                break
            if not warned:
                self.get_logger().info("[FIELD] 任务结束，保持零速。左拨杆回中或急停后退出")
                warned = True
            rclpy.spin_once(self, timeout_sec=0.02)

    def _cmd_sample(self, label, msg):
        self.motion_signals[label] = (
            msg.linear.x,
            msg.linear.y,
            self.get_clock().now().nanoseconds,
        )

    def _cb_loc_ready(self, msg: Bool):
        self.loc_probe_last_mono = time.monotonic()
        self.loc_ready = bool(msg.data)

    def _cb_amcl_pose(self, msg: PoseWithCovarianceStamped):
        age = (
            self.get_clock().now().nanoseconds
            - Time.from_msg(msg.header.stamp).nanoseconds
        ) * 1e-9
        if not -0.05 <= age < 5.0:
            self.amcl_cov = None
            return
        cov = msg.pose.covariance
        self.amcl_cov = (float(cov[0]), float(cov[7]), float(cov[35]))
        self.amcl_stamp_mono = time.monotonic() - max(0.0, age)

    def _cb_odom(self, msg: Odometry):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        twist = msg.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        if (
            msg.header.frame_id != "odom"
            or msg.child_frame_id != "gimbal_yaw"
            or (not math.isfinite(speed) or not math.isfinite(twist.angular.z))
        ):
            self.odom_stamp_mono = 0.0
            return
        if stamp <= self.odom_ns:
            return
        self.odom_ns = stamp
        # Rotate child-frame odometry at its sample stamp into the same axes as Nav2.
        q = msg.pose.pose.orientation
        angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(angle), math.sin(angle)
        self.measured_xy = (
            twist.linear.x * c - twist.linear.y * s,
            twist.linear.x * s + twist.linear.y * c,
        )
        self.odom_speed = speed
        self.yaw_rate = twist.angular.z
        self.odom_stamp_mono = time.monotonic()

    def odom_age(self):
        return (self.get_clock().now().nanoseconds - self.odom_ns) * 1e-9

    def motion_fresh(self):
        return (
            self.odom_ns > 0
            and -0.05 <= self.odom_age() < 0.25
            and time.monotonic() - self.odom_stamp_mono < 0.25
        )

    def _cb_rc(self, src_name: str, msg):
        if (
            src_name in self.rc_inputs
            and Time.from_msg(msg.header.stamp).nanoseconds
            <= (Time.from_msg(self.rc_inputs[src_name].header.stamp).nanoseconds)
            and not msg.emergency_stop
            and msg.connected
            and msg.navigation_enabled
        ):
            return
        self.rc_inputs[src_name] = msg
        self.rc_stamps[src_name] = time.monotonic()

    def get_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
            self.tf_age = (
                self.get_clock().now().nanoseconds
                - Time.from_msg(tf.header.stamp).nanoseconds
            ) * 1e-9
            if not -0.05 <= self.tf_age < 0.25:
                return None
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )
            return (t.x, t.y, yaw) if math.isfinite(t.x + t.y + yaw) else None
        except Exception:
            return None

    def is_bt_navigator_active(self) -> bool:
        if not self.bt_state_client.service_is_ready():
            return False
        fut = self.bt_state_client.call_async(GetState.Request())
        deadline = time.monotonic() + 1.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not fut.done() or fut.result() is None:
            return False
        return fut.result().current_state.id == State.PRIMARY_STATE_ACTIVE

    def _ndj_switch(self, msg):
        # NDJInterpreter maps raw 1 to UP and raw 3 to MID.
        self.ndj_switches = msg
        self.ndj_seen_at = time.monotonic()

    def switch_permitted(self):
        raw = self.ndj_switches
        if raw is None or time.monotonic() - self.ndj_seen_at >= 0.20:
            return False
        age = (
            self.get_clock().now().nanoseconds
            - Time.from_msg(raw.header.stamp).nanoseconds
        ) * 1e-9
        return (
            raw.online == 1
            and -0.05 <= age < 0.20
            and raw.left_switch == 1
            and raw.right_switch == 3
        )

    def is_localized(self) -> bool:
        # Only accept the explicit, scan-checked AMCL initialization event.
        # An old pose or a low covariance alone may not arm this task.
        return bool(
            self.loc_probe_last_mono
            and self.loc_ready
            and self.get_map_pose() is not None
            and self.motion_fresh()
        )

    def in_start_side(self):
        pose = self.get_map_pose()
        return (
            pose is not None
            and all(math.isfinite(q) for q in pose)
            and self.start_zone.contains_footprint(pose[0], pose[1])
        )

    def active_rc_state(self):
        """Return (fresh, connected, estop, nav_enabled, source_name)."""
        now = time.monotonic()
        for src in ("vtm", "ndj"):
            msg = self.rc_inputs.get(src)
            if msg is None:
                continue
            age = (
                self.get_clock().now().nanoseconds
                - Time.from_msg(msg.header.stamp).nanoseconds
            ) * 1e-9
            if (
                -0.05 <= age < 0.5
                and (now - self.rc_stamps.get(src, 0.0)) < 0.5
                and msg.connected
            ):
                return (
                    True,
                    True,
                    bool(msg.emergency_stop),
                    bool(msg.navigation_enabled)
                    and src == "ndj"
                    and self.switch_permitted(),
                    src,
                )
        return False, False, True, False, "none"

    def publish_limits(self):
        lim = SpeedLimit()
        lim.header.stamp = self.get_clock().now().to_msg()
        lim.percentage = False
        lim.speed_limit = float(max(0.0, self.args.speed_limit))
        self.speed_limit_pub.publish(lim)

        spin = Float32()
        spin.data = float(self.args.spin_speed)
        self.spin_pub.publish(spin)

    def _cancel_goal(self, goal_handle):
        if goal_handle is None:
            return
        try:
            cancel_future = goal_handle.cancel_goal_async()
            t_c = time.monotonic()
            while (
                rclpy.ok()
                and not cancel_future.done()
                and (time.monotonic() - t_c) < 2.0
            ):
                rclpy.spin_once(self, timeout_sec=0.02)
        except Exception:
            pass

    def _startup_status(self):
        raw = self.ndj_switches
        if raw is None or time.monotonic() - self.ndj_seen_at >= .20 or raw.online != 1:
            return "[FIELD] 等待 NDJ 遥控器连接或刷新，请保持车辆静止"
        names = {1: "上", 3: "中", 2: "下"}
        gear = f"左{names.get(raw.left_switch, '?')}右{names.get(raw.right_switch, '?')}"
        if raw.left_switch != 1 or raw.right_switch != 3:
            return (f"[FIELD] 当前{gear}，未发车。确认场地安全后拨左上右中，"
                    "保持静止，重定位成功后会自动发车")
        if not self._selected():
            return f"[FIELD] 当前{gear}，等待遥控器仲裁确认导航档，请检查急停、连接和控制源"
        if not self.motion_fresh():
            return "[FIELD] 左上右中已收到，等待新鲜的里程计数据"
        if not self.still:
            return "[FIELD] 左上右中已收到，等待底盘静止及有效 TF（至少 0.6 秒）"
        if not self.loc_ready:
            return "[FIELD] 底盘已静止，等待三帧激光匹配和 AMCL 定位确认"
        if self.get_map_pose() is None:
            return "[FIELD] 定位已确认，等待 map 到底盘的 TF 更新"
        return "[FIELD] 定位已确认，等待 Nav2 激活"


    def run(self) -> int:
        course_name, wps = load_slalom_waypoints(Path(self.args.semantics_file))
        metadata = yaml.safe_load(Path(self.args.semantics_file).read_text())
        if metadata.get("map_id") != "field_20261223_235945":
            raise ValueError("Wrong site map for this runner")
        zone_path = (
            Path(self.args.semantics_file).parent / metadata["starting_zones_file"]
        )
        self.start_zone = StartingZoneSpec.from_json_file(
            zone_path, metadata["default_team"]
        )
        if self.start_zone.map_id != metadata["map_id"]:
            raise ValueError("start zone / course mismatch")
        if not self.args.wait_for_rc or not self.args.wait_for_localization:
            raise ValueError(
                "The RC and localization gates are required for this field"
            )
        bt_path = Path(self.args.bt_xml)
        if not bt_path.is_file():
            self.get_logger().error(f"[SLALOM] BT XML not found: {bt_path}")
            return 1

        if len(wps) < 2 or not all(
            math.isfinite(w[k]) for w in wps for k in ("x", "y", "pass_radius")
        ):
            raise ValueError("Invalid course")

        speed_desc = (
            "FULL (4.5 m/s)"
            if self.args.speed_limit <= 0.0
            else f"{self.args.speed_limit:.2f} m/s"
        )
        self.get_logger().info(
            f"[SLALOM] 准备就绪: course={course_name} ({len(wps)} waypoints, continuous), "
            f"speed_limit={speed_desc}, spin={self.args.spin_speed:.2f} rad/s"
        )

        # 1. Wait for Nav2 action server AND bt_navigator ACTIVE lifecycle state
        self.get_logger().info(self._startup_status())
        last_log = 0.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.nav_client.server_is_ready() and self.is_bt_navigator_active():
                break
            if time.monotonic() - last_log > 2.0:
                self.get_logger().info(self._startup_status())
                last_log = time.monotonic()
        if not rclpy.ok():
            return 130
        self.get_logger().info("[SLALOM] Nav2 bt_navigator 已激活！")

        # 2. Wait for AMCL localization lock
        if self.args.wait_for_localization:
            last_log = 0.0
            while rclpy.ok() and not self.is_localized():
                rclpy.spin_once(self, timeout_sec=0.05)
                if time.monotonic() - last_log > 2.0:
                    self.get_logger().info(self._startup_status())
                    last_log = time.monotonic()
            if not rclpy.ok():
                return 130

        pose = self.get_map_pose()
        if pose is not None:
            self.get_logger().info(
                f"[SLALOM] 定位已锁定: x={pose[0]:.2f}, y={pose[1]:.2f}, yaw={pose[2]:.2f} rad"
            )

        # 3. Wait for physical RC navigation gate (debounced 0.3s)
        if self.args.wait_for_rc:
            if UnifiedInput is None:
                self.get_logger().error(
                    "[SLALOM] 无法导入 universal_controller.msg.UnifiedInput"
                )
                return 1
            last_log = 0.0
            ready_since = None
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                fresh, conn, estop, nav_on, src = self.active_rc_state()
                if (
                    fresh
                    and conn
                    and (not estop)
                    and nav_on
                    and self.still
                    and self.in_start_side()
                    and self.motion_fresh()
                    and (not self.args.wait_for_localization or self.is_localized())
                ):
                    if ready_since is None:
                        ready_since = time.monotonic()
                    elif time.monotonic() - ready_since >= 0.3:
                        self.get_logger().info(f"[SLALOM] 遥控器 ({src}) 已进入导航档，开始自动绕桩！")
                        break
                else:
                    ready_since = None
                    if time.monotonic() - last_log > 2.0:
                        self.get_logger().info(
                            f"[SLALOM] 定位已就绪，须在右侧起跑区内，NDJ【左上+右中】稳定 0.3 s 后自动开跑 "
                            f"(in_start_side={self.in_start_side()} src={src}, connected={conn}, estop={estop}, nav={nav_on})..."
                        )
                        last_log = time.monotonic()
            if not rclpy.ok():
                return 130

        if (
            not self.still
            or not self.in_start_side()
            or not self.switch_permitted()
            or not self.is_localized()
        ):
            self.get_logger().error("[SLALOM] 起步前定位失效，未发送导航任务")
            return 4
        # A car that starts farther down the approach straight must not
        # reverse toward the old setup point. Never remove a post waypoint.
        launch_pose = self.get_map_pose()
        if launch_pose is None or not self.start_zone.contains_footprint(
            *launch_pose[:2]
        ):
            return 4
        prefix = approach_skip(wps, launch_pose)
        if prefix:
            self.get_logger().info("[SLALOM] 已到接近点前方，从第一根桩的入口开始")
        return self._drive(wps[prefix:], bt_path)

    def _restart_clear(self, grid):
        """Require a fresh local map and clearance outside the swept body."""
        m = grid.metadata
        stamp = Time.from_msg(grid.header.stamp)
        dt = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1.0e-9
        if (
            not -0.05 <= dt < 0.25
            or grid.header.frame_id != "odom"
            or not 0 < m.resolution <= 0.10
            or abs(m.origin.orientation.z) > 1e-5
            or len(grid.data) != m.size_x * m.size_y
        ):
            return False
        try:
            tf = self.tf_buffer.lookup_transform("odom", "gimbal_yaw_fake", Time())
        except Exception:
            return False
        age = (
            self.get_clock().now().nanoseconds
            - Time.from_msg(tf.header.stamp).nanoseconds
        ) * 1.0e-9
        if not -0.05 <= age < 0.25:
            return False
        x = tf.transform.translation.x - m.origin.position.x
        y = tf.transform.translation.y - m.origin.position.y
        # Re-arming only: require a clear margin during the stopped grid check.
        margin = 0.46
        step = m.resolution
        for iy in range(
            math.floor((y - margin) / step), math.floor((y + margin) / step) + 1
        ):
            for ix in range(
                math.floor((x - margin) / step), math.floor((x + margin) / step) + 1
            ):
                if not (0 <= ix < m.size_x and 0 <= iy < m.size_y):
                    return False
                dx = max(0.0, abs((ix + 0.5) * step - x) - step / 2)
                dy = max(0.0, abs((iy + 0.5) * step - y) - step / 2)
                if (
                    math.hypot(dx, dy) <= margin
                    and grid.data[iy * m.size_x + ix] >= 254
                ):
                    return False
        return True

    def _drive(self, wps, bt_path):
        # One continuous goal, with one bounded retry after a stationary abort.
        local_grid = self.create_client(GetCostmap, "local_costmap/get_costmap")
        recheck = None
        retried = False
        samples = deque()
        goal = NavigateThroughPoses.Goal()
        goal.poses = build_pose_list(self, wps, 0, len(wps))
        goal.behavior_tree = str(bt_path)
        log = self.get_logger()
        begin = time.monotonic()
        dispatched = begin
        peak = 0.0
        moving = None
        stopped = None
        last_idx = len(wps) - 1
        idx = 0
        handle = pending = result = None
        rc_source = self.active_rc_state()[-1] if self.args.wait_for_rc else None
        csv_path = Path(self.args.log_dir) / "slalom_last_run.csv"
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        log.info(f"[SLALOM] 轨迹记录 {csv_path}")
        last_sample = 0.0
        last_report = 0.0
        with csv_path.open("w", encoding="utf-8") as trace:
            trace.write(
                "t_sec,x,y,yaw,speed,idx,target,odom_age,tf_age,yaw_rate,stamp_ns,vx_odom,vy_odom,raw_vx,raw_vy,raw_rx_ns,smooth_vx,smooth_vy,smooth_rx_ns\n"
            )
            try:
                while rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.01)
                    now = time.monotonic()
                    if rc_source is not None:
                        fresh, conn, estop, enabled, src = self.active_rc_state()
                        if (
                            not (fresh and conn and enabled and src == rc_source)
                            or estop
                        ):
                            log.error("[SLALOM] 遥控器断开、换源、急停或退出导航档，取消任务")
                            return 3
                    if now - begin > self.args.timeout:
                        log.error("[SLALOM] 任务超时")
                        return 2
                    pose = self.get_map_pose()
                    if (
                        pose is None
                        or not self.motion_fresh()
                        or (
                            self.args.wait_for_localization
                            and self.loc_probe_last_mono
                            and not self.loc_ready
                        )
                    ):
                        log.error("[SLALOM] 定位、TF 或里程计无效，取消任务")
                        return 4
                    rx, ry, yaw = pose
                    if recheck is not None:
                        if now - recheck_start > 0.5 or self.odom_speed > 0.2:
                            log.error("[SLALOM] 停车复查超时或车仍在移动，保持停止")
                            return 7
                        if not recheck.done():
                            continue
                        reply = recheck.result()
                        if not reply or not self._restart_clear(reply.map):
                            log.error("[SLALOM] 车身附近有障碍或代价地图失效，禁止自动重试")
                            return 7
                        log.warn(f"[SLALOM] REPLAN 从未通过的 {wps[idx]['name']} 重新规划一次")
                        goal.poses = build_pose_list(self, wps, idx, len(wps))
                        handle = pending = result = recheck = None
                        samples.clear()
                    if pending is None:
                        if not retried and (
                            not self.in_start_side() or not self.is_localized()
                        ):
                            log.error("[FIELD] 起点或重定位条件失效，拒绝发车")
                            return 4
                        dispatched = now
                        self.publish_limits()
                        pending = self.nav_client.send_goal_async(goal)
                    if handle is None and pending.done():
                        handle = pending.result()
                        if not handle or not handle.accepted:
                            log.error("[SLALOM] Nav2 拒绝本次路线")
                            return 1
                        result = handle.get_result_async()
                        if (
                            not self._selected()
                            or not self.is_localized()
                            or (
                                not retried
                                and (not self.still or not self.in_start_side())
                            )
                        ):
                            log.error("[FIELD] 发车时状态无效，保持零速")
                            return 4
                        self.released_at = self.get_clock().now().nanoseconds
                        self.drive_enabled = True
                    if handle is None and now - dispatched > 2.0:
                        log.error("[SLALOM] Nav2 未确认请求")
                        return 1
                    peak = max(peak, self.odom_speed)
                    if moving is None and self.odom_speed > 0.08:
                        moving = now
                    while idx < last_idx and waypoint_passed(wps[idx], rx, ry):
                        log.info(
                            f"[SLALOM] 通过 #{idx+1}/{len(wps)} {wps[idx]['name']} "
                            f"at ({rx:.2f},{ry:.2f}) t={now-begin:.2f}s v={self.odom_speed:.2f}"
                        )
                        idx += 1
                    wp = wps[idx]
                    dist = math.hypot(rx - wp["x"], ry - wp["y"])
                    if (
                        idx < last_idx
                        and dist > wp["pass_radius"]
                        and waypoint_passed(wps[idx + 1], rx, ry)
                    ):
                        log.error(f"[SLALOM] 漏过 {wp['name']}，终止本轮")
                        return 5
                    if now - last_sample >= 0.02:
                        trace.write(
                            f"{now-begin:.4f},{rx:.4f},{ry:.4f},{yaw:.4f},{self.odom_speed:.3f},"
                            f"{idx},{wp['name']},{self.odom_age():.4f},{self.tf_age:.4f},"
                            f"{self.yaw_rate:.4f},{self.odom_ns},"
                            + ",".join(
                                map(
                                    str,
                                    (
                                        *self.measured_xy,
                                        *self.motion_signals["raw"],
                                        *self.motion_signals["smooth"],
                                    ),
                                )
                            )
                            + "\n"
                        )
                        trace.flush()
                        samples.append((now, rx, ry, self.odom_speed))
                        while samples and now - samples[0][0] > 1.5:
                            samples.popleft()
                        last_sample = now
                    if now - last_report >= 1.0:
                        log.info(
                            f"[SLALOM] {now-begin:.2f}s {wp['name']} ({rx:.2f},{ry:.2f}) "
                            f"v={self.odom_speed:.2f} odom_ms={self.odom_age()*1000:.0f} "
                            f"tf_ms={self.tf_age*1000:.0f}"
                        )
                        last_report = now
                    if result is None or not result.done():
                        continue
                    if self.drive_enabled:
                        self._disarm()
                    response = result.result()
                    if (
                        response
                        and response.status == GoalStatus.STATUS_ABORTED
                        and not retried
                        and stopped is None
                        and moving is not None
                        and now - dispatched >= 5.8
                        and samples
                        and now - samples[0][0] > 1.0
                        and all(
                            math.hypot(a - rx, b - ry) < 0.09 and v < 0.25
                            for _, a, b, v in samples
                        )
                        and local_grid.service_is_ready()
                    ):
                        retried = True
                        recheck_start = now
                        recheck = local_grid.call_async(GetCostmap.Request())
                        continue
                    if (
                        not response
                        or response.status != GoalStatus.STATUS_SUCCEEDED
                        or idx != last_idx
                    ):
                        log.error(f"[SLALOM] 导航结束但未通过全部检查，当前目标 {wp['name']}")
                        return 1
                    if stopped is None:
                        stopped = now
                        quiet_from = None
                        settle = deque()
                    sample_t = self.odom_ns * 1e-9
                    if not settle or sample_t > settle[-1][0]:
                        cmd = max(
                            math.hypot(a, b) for a, b, _ in self.motion_signals.values()
                        )
                        settle.append(
                            (sample_t, rx, ry, *self.measured_xy, self.odom_speed, cmd)
                        )
                        while sample_t - settle[0][0] > 0.72:
                            settle.popleft()
                    if self.odom_speed <= 0.05:
                        if quiet_from is None:
                            quiet_from = self.odom_ns
                    else:
                        quiet_from = None
                    quiet = (
                        quiet_from is not None
                        and self.odom_ns - quiet_from >= 200_000_000
                    )
                    if (quiet and settle[-1][-1] < 0.01) or stationary_window(settle):
                        if dist > 0.12 or moving is None:
                            log.error(f"[SLALOM] 停车未达标，终点误差 {dist:.3f} m")
                            return 6
                        mode = "连续低速" if quiet else "位置与速度窗口"
                        log.info(
                            f"[SLALOM] 全部通过，起动到确认停稳 {now-moving:.2f} s，"
                            f"峰值 {peak:.2f} m/s，终点误差 {dist:.3f} m，确认依据 {mode}"
                        )
                        return 0
                    if now - stopped > 2.0:
                        log.error("[SLALOM] 未能确认停稳")
                        return 6
                return 130
            finally:
                self._disarm()
                if rclpy.ok():
                    if pending is not None and handle is None:
                        until = time.monotonic() + 1.0
                        while not pending.done() and time.monotonic() < until:
                            rclpy.spin_once(self, timeout_sec=0.01)
                        if pending.done():
                            handle = pending.result()
                    if (
                        handle is not None
                        and handle.accepted
                        and (result is None or not result.done())
                    ):
                        self._cancel_goal(handle)
                    self.spin_pub.publish(Float32(data=0.0))


def main():
    share_dir = Path(get_package_share_directory("pb2025_nav_bringup"))
    parser = argparse.ArgumentParser(
        description="Run RMUL 2027 6m x 1m slalom via RMSim Nav2"
    )
    parser.add_argument(
        "--semantics-file",
        default=str(share_dir / "map/reality/field_20261223_235945/field_20261223_235945.semantics.yaml"),  # [2027-01-02] 按图分目录
        help="Path to <world>.semantics.yaml containing slalom_course.waypoints",
    )
    parser.add_argument(
        "--bt-xml",
        default=str(share_dir / "behavior_trees/slalom_through_poses.xml"),
        help="Behavior tree XML for NavigateThroughPoses",
    )
    parser.add_argument(
        "--speed-limit",
        type=float,
        default=0.0,
        help="Optional Nav2 speed cap in m/s (0.0 = full 4.5 m/s RMSim speed)",
    )
    parser.add_argument(
        "--spin-speed",
        type=float,
        default=0.0,
        help="Optional /cmd_spin rad/s during slalom (default 0.0)",
    )
    parser.add_argument(
        "--log-dir",
        default=str(
            Path.home()
            / "sentry_ws/log/slalom"
            / (time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns()}")
        ),
    )
    parser.add_argument("--wait-for-rc", type=_parse_bool, default=True)
    parser.add_argument("--wait-for-localization", type=_parse_bool, default=True)
    parser.add_argument("--timeout", type=float, default=120.0)
    args, ros_args = parser.parse_known_args()

    if not all(
        map(math.isfinite, (args.speed_limit, args.spin_speed, args.timeout))
    ) or (args.speed_limit < 0 or args.timeout <= 0):
        parser.error("Invalid speed, spin or timeout")

    rclpy.init(args=ros_args)
    node = SlalomAssessmentRunner(args)
    rc = 1
    try:
        rc = node.run()
        node.wait_until_manual()
    except KeyboardInterrupt:
        rc = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
