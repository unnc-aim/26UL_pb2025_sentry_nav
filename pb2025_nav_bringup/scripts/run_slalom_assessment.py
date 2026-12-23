#!/usr/bin/env python3
"""RMUL 2027 Complete-Form 6m x 1m S-Curve Slalom Runner (via official RMSim Nav2).

Waits for bt_navigator ACTIVE, AMCL localization lock (acceptance/localization_ready
or converged standalone AMCL), and physical RC navigation mode, then dispatches a
monotonic rolling-horizon window [wps[idx : idx + window_size]] to
/navigate_through_poses using ClearancePlanner and PredictivePursuit with live
Mid-360 obstacle avoidance.

Rolling-horizon gating ensures:
1. Active Nav2 paths stay local (3 waypoints ahead, ~6-9 m), avoiding far-away
   route rejections and preventing premature braking at intermediate waypoints.
2. Each waypoint advances strictly monotonically once its geometric pass gate
   (distance + optional outer-post half-plane constraints) is satisfied, so the
   robot never oscillates back to an already-passed leg and never skips a post.
3. Seamless Nav2 BtActionServer in-place goal preemption preserves
   PredictivePursuit's velocity ramp without stopping between segments.
"""
import argparse
import math
from pathlib import Path
import sys
import time
import yaml

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from example_interfaces.msg import Float32
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.msg import SpeedLimit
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
        wps.append({
            "name": str(item.get("name", f"wp_{len(wps) + 1}")),
            "x": float(item["x"]),
            "y": float(item["y"]),
            "yaw": _opt_float(item, "yaw"),
            "pass_radius": float(item.get("pass_radius", 0.75)),
            "min_x": _opt_float(item, "min_x"),
            "max_x": _opt_float(item, "max_x"),
            "min_y": _opt_float(item, "min_y"),
            "max_y": _opt_float(item, "max_y"),
            "window": int(item["window"]) if item.get("window") is not None else None,
        })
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
            yaw = math.atan2(full_wps[i + 1]["y"] - wp["y"], full_wps[i + 1]["x"] - wp["x"])
        elif i > 0:
            yaw = math.atan2(wp["y"] - full_wps[i - 1]["y"], wp["x"] - full_wps[i - 1]["x"])
        else:
            yaw = 0.0
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        poses.append(pose)
    return poses


class SlalomAssessmentRunner(Node):
    def __init__(self, args):
        super().__init__("rmul_slalom_assessment_runner")
        self.args = args
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.bt_state_client = self.create_client(GetState, "bt_navigator/get_state")
        self.speed_limit_pub = self.create_publisher(SpeedLimit, "speed_limit", 10)
        self.spin_pub = self.create_publisher(Float32, "cmd_spin", 10)

        self.start_mono = time.monotonic()
        self.loc_ready = False
        self.loc_probe_last_mono = 0.0
        self.amcl_cov = None
        self.amcl_stamp_mono = 0.0
        self.odom_speed = 0.0
        self.odom_stamp_mono = 0.0
        self.rc_inputs = {}
        self.rc_stamps = {}

        self.create_subscription(Bool, "acceptance/localization_ready", self._cb_loc_ready, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "amcl_pose", self._cb_amcl_pose,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(Odometry, "odometry", self._cb_odom, qos_profile_sensor_data)

        if UnifiedInput is not None:
            for src_name, topic in (
                ("vtm", "/universal_controller/input/vtm"),
                ("ndj", "/universal_controller/input/ndj"),
            ):
                self.create_subscription(
                    UnifiedInput, topic,
                    lambda msg, s=src_name: self._cb_rc(s, msg),
                    qos_profile_sensor_data,
                )

    def _cb_loc_ready(self, msg: Bool):
        self.loc_probe_last_mono = time.monotonic()
        if msg.data:
            self.loc_ready = True

    def _cb_amcl_pose(self, msg: PoseWithCovarianceStamped):
        cov = msg.pose.covariance
        self.amcl_cov = (float(cov[0]), float(cov[7]), float(cov[35]))
        self.amcl_stamp_mono = time.monotonic()

    def _cb_odom(self, msg: Odometry):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.odom_speed = math.hypot(vx, vy)
        self.odom_stamp_mono = time.monotonic()

    def _cb_rc(self, src_name: str, msg):
        self.rc_inputs[src_name] = msg
        self.rc_stamps[src_name] = time.monotonic()

    def get_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return t.x, t.y, yaw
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

    def is_localized(self) -> bool:
        pose = self.get_map_pose()
        if pose is None:
            return False
        if self.loc_ready:
            return True
        now = time.monotonic()
        probe_active = self.loc_probe_last_mono > 0.0 and (now - self.loc_probe_last_mono) < 5.0
        if probe_active:
            return False
        if (now - self.start_mono) >= 3.0 and self.amcl_cov is not None and (now - self.amcl_stamp_mono) < 5.0:
            cx, cy, cyaw = self.amcl_cov
            if cx < 0.08 and cy < 0.08 and cyaw < 0.12:
                return True
        return False

    def active_rc_state(self):
        """Return (fresh, connected, estop, nav_enabled, source_name)."""
        now = time.monotonic()
        for src in ("vtm", "ndj"):
            msg = self.rc_inputs.get(src)
            if msg is not None and (now - self.rc_stamps.get(src, 0.0)) < 0.5 and msg.connected:
                return True, True, bool(msg.emergency_stop), bool(msg.navigation_enabled), src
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
            while rclpy.ok() and not cancel_future.done() and (time.monotonic() - t_c) < 2.0:
                rclpy.spin_once(self, timeout_sec=0.02)
        except Exception:
            pass

    def run(self) -> int:
        course_name, wps = load_slalom_waypoints(Path(self.args.semantics_file))
        bt_path = Path(self.args.bt_xml)
        if not bt_path.is_file():
            self.get_logger().error(f"[SLALOM] BT XML not found: {bt_path}")
            return 1

        win_default = max(1, int(self.args.window_size))
        speed_desc = "FULL (4.5 m/s)" if self.args.speed_limit <= 0.0 else f"{self.args.speed_limit:.2f} m/s"
        self.get_logger().info(
            f"[SLALOM] 准备就绪: course={course_name} ({len(wps)} waypoints, window={win_default}), "
            f"speed_limit={speed_desc}, spin={self.args.spin_speed:.2f} rad/s"
        )

        # 1. Wait for Nav2 action server AND bt_navigator ACTIVE lifecycle state
        self.get_logger().info("[SLALOM] 等待 Nav2 bt_navigator 激活上线...")
        last_log = 0.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.nav_client.wait_for_server(timeout_sec=0.2) and self.is_bt_navigator_active():
                break
            if time.monotonic() - last_log > 2.0:
                self.get_logger().info("[SLALOM] 等待 Nav2 生命周期节点激活 (bt_navigator)...")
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
                    self.get_logger().info("[SLALOM] 等待 AMCL / correlative_2d 定位锁定...")
                    last_log = time.monotonic()
            if not rclpy.ok():
                return 130

        pose = self.get_map_pose()
        if pose is not None:
            self.get_logger().info(
                f"[SLALOM] 定位已锁定: x={pose[0]:.2f}, y={pose[1]:.2f}, yaw={pose[2]:.2f} rad"
            )

        for _ in range(3):
            self.publish_limits()
            rclpy.spin_once(self, timeout_sec=0.05)

        # 3. Wait for physical RC navigation gate (debounced 0.3s)
        if self.args.wait_for_rc:
            if UnifiedInput is None:
                self.get_logger().error("[SLALOM] 无法导入 universal_controller.msg.UnifiedInput")
                return 1
            last_log = 0.0
            ready_since = None
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                fresh, conn, estop, nav_on, src = self.active_rc_state()
                if fresh and conn and (not estop) and nav_on:
                    if ready_since is None:
                        ready_since = time.monotonic()
                    elif time.monotonic() - ready_since >= 0.3:
                        self.get_logger().info(f"[SLALOM] 遥控器 ({src}) 已进入导航档，开始自动绕桩！")
                        break
                else:
                    ready_since = None
                    if time.monotonic() - last_log > 2.0:
                        self.get_logger().info(
                            f"[SLALOM] 定位已就绪，请将遥控器拨到【左上+右中/右上】自动开跑 "
                            f"(当前: src={src}, connected={conn}, estop={estop}, nav={nav_on})..."
                        )
                        last_log = time.monotonic()
            if not rclpy.ok():
                return 130

        # 4. Monotonic rolling-horizon dispatcher
        last_idx = len(wps) - 1
        idx = 0

        def _desired_win(i: int) -> int:
            w = wps[i].get("window")
            return max(1, int(w)) if w is not None else win_default

        cur_win = _desired_win(0)

        active_goal_handle = None
        active_result_future = None
        active_sent_range = None  # (start_idx, end_idx)

        pending_send_future = None
        pending_range = None
        next_dispatch_mono = 0.0
        abort_retries = 0
        reject_retries = 0

        def _dispatch_window(start_i: int, win_sz: int):
            nonlocal pending_send_future, pending_range
            end_i = min(len(wps), start_i + max(1, win_sz))
            goal_msg = NavigateThroughPoses.Goal()
            goal_msg.poses = build_pose_list(self, wps, start_i, end_i)
            goal_msg.behavior_tree = str(bt_path)
            self.publish_limits()
            pending_send_future = self.nav_client.send_goal_async(goal_msg)
            pending_range = (start_i, end_i)
            names = " -> ".join(wps[k]["name"] for k in range(start_i, end_i))
            self.get_logger().info(
                f"[SLALOM] 窗口更新 [{start_i + 1}..{end_i}/{len(wps)}]: {names}"
            )

        # Initial goal dispatch (wait up to 5 attempts if bt_navigator briefly rejects)
        t_dispatch = time.monotonic()
        t_move_start = None
        peak_speed = 0.0
        last_status_log = 0.0
        last_csv_log = 0.0
        aborted_by_rc = False
        final_status = GoalStatus.STATUS_UNKNOWN

        csv_f = None
        evt_f = None
        try:
            csv_f = open("/tmp/slalom_last_run.csv", "w", encoding="utf-8")
            csv_f.write("t_sec,x,y,yaw,speed,idx,target\n")
            evt_f = open("/tmp/slalom_last_run_events.log", "w", encoding="utf-8")
            evt_f.write(f"START course={course_name} window={win_default} speed_limit={self.args.speed_limit}\n")
            evt_f.flush()
        except Exception:
            csv_f = None
            evt_f = None

        def _log_evt(msg: str):
            if evt_f is not None:
                try:
                    evt_f.write(f"{time.monotonic() - t_dispatch:6.2f}s {msg}\n")
                    evt_f.flush()
                except Exception:
                    pass

        _dispatch_window(idx, cur_win)
        _log_evt(f"DISPATCH idx={idx} win={cur_win} target={wps[idx]['name']}")

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            now = time.monotonic()

            if self.odom_speed > peak_speed:
                peak_speed = self.odom_speed
            if t_move_start is None and self.odom_speed > 0.08:
                t_move_start = now

            # (a) Immediate physical RC safety check
            if self.args.wait_for_rc:
                fresh, conn, estop, nav_on, src = self.active_rc_state()
                if (not fresh) or (not conn) or estop or (not nav_on):
                    self.get_logger().warn(
                        f"[SLALOM] 遥控器退出导航档或触发急停 (src={src}, estop={estop}, nav={nav_on})，立即取消导航任务！"
                    )
                    self._cancel_goal(active_goal_handle)
                    _log_evt(f"RC_ABORT src={src} estop={estop} nav={nav_on}")
                    aborted_by_rc = True
                    break

            # (b) Timeout check
            if now - t_dispatch > self.args.timeout:
                self.get_logger().error(f"[SLALOM] 超过 {self.args.timeout:.0f}s 超时，取消任务！")
                self._cancel_goal(active_goal_handle)
                return 2

            # (c) Harvest pending goal send response (in-place preemption on bt_navigator)
            if pending_send_future is not None and pending_send_future.done():
                gh = pending_send_future.result()
                sent_r = pending_range
                pending_send_future = None
                pending_range = None
                if gh is not None and gh.accepted:
                    active_goal_handle = gh
                    active_result_future = gh.get_result_async()
                    active_sent_range = sent_r
                    reject_retries = 0
                else:
                    reject_retries += 1
                    self.get_logger().warn(
                        f"[SLALOM] 目标窗口 {sent_r} 被 Nav2 拒绝 (第 {reject_retries}/5 次)..."
                    )
                    if reject_retries >= 5:
                        self.get_logger().error("[SLALOM] Nav2 连续拒绝目标，中止任务！")
                        final_status = GoalStatus.STATUS_ABORTED
                        break
                    next_dispatch_mono = now + 0.4

            # (d) Strictly monotonic waypoint pass-gate check (never skips terminal finish)
            pose = self.get_map_pose()
            if pose is not None and idx < last_idx:
                rx, ry, _ = pose
                advanced = False
                while idx < last_idx and waypoint_passed(wps[idx], rx, ry):
                    passed_wp = wps[idx]
                    elapsed = now - (t_move_start or t_dispatch)
                    self.get_logger().info(
                        f"[SLALOM] 通过 #{idx + 1}/{len(wps)} {passed_wp['name']} "
                        f"at ({rx:.2f}, {ry:.2f}) | t={elapsed:.2f}s | v={self.odom_speed:.2f} m/s"
                    )
                    _log_evt(f"PASS #{idx + 1} {passed_wp['name']} at ({rx:.2f},{ry:.2f}) v={self.odom_speed:.2f}")
                    idx += 1
                    cur_win = _desired_win(idx)
                    abort_retries = 0
                    advanced = True
                if advanced and pending_send_future is None:
                    _dispatch_window(idx, cur_win)

            # (e) Handle active goal completion / transient abort
            if active_result_future is not None and active_result_future.done():
                res = active_result_future.result()
                status = res.status if res is not None else GoalStatus.STATUS_UNKNOWN
                sent_r = active_sent_range
                active_goal_handle = None
                active_result_future = None
                active_sent_range = None

                # Ignore stale result if a newer preemption goal is in flight or cursor already advanced
                if pending_send_future is not None or (sent_r is not None and sent_r[0] != idx):
                    continue

                if status == GoalStatus.STATUS_SUCCEEDED:
                    # Course complete only when terminal finish was reached (all prior gates passed)
                    if idx >= last_idx and sent_r is not None and sent_r[1] >= len(wps):
                        final_status = GoalStatus.STATUS_SUCCEEDED
                        break
                    # Early window completion (e.g., robot reached end of short window): advance monotonically
                    if idx < last_idx:
                        self.get_logger().info(
                            f"[SLALOM] 当前窗口完成，推进到 #{idx + 2}/{len(wps)} ({wps[idx + 1]['name']})"
                        )
                        idx += 1
                        cur_win = _desired_win(idx)
                        abort_retries = 0
                        _dispatch_window(idx, cur_win)
                    else:
                        final_status = GoalStatus.STATUS_SUCCEEDED
                        break
                elif status == GoalStatus.STATUS_CANCELED:
                    # Usually superseded; if we still have work and nothing pending, re-dispatch
                    if idx <= last_idx and now >= next_dispatch_mono:
                        _dispatch_window(idx, cur_win)
                else:
                    abort_retries += 1
                    if abort_retries <= 4:
                        # Shrink window on retry so ClearancePlanner plans a shorter immediate segment
                        cur_win = max(1, cur_win - 1)
                        self.get_logger().warn(
                            f"[SLALOM] 窗口 {sent_r} 异常结束 (status={status})，"
                            f"收缩窗口至 {cur_win} 并第 {abort_retries}/4 次重发..."
                        )
                        next_dispatch_mono = now + 0.2
                    else:
                        self.get_logger().error(
                            f"[SLALOM] 连续 {abort_retries} 次规划/跟踪失败 (status={status})，中止任务！"
                        )
                        final_status = status
                        break

            # (f) Delayed retry dispatch (non-blocking so RC check stays 50 Hz)
            if (
                pending_send_future is None
                and active_goal_handle is None
                and now >= next_dispatch_mono
            ):
                _dispatch_window(idx, cur_win)
            elif (
                pending_send_future is None
                and active_sent_range is not None
                and active_sent_range[0] != idx
                and now >= next_dispatch_mono
            ):
                _dispatch_window(idx, cur_win)

            # (g) Telemetry CSV sample (~15 Hz) & periodic status log
            if csv_f is not None and pose is not None and (now - last_csv_log) >= 0.065:
                try:
                    csv_f.write(f"{now - t_dispatch:.3f},{pose[0]:.4f},{pose[1]:.4f},{pose[2]:.4f},{self.odom_speed:.3f},{idx},{wps[idx]['name']}\n")
                    csv_f.flush()
                except Exception:
                    pass
                last_csv_log = now

            if now - last_status_log > 1.0:
                elapsed = now - (t_move_start or t_dispatch)
                p_str = f"({pose[0]:.2f}, {pose[1]:.2f})" if pose else "(?)"
                target_wp = wps[idx]
                d_cur = math.hypot(pose[0] - target_wp["x"], pose[1] - target_wp["y"]) if pose else -1.0
                self.get_logger().info(
                    f"[SLALOM] 运行中 {elapsed:5.2f}s | pos={p_str} | v={self.odom_speed:.2f} m/s "
                    f"(peak={peak_speed:.2f}) | 目标=#{idx + 1}/{len(wps)} {target_wp['name']} (d={d_cur:.2f}m)"
                )
                last_status_log = now

        for fobj in (csv_f, evt_f):
            if fobj is not None:
                try:
                    fobj.close()
                except Exception:
                    pass

        if aborted_by_rc:
            return 3

        t_stop_wait = time.monotonic()
        while rclpy.ok() and self.odom_speed > 0.05 and (time.monotonic() - t_stop_wait) < 2.0:
            rclpy.spin_once(self, timeout_sec=0.02)
        t_finish = time.monotonic()

        total_from_move = t_finish - (t_move_start or t_dispatch)
        total_from_cmd = t_finish - t_dispatch
        final_pose = self.get_map_pose()
        fp_str = f"({final_pose[0]:.2f}, {final_pose[1]:.2f})" if final_pose else "(?)"

        if final_status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(
                f"[SLALOM] 绕桩完成！起动→完全停稳耗时: {total_from_move:.2f} s "
                f"(发令→停稳: {total_from_cmd:.2f} s) | 最高线速度: {peak_speed:.2f} m/s | 终点: {fp_str}"
            )
            return 0
        self.get_logger().error(
            f"[SLALOM] 绕桩未成功结束 (status={final_status}) | 已耗时 {total_from_move:.2f} s | 位置: {fp_str}"
        )
        return 1


def main():
    share_dir = Path(get_package_share_directory("pb2025_nav_bringup"))
    parser = argparse.ArgumentParser(description="Run RMUL 2027 6m x 1m slalom via RMSim Nav2")
    parser.add_argument(
        "--semantics-file",
        default=str(share_dir / "map/reality/slalom_6m_20261222.semantics.yaml"),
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
        "--window-size",
        type=int,
        default=2,
        help="Number of lookahead waypoints sent per NavigateThroughPoses rolling window (default 2, avoids >90 deg inward corner cutting)",
    )
    parser.add_argument("--wait-for-rc", type=_parse_bool, default=True)
    parser.add_argument("--wait-for-localization", type=_parse_bool, default=True)
    parser.add_argument("--timeout", type=float, default=120.0)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = SlalomAssessmentRunner(args)
    rc = 1
    try:
        rc = node.run()
    except KeyboardInterrupt:
        rc = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
