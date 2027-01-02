# Copyright 2026 RMSim contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS 2 Humble: isolated Nav2 smoke test. No motor, chassis, or robot launch."""
from pathlib import Path
import os
import subprocess
import signal
import sys
import time
import math
import struct
from nav2_msgs.srv import GetCostmap
from sensor_msgs.msg import PointCloud2, PointField
import yaml
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.action import ActionClient
from rclpy.action.graph import get_action_names_and_types
from rclpy.qos import QoSProfile, DurabilityPolicy
from lifecycle_msgs.srv import ChangeState
from rcl_interfaces.srv import GetParameters
from nav2_msgs.action import ComputePathToPose, FollowPath, BackUp
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from tf2_msgs.msg import TFMessage


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def main():
    check(
        os.getenv("ROS_LOCALHOST_ONLY") == "1" and os.getenv("ROS_DOMAIN_ID") == "193",
        "Only run in the isolated validation domain",
    )
    root = Path(sys.argv[1]).resolve()
    for pkg in (
        "pb_nav2_plugins",
        "pb_omni_pid_pursuit_controller",
        "pb2025_nav_bringup",
    ):
        check(
            Path(get_package_prefix(pkg)).resolve() == root / pkg,
            "Wrong overlay: " + pkg,
        )
    profile = sys.argv[3] if len(sys.argv) > 3 else "nav2_params_rmsim.yaml"
    # [2027-01-02] 已清理旧版 nav2_params.yaml / nav2_params_fast_3p0.yaml，仅保留现行 RMSim 配置
    check(
        profile in ("nav2_params_rmsim.yaml",),
        "unexpected profile",
    )
    stock = profile != "nav2_params_rmsim.yaml"
    config = (
        Path(get_package_share_directory("pb2025_nav_bringup"))
        / "config/reality"
        / profile
    )
    cfg = yaml.safe_load(config.read_text().replace("<robot_namespace>", ""))
    ns = "/nav_test_" + str(os.getpid())
    out = Path(sys.argv[2]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    param = out / "nodes.yaml"
    cfg = {
        k: cfg[k]
        for k in (
            "planner_server",
            "global_costmap",
            "local_costmap",
            "controller_server",
            "behavior_server",
            "velocity_smoother",
        )
    }
    for key in ("global_costmap", "local_costmap"):
        cm = cfg[key][key]["ros__parameters"]
        cm["static_layer"]["map_topic"] = ns + "/map"
        for layer in ("intensity_voxel_layer", "confirmed_near_layer"):
            if layer in cm:
                src = cm[layer]["observation_sources"]
                cm[layer][src]["topic"] = (
                    ns + "/" + cm[layer][src]["topic"].split("/")[-1]
                )
    ctrl = cfg["controller_server"]["ros__parameters"]
    goal_tol = ctrl["general_goal_checker"]["xy_goal_tolerance"]
    cap = ctrl["FollowPath"]["v_linear_max"]
    if not stock:
        check(cap == 4.5 and goal_tol == 0.08, "RMSim match limits changed")
        check(ctrl["controller_frequency"] == 50.0, "controller frequency")
        check(
            cfg["velocity_smoother"]["ros__parameters"]["smoothing_frequency"] == 200.0,
            "smoothing frequency",
        )
    param.write_text(yaml.safe_dump(cfg))
    rclpy.init()
    node = rclpy.create_node("fixture", namespace=ns)
    children = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OccupancyGrid, "map", qos)
    tf = node.create_publisher(TFMessage, "frames", 10)
    od = node.create_publisher(Odometry, "odom_data", 10)
    data = OccupancyGrid()
    data.header.frame_id = "map"
    # The long straight needs free space beyond both the goal and the brake sweep.
    data.info.width, data.info.height = 640, 160
    data.info.resolution = 0.05
    data.info.origin.position.x = data.info.origin.position.y = -4.0
    data.info.origin.orientation.w = 1.0
    data.data = [0] * (data.info.width * data.info.height)
    data.header.stamp = node.get_clock().now().to_msg()
    pub.publish(data)
    state = Odometry()
    state.header.frame_id = "odom"
    state.child_frame_id = "gimbal_yaw"
    state.pose.pose.orientation.w = 1.0
    msgs = []
    for parent, child in [
        ("map", "odom"),
        ("odom", "gimbal_yaw_fake"),
        ("gimbal_yaw_fake", "gimbal_yaw"),
        ("gimbal_yaw", "front_mid360"),
    ]:
        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.child_frame_id = child
        msg.transform.rotation.w = 1.0
        msgs.append(msg)
    # Optional kinematic fixture, integrated entirely in this process.
    moving = False
    smoothed = []
    node.create_subscription(Twist, "smoothed", smoothed.append, 100)

    def tick():
        now = node.get_clock().now().to_msg()
        if moving and smoothed:
            cmd = smoothed[-1]
            pose = msgs[1].transform.translation
            pose.x += cmd.linear.x * 0.02
            pose.y += cmd.linear.y * 0.02
            state.pose.pose.position.x = pose.x
            state.pose.pose.position.y = pose.y
            state.twist.twist.linear.x = cmd.linear.x
            state.twist.twist.linear.y = cmd.linear.y
        for msg in msgs:
            msg.header.stamp = now
        tf.publish(TFMessage(transforms=msgs))
        state.header.stamp = now
        od.publish(state)

    node.create_timer(0.02, tick)
    near_pub = node.create_publisher(PointCloud2, "terrain_map", 10)
    outputs = {"controller_server": [], "behavior_server": []}
    for key in outputs:
        node.create_subscription(Twist, "sink_" + key, outputs[key].append, 50)

    def spin(until, timeout, detail):
        end = time.monotonic() + timeout
        while not until() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            for key, proc in children:
                check(proc.poll() is None, key + " terminated")
        check(until(), detail)

    def pause(dt):
        end = time.monotonic() + dt
        spin(lambda: time.monotonic() >= end, dt + 1.0, "wait")

    def wait(future, timeout=8.0):
        spin(future.done, timeout, "future timeout")
        return future.result()

    def transition(name, target):
        client = node.create_client(ChangeState, "/" + name + "/change_state")
        spin(client.service_is_ready, 8.0, name + " service unavailable")
        # Humble DDS discovery may see the request reader before the response writer.
        pause(0.2)
        req = ChangeState.Request()
        req.transition.id = target
        check(
            wait(client.call_async(req), 12.0).success,
            f"{name} failed transition {target}",
        )

    def action(kind, name, goal):
        available = dict(get_action_names_and_types(node))
        bare = "/" + name.split("/")[-1]
        if name not in available and bare in available:
            name = bare
        print("Action", name, sorted(available), flush=True)
        client = ActionClient(node, kind, name)
        spin(client.server_is_ready, 4.0, name + " unavailable")
        handle = wait(client.send_goal_async(goal))
        check(handle.accepted, name + " rejected")
        return client, handle

    def stop(handle):
        wait(handle.cancel_goal_async())
        result = wait(handle.get_result_async())
        check(result.status == 5, "cancel result " + str(result.status))

    try:
        pause(0.4)
        check(
            not [v for v in node.get_node_names() if v != "fixture"], "domain not empty"
        )
        for package, key, library in [
            ("nav2_planner", "planner_server", "libpb_clearance_planner.so"),
            ("nav2_controller", "controller_server", "libpredictive_pursuit.so"),
            (
                "nav2_behaviors",
                "behavior_server",
                "libpb_back_up_frees_space_behavior.so",
            ),
        ]:
            args = [
                str(Path(get_package_prefix(package)) / "lib" / package / key),
                "--ros-args",
                "--params-file",
                str(param),
            ]
            for old, new in [
                ("cmd_vel", "sink_" + key),
                ("/tf", "frames"),
                ("/tf_static", "statics"),
                ("odometry", "odom_data"),
                ("/map", "map"),
            ]:
                args.extend(["-r", old + ":=" + ns + "/" + new])
            for name in ("follow_path", "backup", "compute_path_to_pose"):
                args.extend(["-r", name + ":=" + ns + "/" + name])
            with (out / (key + ".log")).open("w") as log:
                proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
            children.append((key, proc))
            transition(key, 1)
            transition(key, 3)
            loaded = Path(f"/proc/{proc.pid}/maps").read_text()
            if stock:
                expected = {
                    "planner_server": "libnav2_theta_star_planner.so",
                    "controller_server": "libpb_omni_pid_pursuit_controller.so",
                    "behavior_server": "libnav2_back_up_behavior.so",
                }
                library = expected[key]
                check(library in loaded, "missing stock plugin " + key)
            else:
                check(
                    any(
                        library in line and str(root.parent) in line
                        for line in loaded.splitlines()
                    ),
                    "wrong plugin " + key,
                )
            if key == "planner_server":
                check("libpb_navigation_layers.so" in loaded, "unexpected voxel layer")
            check(
                not node.get_publishers_info_by_topic("/cmd_vel"), "unisolated output"
            )
            if key in outputs:
                check(
                    not node.get_subscriptions_info_by_topic(ns + "/sink_" + key)
                    or all(
                        v.node_name == "fixture"
                        for v in node.get_subscriptions_info_by_topic(
                            ns + "/sink_" + key
                        )
                    ),
                    "unexpected velocity subscriber",
                )
            print("ACTIVE", key, library, flush=True)
        if not stock:
            # Run the normal Humble smoother with an isolated input and output.
            exe = (
                Path(get_package_prefix("nav2_velocity_smoother"))
                / "lib/nav2_velocity_smoother/velocity_smoother"
            )
            args = [
                str(exe),
                "--ros-args",
                "--params-file",
                str(param),
                "-r",
                "cmd_vel:=" + ns + "/sink_controller_server",
                "-r",
                "cmd_vel_smoothed:=" + ns + "/smoothed",
                "-r",
                "odometry:=" + ns + "/odom_data",
            ]
            with (out / "velocity_smoother.log").open("w") as log:
                proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
            children.append(("velocity_smoother", proc))
            transition("velocity_smoother", 1)
            transition("velocity_smoother", 3)
            check(
                not node.get_publishers_info_by_topic("/cmd_vel_smoothed"),
                "unisolated smoother",
            )
            check(
                all(
                    i.node_name == "fixture"
                    for i in node.get_subscriptions_info_by_topic(ns + "/smoothed")
                ),
                "unexpected subscriber",
            )
            for key, fields in {
                "controller_server": {
                    "FollowPath.v_linear_max": 4.5,
                    "controller_frequency": 50.0,
                    "FollowPath.linear_acceleration": 4.3,
                    "FollowPath.tracking_deceleration": 4.5,
                    "FollowPath.linear_jerk": 16.0,
                    "FollowPath.path_lateral_acceleration": 5.5,
                },
                "velocity_smoother": {
                    "max_velocity": [4.5, 4.5, math.pi / 2],
                    "min_velocity": [-4.5, -4.5, -math.pi / 2],
                    "smoothing_frequency": 200.0,
                },
            }.items():
                cli = node.create_client(GetParameters, "/" + key + "/get_parameters")
                spin(cli.service_is_ready, 3.0, key + " parameters unavailable")
                pause(0.2)
                values = wait(
                    cli.call_async(GetParameters.Request(names=list(fields)))
                ).values
                for (name, expected), raw in zip(fields.items(), values):
                    actual = (
                        list(raw.double_array_value)
                        if isinstance(expected, list)
                        else raw.double_value
                    )
                    check(actual == expected, f"{name}: {actual}, expected {expected}")
                print("ACTIVE PARAMETERS", key, fields, flush=True)
        pause(1.0)
        goal = ComputePathToPose.Goal()
        goal.planner_id = "GridBased"
        goal.goal.header.frame_id = "map"
        goal.goal.pose.position.x = 1.5
        goal.goal.pose.orientation.w = 1.0
        planner, handle = action(ComputePathToPose, ns + "/compute_path_to_pose", goal)
        result = wait(handle.get_result_async())
        path = result.result.path
        check(result.status == 4 and len(path.poses) >= 2, "no path")
        check(abs(path.poses[-1].pose.position.x - 1.5) < 0.1, "wrong endpoint")
        print("PLAN samples", len(path.poses), flush=True)
        if stock:
            print("STOCK OK", profile, flush=True)
            return
        follow = FollowPath.Goal()
        follow.controller_id = "FollowPath"
        follow.goal_checker_id = "general_goal_checker"
        follow.path = path
        ctl, h = action(FollowPath, ns + "/follow_path", follow)
        sent = outputs["controller_server"]
        spin(
            lambda: any(v.linear.x > 0.05 for v in sent),
            3.0,
            "controller produced no forward sample",
        )
        pause(0.25)
        check(
            all(math.hypot(v.linear.x, v.linear.y) <= cap + 1e-6 for v in sent),
            "speed cap",
        )
        stop(h)
        print(
            "TRACK samples",
            len(sent),
            "peak",
            max(v.linear.x for v in sent),
            flush=True,
        )
        # Exercise the complete Nav2 output path without any hardware. The fixture
        # integrates the smoothed commands, not the controller's raw samples.
        for distance in [1.5, 20.0]:
            pause(0.6)
            goal.goal.pose.position.x = distance
            ph = wait(planner.send_goal_async(goal))
            check(ph.accepted, "plan rejected")
            planned = wait(ph.get_result_async())
            check(planned.status == 4, "planning failed")
            follow.path = planned.result.path
            sent.clear()
            smoothed.clear()
            follow.path.header.stamp = node.get_clock().now().to_msg()
            moving = True
            travel = wait(ctl.send_goal_async(follow))
            check(travel.accepted, "closed-loop test rejected")
            finish = wait(travel.get_result_async(), 18.0)
            pose = msgs[1].transform.translation
            miss = math.hypot(pose.x - distance, pose.y)
            pause(0.4)
            moving = False
            after_stop = math.hypot(pose.x - distance, pose.y)
            check(sent and smoothed, "missing velocity samples")
            raw_peak = max(math.hypot(v.linear.x, v.linear.y) for v in sent)
            speeds = [math.hypot(v.linear.x, v.linear.y) for v in smoothed]
            print(
                "SIMULATED",
                distance,
                "status",
                finish.status,
                "endpoint_error_m",
                round(miss, 4),
                "after_stop_m",
                round(after_stop, 4),
                "raw_peak",
                round(raw_peak, 4),
                "smoothed_peak",
                round(max(speeds), 4),
                "cruise_samples",
                sum(v >= 0.99 * cap for v in speeds),
                flush=True,
            )
            check(
                finish.status == 4 and miss <= goal_tol and after_stop <= goal_tol,
                "synthetic endpoint error",
            )
            check(max(raw_peak, max(speeds)) <= cap + 1e-6, "loop speed cap")
            check(speeds[-1] < 1e-5, "smoother did not stop")
            if distance >= 20.0:
                check(
                    sum(v >= 0.99 * cap for v in speeds) >= 8,
                    "insufficient cruise samples",
                )
            pose.x = pose.y = 0.0
            state.pose.pose.position.x = state.pose.pose.position.y = 0.0
            state.twist.twist.linear.x = state.twist.twist.linear.y = 0.0
            pause(0.6)
        back = BackUp.Goal()
        back.target.x = -0.4
        back.speed = 0.2
        back.time_allowance.sec = 3
        rec, h = action(BackUp, ns + "/backup", back)
        sent = outputs["behavior_server"]
        spin(
            lambda: any(math.hypot(v.linear.x, v.linear.y) > 0.01 for v in sent),
            1.8,
            "no recovery",
        )
        stop(h)
        pause(0.15)
        check(
            math.hypot(sent[-1].linear.x, sent[-1].linear.y) < 1.0e-6,
            "recovery did not stop",
        )
        print("RECOVERY cancelled and stopped", flush=True)
        getter = node.create_client(GetCostmap, "/global_costmap/get_costmap")
        spin(getter.service_is_ready, 2.0, "missing global map")

        def covered():
            raw = wait(getter.call_async(GetCostmap.Request())).map
            m = raw.metadata
            x = int((0.825 - m.origin.position.x) / m.resolution)
            y = int((0.025 - m.origin.position.y) / m.resolution)
            return any(
                raw.data[(y + j) * m.size_x + x + i] >= 254
                for i in (-1, 0, 1)
                for j in (-1, 0, 1)
            )

        check(not covered(), "expected free space for near-layer test")

        def cloud():
            msg = PointCloud2()
            msg.header.stamp = (
                node.get_clock().now() - rclpy.duration.Duration(seconds=0.05)
            ).to_msg()
            msg.header.frame_id = "front_mid360"
            msg.height = msg.width = 1
            msg.point_step = msg.row_step = 16
            msg.fields = [
                PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, n in enumerate(["x", "y", "z", "intensity"])
            ]
            msg.data = struct.pack("<4f", 0.825, 0.025, 0.25, 0.6)
            return msg

        if "confirmed_near_layer" in cfg["global_costmap"]["global_costmap"]["ros__parameters"].get("plugins", []):
            check(
                near_pub.get_subscription_count() >= 2,
                "expected both local and global subscribers",
            )
            first = cloud()
            for i in range(4):
                near_pub.publish(first)
                pause(0.065)
            check(not covered(), "same frame counted twice")
            hit = False
            for i in range(8):
                near_pub.publish(cloud())
                pause(0.09)
                if covered():
                    hit = True
                    break
            check(hit, "near layer did not confirm new frames")
            pause(0.85)
            check(not covered(), "expired near obstacle persists")
            print("NEAR duplicate ignored, confirmed, expired", flush=True)
        else:
            print("NEAR layer not active in global_costmap.plugins; skipped", flush=True)

        def map_test(label, cells, dest, expect=True):
            data.data = [0] * (data.info.width * data.info.height)
            for x, y in cells:
                data.data[data.info.width * y + x] = 100
            data.header.stamp = node.get_clock().now().to_msg()
            pub.publish(data)
            pause(1.1)
            goal.goal.pose.position.x = dest
            handle = wait(planner.send_goal_async(goal))
            check(handle.accepted, label + " action unavailable")
            result = wait(handle.get_result_async())
            p = result.result.path.poses
            if not expect:
                check(result.status == 6 and not p, label + " should reject")
                print(label, "rejected", flush=True)
                return
            check(result.status == 4 and len(p) > 1, label + " failed")
            shift = math.hypot(p[-1].pose.position.x - dest, p[-1].pose.position.y)
            for pose in p:
                x = int((pose.pose.position.x + 4) / 0.05)
                y = int((pose.pose.position.y + 4) / 0.05)
                check(
                    data.data[data.info.width * y + x] < 100,
                    label + " path in obstacle",
                )
            print(
                label, "samples", len(p), "endpoint shift", round(shift, 3), flush=True
            )
            return shift

        shift = map_test("BLOCKED_GOAL", [(110, 80)], 1.5)
        check(0.32 < shift <= 0.501, "goal not adjusted")
        check(map_test("CLEARED_GOAL", [], 1.5) < 0.01, "did not recover original goal")
        narrow = [(x, y) for x in range(data.info.width) for y in [71, 88]]
        check(map_test("NARROW", narrow, 2.1) < 0.01, "narrow path endpoint")
        map_test(
            "SEALED", [(x, y) for x in range(99, 116) for y in range(160)], 2.1, False
        )
        map_test(
            "DEEP_BLOCK",
            [(x, y) for x in range(96, 125) for y in range(65, 96)],
            1.5,
            False,
        )
        check(
            "Validated narrow-corridor fallback route"
            in (out / "planner_server.log").read_text(),
            "narrow branch not exercised",
        )
    finally:
        for _, proc in children:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
        for _, proc in children:
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
