#!/usr/bin/env python3
"""Initialize native AMCL (local spawn-pose prior by default, optional --globalize) and report fresh localization data."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import time

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)
from field_alignment import compose, inv, planar, delta, FrameAlignedMatcher
from starting_zone_localizer import (
    ColdStartConsensus,
    OccupancyGridMap,
    StartingZoneSpec,
    create_starting_zone_localizer,
)

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.logging import get_logging_directory
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

try:
    from pb_rm_interfaces.msg import GimbalCmd
except ImportError:
    GimbalCmd = None

try:
    from dji_referee_protocol.msg import SelfColor
except ImportError:
    SelfColor = None

COLOR_UNKNOWN = 0
COLOR_RED = 1
COLOR_BLUE = 2
COLOR_NAMES = {
    COLOR_UNKNOWN: 'unknown',
    COLOR_RED: 'red',
    COLOR_BLUE: 'blue',
}


def select_prior_pose(color_code, default_pose, red_pose, blue_pose):
    """Select (team_label, (x, y, yaw)) based on referee SelfColor code."""
    if color_code == COLOR_RED:
        return 'red', red_pose
    if color_code == COLOR_BLUE:
        return 'blue', blue_pose
    return 'fallback', default_pose


def _parse_bool(value):
    if isinstance(value, bool):
        return value
    lowered = str(value).strip().lower()
    if lowered in ('1', 'true', 't', 'yes', 'y', 'on'):
        return True
    if lowered in ('0', 'false', 'f', 'no', 'n', 'off'):
        return False
    raise argparse.ArgumentTypeError(f'Invalid boolean value: {value!r}')


def build_gimbal_scan_msg(stamp, yaw_vel, pitch_vel=0.0,
                          yaw_min=-3.14, yaw_max=3.14,
                          pitch_min=-0.3, pitch_max=0.3):
    """Build a VELOCITY-mode GimbalCmd for universal_controller_hub /gimbal_scan_cmd."""
    msg = GimbalCmd()
    msg.header.stamp = stamp
    msg.yaw_type = GimbalCmd.VELOCITY
    msg.pitch_type = GimbalCmd.VELOCITY
    msg.velocity.yaw = float(yaw_vel)
    msg.velocity.pitch = float(pitch_vel)
    msg.velocity.yaw_min_range = float(yaw_min)
    msg.velocity.yaw_max_range = float(yaw_max)
    msg.velocity.pitch_min_range = float(pitch_min)
    msg.velocity.pitch_max_range = float(pitch_max)
    return msg


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def build_initial_pose_msg(stamp, x, y, yaw_rad, cov_x, cov_y, cov_yaw):
    """Build a map-frame PoseWithCovarianceStamped prior around the spawn pose."""
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = stamp
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.position.z = 0.0
    half = 0.5 * float(yaw_rad)
    msg.pose.pose.orientation.x = 0.0
    msg.pose.pose.orientation.y = 0.0
    msg.pose.pose.orientation.z = math.sin(half)
    msg.pose.pose.orientation.w = math.cos(half)
    cov = [0.0] * 36
    cov[0] = float(cov_x)
    cov[7] = float(cov_y)
    cov[35] = float(cov_yaw)
    msg.pose.covariance = cov
    return msg


def aligned_pair(poses, scans, tolerance=.025):
    """Select the newest pose with a scan at the same measurement time."""
    scans = list(scans)
    if not scans:
        return None
    for pose in reversed(list(poses)):
        def delta(scan):
            return (scan.header.stamp.sec - pose.header.stamp.sec) + (
                scan.header.stamp.nanosec - pose.header.stamp.nanosec) * 1e-9
        scan = min(scans, key=lambda item: abs(delta(item)))
        if abs(delta(scan)) <= tolerance:
            return pose, scan
    return None


def pose_status(pose, scan, now, initialized_at):
    stamp = Time.from_msg(pose.header.stamp).nanoseconds * 1e-9
    scan_stamp = Time.from_msg(scan.header.stamp).nanoseconds * 1e-9
    p, q = pose.pose.pose.position, pose.pose.pose.orientation
    covariance = [pose.pose.covariance[i] for i in (0, 7, 35)]
    values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w, *covariance]
    if not all(math.isfinite(value) for value in values):
        raise ValueError('Localization values must be finite')
    if abs(sum(value * value for value in (q.x, q.y, q.z, q.w)) - 1.) > .01:
        raise ValueError('Localization orientation must have unit length')
    fresh = (stamp >= initialized_at and -.05 <= now - stamp <= .75 and
             -.05 <= now - scan_stamp <= .75 and abs(stamp - scan_stamp) <= .025)
    accepted = (fresh and pose.header.frame_id == 'map' and
                scan.header.frame_id == 'base_footprint' and
                all(0 <= value < limit for value, limit in zip(covariance, (.04, .04, .025))) and
                any(math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges))
    return accepted, dict(pose=[p.x, p.y, yaw(q)], covariance=covariance,
                         pose_age_s=now - stamp, scan_age_s=now - scan_stamp,
                         pose_scan_offset_s=stamp - scan_stamp)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=35.0)
    parser.add_argument('--stable-seconds', type=float, default=3.0)
    parser.add_argument('--nomotion-interval', type=float, default=0.15,
                        help='Interval in seconds between request_nomotion_update calls (default 0.15)')
    parser.add_argument('--globalize', action='store_true',
                        help='Opt-in full-map global localization instead of local spawn-pose seeding')
    parser.add_argument('--initial-x', type=float, default=-0.50)
    parser.add_argument('--initial-y', type=float, default=0.91)
    parser.add_argument('--initial-yaw', type=float, default=0.05)
    parser.add_argument('--default-team', type=str, choices=['red', 'blue'], default='blue',
                        help='Default team side when referee color is disabled or unknown')
    parser.add_argument('--use-referee-color', type=_parse_bool, default=False,
                        help='Select red/blue spawn prior from /referee/parsed/common/self_color (True/False)')
    parser.add_argument('--referee-color-topic', type=str, default='/referee/parsed/common/self_color',
                        help='Referee SelfColor topic name (BEST_EFFORT QoS)')
    parser.add_argument('--referee-color-timeout', type=float, default=2.5,
                        help='Extra seconds to wait for RED/BLUE color after AMCL is ready before falling back')
    parser.add_argument('--red-initial-x', type=float, default=0.0)
    parser.add_argument('--red-initial-y', type=float, default=0.0)
    parser.add_argument('--red-initial-yaw', type=float, default=0.0)
    parser.add_argument('--blue-initial-x', type=float, default=-0.50)
    parser.add_argument('--blue-initial-y', type=float, default=0.91)
    parser.add_argument('--blue-initial-yaw', type=float, default=0.05)
    parser.add_argument('--cov-x', type=float, default=0.25,
                        help='Initial X variance in m^2 (default 0.25 -> std 0.5m)')
    parser.add_argument('--cov-y', type=float, default=0.25,
                        help='Initial Y variance in m^2 (default 0.25 -> std 0.5m)')
    parser.add_argument('--cov-yaw', type=float, default=3.0,
                        help='Initial yaw variance in rad^2 (default 3.0 -> std ~100 deg for 360-deg heading search at fixed spawn)')
    parser.add_argument('--gimbal-scan', type=_parse_bool, default=False,
                        help='Publish slow yaw scan commands on /gimbal_scan_cmd while AMCL converges (True/False)')
    parser.add_argument('--gimbal-scan-yaw-vel', type=float, default=0.8,
                        help='Gimbal yaw scan angular velocity in rad/s during initialization (default 0.8)')
    parser.add_argument('--gimbal-yaw-min', type=float, default=-3.14,
                        help='Gimbal yaw scan lower bound in rad (default -3.14)')
    parser.add_argument('--gimbal-yaw-max', type=float, default=3.14,
                        help='Gimbal yaw scan upper bound in rad (default 3.14)')
    parser.add_argument('--gimbal-scan-hz', type=float, default=10.0,
                        help='Publish rate in Hz for /gimbal_scan_cmd (>2 Hz required for Hub 0.5s watchdog)')
    parser.add_argument('--localizer-backend', type=str, default='correlative_2d',
                        choices=['correlative_2d', 'gaussian_prior'],
                        help='Cold-start localization backend: correlative_2d (RMSim default) or gaussian_prior')
    parser.add_argument('--starting-zones-file', type=str, default='',
                        help='Optional starting-zones.json polygon file (same schema as RMSim)')
    parser.add_argument('--zone-half-x', type=float, default=1.5,
                        help='Half-size X (m) of box starting zone around spawn pose when no JSON file is set')
    parser.add_argument('--zone-half-y', type=float, default=1.5,
                        help='Half-size Y (m) of box starting zone around spawn pose when no JSON file is set')
    parser.add_argument('--red-zone-half-x', type=float, default=None,
                        help='Optional Red-side box half-size X (m); falls back to --zone-half-x')
    parser.add_argument('--red-zone-half-y', type=float, default=None,
                        help='Optional Red-side box half-size Y (m); falls back to --zone-half-y')
    parser.add_argument('--blue-zone-half-x', type=float, default=None,
                        help='Optional Blue-side box half-size X (m); falls back to --zone-half-x')
    parser.add_argument('--blue-zone-half-y', type=float, default=None,
                        help='Optional Blue-side box half-size Y (m); falls back to --zone-half-y')
    parser.add_argument('--correlative-timeout', type=float, default=12.0,
                        help='Max seconds to wait for correlative_2d multi-frame consensus before fallback')
    parser.add_argument('--correlative-frames', type=int, default=3,
                        help='Consecutive consistent scans required for correlative_2d consensus')
    parser.add_argument(
        '--output', type=Path,
        default=Path(get_logging_directory()) / 'global_localization.json')
    args, ros_args = parser.parse_known_args()

    for name, val in (('--seconds', args.seconds), ('--stable-seconds', args.stable_seconds),
                      ('--nomotion-interval', args.nomotion_interval),
                      ('--cov-x', args.cov_x), ('--cov-y', args.cov_y), ('--cov-yaw', args.cov_yaw),
                      ('--gimbal-scan-hz', args.gimbal_scan_hz)):
        if not math.isfinite(val) or val <= 0:
            parser.error(f'{name} must be positive and finite')
    if not math.isfinite(args.referee_color_timeout) or args.referee_color_timeout < 0:
        parser.error('--referee-color-timeout must be non-negative and finite')
    for name, val in (('--initial-x', args.initial_x), ('--initial-y', args.initial_y),
                      ('--initial-yaw', args.initial_yaw),
                      ('--red-initial-x', args.red_initial_x), ('--red-initial-y', args.red_initial_y),
                      ('--red-initial-yaw', args.red_initial_yaw),
                      ('--blue-initial-x', args.blue_initial_x), ('--blue-initial-y', args.blue_initial_y),
                      ('--blue-initial-yaw', args.blue_initial_yaw),
                      ('--gimbal-scan-yaw-vel', args.gimbal_scan_yaw_vel),
                      ('--gimbal-yaw-min', args.gimbal_yaw_min), ('--gimbal-yaw-max', args.gimbal_yaw_max)):
        if not math.isfinite(val):
            parser.error(f'{name} must be finite')
    if args.gimbal_yaw_min >= args.gimbal_yaw_max:
        parser.error('--gimbal-yaw-min must be less than --gimbal-yaw-max')
    if args.gimbal_scan_yaw_vel < 0:
        parser.error('--gimbal-scan-yaw-vel must be non-negative')

    rclpy.init(args=ros_args)
    node = rclpy.create_node('acceptance_localization_probe')
    scans, poses, maps = deque(maxlen=200), deque(maxlen=100), deque(maxlen=1)
    node.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', poses.append, 10)
    node.create_subscription(LaserScan, 'obstacle_scan', scans.append,
        QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    ext_state = {'seen': False, 'stable': False, 'at': 0.0}
    def on_stationary(msg):
        ext_state.update(seen=True, stable=bool(msg.data), at=time.monotonic())
    ext_stationary_sub = node.create_subscription(Bool, 'field/start_stationary', on_stationary, 1)
    local_tf_window = deque(maxlen=60)

    def odom_at(stamp):
        return planar(buffer.lookup_transform('odom', 'base_footprint', Time.from_msg(stamp)))

    def fresh_tf():
        tf = buffer.lookup_transform('odom', 'base_footprint', Time())
        age = (node.get_clock().now().nanoseconds - Time.from_msg(tf.header.stamp).nanoseconds) * 1e-9
        if not -0.05 <= age < 0.30:
            raise ValueError("No fresh base transform")
        return tf

    def using_external_stationary():
        return ext_state['seen'] or node.count_publishers('field/start_stationary') > 0

    def local_stationary():
        try:
            tf = fresh_tf()
        except Exception:
            return False
        now_m = time.monotonic()
        x, y, th = planar(tf)
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(th)):
            return False
        if not local_tf_window or now_m - local_tf_window[-1][0] >= 0.03:
            local_tf_window.append((now_m, x, y, th))
        while local_tf_window and now_m - local_tf_window[0][0] > 2.5:
            local_tf_window.popleft()
        if len(local_tf_window) < 3 or local_tf_window[-1][0] - local_tf_window[0][0] < 0.50:
            return False
        xs = [s[1] for s in local_tf_window]
        ys = [s[2] for s in local_tf_window]
        ths = [s[3] for s in local_tf_window]
        yaw_devs = [abs(math.atan2(math.sin(a - ths[0]), math.cos(a - ths[0]))) for a in ths]
        return (
            math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]) < 0.025
            and math.hypot(max(xs) - min(xs), max(ys) - min(ys)) < 0.04
            and max(yaw_devs) < math.radians(5.0)
        )

    def held():
        if using_external_stationary():
            return ext_state['stable'] and (time.monotonic() - ext_state['at']) < 0.5
        return local_stationary()
    def pump(seconds=.04):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)

    node.create_subscription(OccupancyGrid, 'map', maps.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publisher = node.create_publisher(Bool, 'acceptance/localization_ready', 1)
    initialpose_pub = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
    gimbal_scan_enabled = bool(args.gimbal_scan and GimbalCmd is not None and (args.globalize or args.localizer_backend != 'correlative_2d'))
    gimbal_scan_pub = None
    if gimbal_scan_enabled:
        gimbal_scan_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        gimbal_scan_pub = node.create_publisher(GimbalCmd, 'gimbal_scan_cmd', gimbal_scan_qos)
    referee_color_enabled = bool(args.use_referee_color and not args.globalize and SelfColor is not None)
    referee_color_samples = deque(maxlen=10)
    if referee_color_enabled:
        referee_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        node.create_subscription(
            SelfColor,
            args.referee_color_topic,
            lambda msg: referee_color_samples.append(int(msg.color)),
            referee_qos,
        )
    globalize = node.create_client(Empty, 'reinitialize_global_localization')
    nomotion = node.create_client(Empty, 'request_nomotion_update')
    amcl_state = node.create_client(GetState, 'amcl/get_state')

    report = {
        'motion_authorized': False,
        'initialization_method': 'global_localization' if args.globalize else 'local_prior_pose',
        'globalization_requested': False,
        'initial_pose_seeded': False,
        'gimbal_scan_enabled': gimbal_scan_enabled,
        'gimbal_scan_frames_sent': 0,
        'nomotion_interval_s': args.nomotion_interval,
        'referee_color': {
            'enabled': referee_color_enabled,
            'topic': args.referee_color_topic,
            'detected_code': COLOR_UNKNOWN,
            'detected_name': COLOR_NAMES[COLOR_UNKNOWN],
            'selected_team': 'fallback',
        },
        'trace': [],
    }
    if args.use_referee_color and not args.globalize and SelfColor is None:
        report['referee_color']['warning'] = 'dji_referee_protocol.msg.SelfColor unavailable; using fallback pose'
    if gimbal_scan_enabled:
        report['gimbal_scan_config'] = {
            'yaw_vel': args.gimbal_scan_yaw_vel,
            'yaw_min': args.gimbal_yaw_min,
            'yaw_max': args.gimbal_yaw_max,
            'hz': args.gimbal_scan_hz,
        }
    elif args.gimbal_scan and GimbalCmd is None:
        report['gimbal_scan_warning'] = 'pb_rm_interfaces.msg.GimbalCmd unavailable; skipping gimbal scan'
    if not args.globalize:
        report['initial_pose_prior'] = {
            'x': args.initial_x,
            'y': args.initial_y,
            'yaw': args.initial_yaw,
            'cov_x': args.cov_x,
            'cov_y': args.cov_y,
            'cov_yaw': args.cov_yaw,
        }
    initialized_at = node.get_clock().now().nanoseconds * 1e-9

    def save(row):
        report['latest'] = row
        args.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = args.output.with_suffix('.tmp')
        temporary.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        temporary.replace(args.output)
        publisher.publish(Bool(data=row['candidate_stable']))

    def response(future, seconds=5):
        until = time.monotonic() + seconds
        while rclpy.ok() and not future.done() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done():
            raise RuntimeError('Localization service response timed out')
        return future.result()

    def fresh_transforms(include_map):
        now = node.get_clock().now().nanoseconds * 1e-9
        frames = [('odom', 'base_footprint'), ('base_footprint', 'gimbal_yaw')]
        if include_map:
            frames.append(('map', 'base_footprint'))
        for parent, child in frames:
            tf = buffer.lookup_transform(parent, child, Time())
            age = now - Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
            if not -.05 <= age <= .75:
                raise ValueError(f'TF {parent}/{child} age {age:.3f} s')

    failed = False
    converged_row = None
    zone = None
    map_from_odom = None
    try:
        # Wait until map, fresh scan, odom TF, and active AMCL node are ready
        deadline = time.monotonic() + 60
        while True:
            save(dict(time=time.time(), candidate_stable=False, reason='Waiting for AMCL inputs'))
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() >= deadline:
                raise RuntimeError('AMCL startup timed out')
            if not maps or not scans or not amcl_state.service_is_ready():
                continue
            if args.globalize and not globalize.service_is_ready():
                continue
            now = node.get_clock().now().nanoseconds * 1e-9
            scan = scans[-1]
            if (maps[-1].header.frame_id != 'map' or 0 not in maps[-1].data or
                not -.05 <= now - Time.from_msg(scan.header.stamp).nanoseconds * 1e-9 <= .75 or
                not any(math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges)):
                continue
            try:
                fresh_transforms(False)
                buffer.lookup_transform('base_footprint', scan.header.frame_id, Time.from_msg(scan.header.stamp))
            except Exception:
                continue
            if response(amcl_state.call_async(GetState.Request())).current_state.id == State.PRIMARY_STATE_ACTIVE:
                break

        if args.globalize:
            response(globalize.call_async(Empty.Request()))
            poses.clear()
            initialized_at = node.get_clock().now().nanoseconds * 1e-9
            report['globalization_requested'] = True
        else:
            # Resolve team color from referee topic (already subscribed during AMCL startup)
            detected_color = COLOR_UNKNOWN
            if referee_color_enabled:
                color_wait_start = time.monotonic()
                color_wait_until = color_wait_start + args.referee_color_timeout
                while rclpy.ok():
                    for code in reversed(referee_color_samples):
                        if code in (COLOR_RED, COLOR_BLUE):
                            detected_color = code
                            break
                    if detected_color in (COLOR_RED, COLOR_BLUE) or time.monotonic() >= color_wait_until:
                        break
                    rclpy.spin_once(node, timeout_sec=.05)
                report['referee_color']['wait_s'] = round(time.monotonic() - color_wait_start, 3)

            selected_team, (seed_x, seed_y, seed_yaw) = select_prior_pose(
                detected_color,
                (args.initial_x, args.initial_y, args.initial_yaw),
                (args.red_initial_x, args.red_initial_y, args.red_initial_yaw),
                (args.blue_initial_x, args.blue_initial_y, args.blue_initial_yaw),
            )
            report['referee_color']['detected_code'] = detected_color
            report['referee_color']['detected_name'] = COLOR_NAMES.get(detected_color, 'unknown')
            report['referee_color']['selected_team'] = selected_team
            report['initial_pose_prior'] = {
                'team': selected_team,
                'x': seed_x,
                'y': seed_y,
                'yaw': seed_yaw,
                'cov_x': args.cov_x,
                'cov_y': args.cov_y,
                'cov_yaw': args.cov_yaw,
            }

            seed_cov_x, seed_cov_y, seed_cov_yaw = args.cov_x, args.cov_y, args.cov_yaw
            if args.localizer_backend == 'correlative_2d':
                try:
                    grid_map = OccupancyGridMap.from_ros_msg(maps[-1])
                    zone_side = selected_team if selected_team in ('red', 'blue') else args.default_team
                    if args.starting_zones_file and Path(args.starting_zones_file).is_file():
                        zone = StartingZoneSpec.from_json_file(args.starting_zones_file, zone_side)
                    else:
                        raw_hx = args.zone_half_x
                        raw_hy = args.zone_half_y
                        if zone_side == 'red':
                            if args.red_zone_half_x is not None:
                                raw_hx = args.red_zone_half_x
                            if args.red_zone_half_y is not None:
                                raw_hy = args.red_zone_half_y
                        elif zone_side == 'blue':
                            if args.blue_zone_half_x is not None:
                                raw_hx = args.blue_zone_half_x
                            if args.blue_zone_half_y is not None:
                                raw_hy = args.blue_zone_half_y
                        hx = max(0.5, float(raw_hx))
                        hy = max(0.5, float(raw_hy))
                        zone = StartingZoneSpec(
                            map_id='runtime_box',
                            side=zone_side,
                            outer_m=(
                                (seed_x - hx, seed_y - hy),
                                (seed_x + hx, seed_y - hy),
                                (seed_x + hx, seed_y + hy),
                                (seed_x - hx, seed_y + hy),
                            ),
                            footprint_radius_m=0.30,
                        )
                    localizer = create_starting_zone_localizer('correlative_2d', grid_map, zone)
                    matcher = FrameAlignedMatcher(localizer)
                    consensus = ColdStartConsensus(matcher, required_frames=max(3, args.correlative_frames))
                    ext_mode = using_external_stationary()
                    report['stationary_source'] = 'field/start_stationary' if ext_mode else 'local_tf'
                    report['zone_side'] = zone_side
                    if ext_mode:
                        node.get_logger().info(f"Waiting for stationary gate (field/start_stationary, side={zone_side}) before scan matching")
                    else:
                        node.get_logger().info(f"Waiting for stationary chassis (local TF, side={zone_side}) before scan matching")
                    save(dict(time=time.time(),candidate_stable=False,reason='waiting_for_stationary_nav'))
                    while rclpy.ok() and not held():
                        rclpy.spin_once(node,timeout_sec=.04)
                    scans.clear()
                    corr_deadline=time.monotonic()+max(8.,args.correlative_timeout)
                    last_scan_stamp=None
                    solved_est=None
                    report["scan_matches"]=[]
                    while rclpy.ok() and time.monotonic()<corr_deadline:
                        rclpy.spin_once(node,timeout_sec=.01)
                        if not held():
                            consensus.reset()
                            matcher.origin=None
                            scans.clear()
                            continue
                        if not scans:continue
                        sc=scans[-1]
                        sc_stamp=Time.from_msg(sc.header.stamp).nanoseconds
                        sc_age=(node.get_clock().now().nanoseconds-sc_stamp)*1e-9
                        if (sc.header.frame_id!='base_footprint' or not -.05<=sc_age<.24
                            or last_scan_stamp is not None and sc_stamp<=last_scan_stamp):
                            continue
                        try:obs_odom=odom_at(sc.header.stamp)
                        except Exception:continue
                        matcher.observe_at(obs_odom)
                        last_scan_stamp=sc_stamp
                        ready,est=consensus.observe_scan(sc.ranges,sc.angle_min,sc.angle_increment,sc.range_min,sc.range_max)
                        report["scan_matches"].append(dict(stamp_ns=sc_stamp,age_s=sc_age,odom=obs_odom,
                           match=[est.x,est.y,est.yaw],score=est.score,accepted=bool(est.accepted)))
                        pump()
                        if not held():
                            matcher.origin=None
                            consensus.reset()
                            continue
                        if ready:
                            solved_est=est
                            map_from_odom=matcher.map_to_odom(est)
                            break
                    if solved_est is not None:
                        seed_x, seed_y, seed_yaw = solved_est.x, solved_est.y, solved_est.yaw
                        seed_cov_x, seed_cov_y, seed_cov_yaw = 0.04, 0.04, 0.05
                        report['correlative_2d'] = {
                            'accepted': True,
                            'x': solved_est.x,
                            'y': solved_est.y,
                            'yaw': solved_est.yaw,
                            'score': solved_est.score,
                            'peak_margin': solved_est.peak_margin,
                            'flip180_margin': solved_est.flip180_margin,
                            'valid_beams': solved_est.valid_beams,
                            'solve_ms': solved_est.solve_ms,
                            'attempts': consensus.attempts,
                            'reason': solved_est.reason,
                        }
                        node.get_logger().info(
                            f'correlative_2d solved ({seed_x:.2f}, {seed_y:.2f}, {math.degrees(seed_yaw):.1f} deg) '
                            f'score={solved_est.score:.3f} flip180_margin={solved_est.flip180_margin:.3f} '
                            f'in {solved_est.solve_ms:.1f} ms ({consensus.attempts} scans)'
                        )
                    else:
                        raise RuntimeError("No three-scan consensus while stationary")
                except Exception as exc:
                    report["correlative_2d"]={"accepted":False,"reason":str(exc)}
                    raise RuntimeError(f"No verified scan alignment: {exc}") from exc
            if zone is not None and not zone.contains_footprint(seed_x, seed_y):
                raise RuntimeError("Outside verified start side")

            report['initial_pose_prior'] = {
                'team': selected_team,
                'backend': args.localizer_backend,
                'x': seed_x,
                'y': seed_y,
                'yaw': seed_yaw,
                'cov_x': seed_cov_x,
                'cov_y': seed_cov_y,
                'cov_yaw': seed_cov_yaw,
            }

            # Wait briefly for AMCL subscriber on /initialpose, then seed resolved pose
            sub_wait_until = time.monotonic() + 3.0
            while rclpy.ok() and initialpose_pub.get_subscription_count() == 0 and time.monotonic() < sub_wait_until:
                rclpy.spin_once(node, timeout_sec=.05)
            pump()
            if map_from_odom is not None:
                tf_now = fresh_tf()
                stamp = tf_now.header.stamp
                seed_x, seed_y, seed_yaw = compose(map_from_odom, planar(tf_now))
                if not held() or (zone is not None and not zone.contains_footprint(seed_x, seed_y)):
                    raise RuntimeError("Moved before AMCL seed")
                report["alignment"] = {
                    "map_from_odom": map_from_odom,
                    "seed": [seed_x, seed_y, seed_yaw],
                    "seed_stamp_ns": Time.from_msg(stamp).nanoseconds,
                }
            else:
                stamp = node.get_clock().now().to_msg()
            prior_msg = build_initial_pose_msg(
                stamp, seed_x, seed_y, seed_yaw,
                seed_cov_x, seed_cov_y, seed_cov_yaw,
            )
            poses.clear()
            initialized_at = node.get_clock().now().nanoseconds * 1e-9
            initialpose_pub.publish(prior_msg)
            report['initial_pose_seeded'] = True

        end = time.monotonic() + args.seconds
        next_sample, next_update, next_scan_pub, stable_since = 0., 0., 0., None
        scan_period = 1.0 / args.gimbal_scan_hz
        pending_update = None
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            steady_now = time.monotonic()
            if gimbal_scan_pub is not None and steady_now >= next_scan_pub:
                gimbal_scan_pub.publish(build_gimbal_scan_msg(
                    node.get_clock().now().to_msg(),
                    yaw_vel=args.gimbal_scan_yaw_vel,
                    pitch_vel=0.0,
                    yaw_min=args.gimbal_yaw_min,
                    yaw_max=args.gimbal_yaw_max,
                ))
                report['gimbal_scan_frames_sent'] += 1
                next_scan_pub = steady_now + scan_period
            if pending_update is not None and pending_update.done():
                pending_update.result()
                pending_update = None
            if pending_update is None and steady_now >= next_update and nomotion.service_is_ready():
                pending_update = nomotion.call_async(Empty.Request())
                next_update = steady_now + args.nomotion_interval
            if steady_now < next_sample:
                continue
            next_sample = steady_now + .5
            row = dict(time=time.time(), candidate_stable=False)
            try:
                pair = aligned_pair(poses, scans)
                if pair is None:
                    raise ValueError('Waiting for matching pose and scan times')
                now = node.get_clock().now().nanoseconds * 1e-9
                good, values = pose_status(*pair, now, initialized_at)
                row.update(values)
                fresh_transforms(True)
                if map_from_odom is not None:
                    expect = compose(map_from_odom, odom_at(pair[0].header.stamp))
                    xy, angle = delta(expect, values['pose'])
                    now_tf = buffer.lookup_transform('map', 'base_footprint', Time())
                    tx, ta = delta(compose(map_from_odom, odom_at(now_tf.header.stamp)), planar(now_tf))
                    row.update(xy_residual_m=xy, yaw_residual_rad=angle, tf_residual_m=tx, tf_residual_rad=ta)
                    in_zone = zone is None or zone.contains_footprint(*values['pose'][:2])
                    good = good and held() and max(xy, tx) <= 0.18 and max(angle, ta) <= math.radians(8.0) and in_zone
                    if not good:
                        row['reason'] = 'Waiting for stationary AMCL / matched scan / TF agreement'

                stable_since = (steady_now if stable_since is None else stable_since) if good else None
                row['candidate_stable'] = stable_since is not None and steady_now - stable_since >= args.stable_seconds
            except Exception as exc:
                row['reason'] = str(exc)
                stable_since = None
            report['trace'].append(row)
            save(row)
            if row['candidate_stable']:
                converged_row = dict(row)
                break
    except (Exception, KeyboardInterrupt) as exc:
        failed = True
        report['error'] = str(exc) or 'Interrupted'
    finally:
        if gimbal_scan_pub is not None and report['gimbal_scan_frames_sent'] > 0:
            try:
                for _ in range(3):
                    gimbal_scan_pub.publish(build_gimbal_scan_msg(
                        node.get_clock().now().to_msg(),
                        yaw_vel=0.0,
                        pitch_vel=0.0,
                        yaw_min=args.gimbal_yaw_min,
                        yaw_max=args.gimbal_yaw_max,
                    ))
                    time.sleep(0.02)
                report['gimbal_scan_halted'] = True
            except Exception:
                pass
        if converged_row is not None and not failed:
            save(converged_row)
        else:
            save(dict(time=time.time(), candidate_stable=False, reason=report.get('error', 'Localization not converged')))
        print(json.dumps({key: value for key, value in report.items() if key != 'trace'}))
        node.destroy_node()
        rclpy.try_shutdown()
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
