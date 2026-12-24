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
from starting_zone_localizer import (
    ColdStartConsensus,
                        wrap_angle,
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



def drain_callbacks(node, first_timeout=0.05, max_extra=128):
    rclpy.spin_once(node, timeout_sec=first_timeout)
    deadline = time.monotonic() + 0.02
    for _ in range(max_extra):
        if time.monotonic() >= deadline:
            break
        rclpy.spin_once(node, timeout_sec=0.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=35.0)
    parser.add_argument('--stable-seconds', type=float, default=3.0)
    parser.add_argument('--nomotion-interval', type=float, default=0.15,
                        help='Interval in seconds between request_nomotion_update calls (default 0.15)')
    parser.add_argument('--globalize', action='store_true',
                        help='Opt-in full-map global localization instead of local spawn-pose seeding')
    parser.add_argument('--initial-x', type=float, default=-0.83)
    parser.add_argument('--initial-y', type=float, default=-1.69)
    parser.add_argument('--initial-yaw', type=float, default=-1.35)
    parser.add_argument('--use-referee-color', type=_parse_bool, default=False,
                        help='Select red/blue spawn prior from /referee/parsed/common/self_color (True/False)')
    parser.add_argument('--referee-color-topic', type=str, default='/referee/parsed/common/self_color',
                        help='Referee SelfColor topic name (BEST_EFFORT QoS)')
    parser.add_argument('--referee-color-timeout', type=float, default=2.5,
                        help='Extra seconds to wait for RED/BLUE color after AMCL is ready before falling back')
    parser.add_argument('--red-initial-x', type=float, default=0.25)
    parser.add_argument('--red-initial-y', type=float, default=0.87)
    parser.add_argument('--red-initial-yaw', type=float, default=0.0)
    parser.add_argument('--blue-initial-x', type=float, default=-0.83)
    parser.add_argument('--blue-initial-y', type=float, default=-1.69)
    parser.add_argument('--blue-initial-yaw', type=float, default=-1.35)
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
    parser.add_argument('--correlative-timeout', type=float, default=8.0,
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
    node.create_subscription(LaserScan, 'obstacle_scan', scans.append, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, 'map', maps.append,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publisher = node.create_publisher(Bool, 'acceptance/localization_ready', 1)
    initialpose_pub = node.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
    gimbal_scan_enabled = bool(args.gimbal_scan and args.gimbal_scan_yaw_vel > 0.0 and GimbalCmd is not None)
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
        try:
            if rclpy.ok():
                publisher.publish(Bool(data=row['candidate_stable']))
        except Exception:
            pass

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

    matched_stamp = None
    failed = False
    converged_row = None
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
                    if args.starting_zones_file:
                        zone_side = selected_team if selected_team in ('red', 'blue') else 'red'
                        zone = StartingZoneSpec.from_json_file(args.starting_zones_file, zone_side)
                    else:
                        hx = max(0.5, float(args.zone_half_x))
                        hy = max(0.5, float(args.zone_half_y))
                        zone = StartingZoneSpec(
                            map_id='runtime_box',
                            side=selected_team,
                            outer_m=(
                                (seed_x - hx, seed_y - hy),
                                (seed_x + hx, seed_y - hy),
                                (seed_x + hx, seed_y + hy),
                                (seed_x - hx, seed_y + hy),
                            ),
                            footprint_radius_m=0.30,
                        )
                    localizer = create_starting_zone_localizer('correlative_2d', grid_map, zone)
                    consensus = ColdStartConsensus(localizer, required_frames=max(1, args.correlative_frames))
                    corr_deadline = time.monotonic() + max(1.0, args.correlative_timeout)
                    last_scan_stamp = None
                    solved_est = None
                    next_corr_scan_pub = 0.0
                    corr_scan_period = 1.0 / args.gimbal_scan_hz
                    last_odom_yaw = None
                    last_matched_sc_stamp = None
                    while rclpy.ok() and time.monotonic() < corr_deadline:
                        drain_callbacks(node, first_timeout=0.05)
                        steady_now = time.monotonic()
                        if not scans:
                            continue
                        sc = scans[-1]
                        ts = Time.from_msg(sc.header.stamp)
                        sc_age = (node.get_clock().now().nanoseconds - ts.nanoseconds) * 1.e-9
                        if sc.header.frame_id != 'base_footprint' or not -0.05 <= sc_age <= 0.50:
                            consensus.reset()
                            continue
                        if last_scan_stamp is not None:
                            delta = ts.nanoseconds - last_scan_stamp
                            if delta <= 0:
                                continue
                            if delta > 1000000000:
                                consensus.reset()
                        try:
                            tf = buffer.lookup_transform('odom', 'base_footprint', ts)
                        except Exception:
                            continue
                        odom_yaw = yaw(tf.transform.rotation)
                        last_scan_stamp = ts.nanoseconds
                        ready, est = consensus.observe_scan(
                            sc.ranges, sc.angle_min, sc.angle_increment, sc.range_min, sc.range_max,
                            odom_yaw=odom_yaw,
                        )
                        last_odom_yaw = odom_yaw
                        last_matched_sc_stamp = sc.header.stamp
                        if ready:
                            matched_stamp = sc.header.stamp
                            solved_est = est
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
                    elif (consensus.last_estimate is not None and
                          consensus.last_estimate.score >= 0.68 and
                          consensus.last_estimate.flip180_margin >= 0.10):
                        est = consensus.last_estimate
                        # Restore map->base_footprint yaw from map->odom estimate using matched scan odom_yaw
                        restored_yaw = (
                            wrap_angle(est.yaw + last_odom_yaw)
                            if last_odom_yaw is not None else est.yaw
                        )
                        seed_x, seed_y, seed_yaw = est.x, est.y, restored_yaw
                        matched_stamp = last_matched_sc_stamp
                        seed_cov_x, seed_cov_y, seed_cov_yaw = 0.16, 0.16, 0.10
                        report['correlative_2d'] = {
                            'accepted': True,
                            'x': est.x,
                            'y': est.y,
                            'yaw': est.yaw,
                            'score': est.score,
                            'peak_margin': est.peak_margin,
                            'flip180_margin': est.flip180_margin,
                            'valid_beams': est.valid_beams,
                            'solve_ms': est.solve_ms,
                            'attempts': consensus.attempts,
                            'reason': f'high_score_soft_seed:{est.reason}',
                        }
                        node.get_logger().info(
                            f'correlative_2d soft-seeded ({seed_x:.2f}, {seed_y:.2f}, {math.degrees(seed_yaw):.1f} deg) '
                            f'score={est.score:.3f} flip180_margin={est.flip180_margin:.3f} ({est.reason})'
                        )
                    else:
                        last_reason = consensus.last_estimate.reason if consensus.last_estimate else 'no_scan'
                        report['correlative_2d'] = {
                            'accepted': False,
                            'attempts': consensus.attempts,
                            'reason': f'fallback_gaussian_prior:{last_reason}',
                        }
                        node.get_logger().warn(
                            f'correlative_2d did not reach consensus ({last_reason}); falling back to Gaussian prior'
                        )
                except Exception as exc:
                    report['correlative_2d'] = {'accepted': False, 'reason': f'error_fallback:{exc}'}
                    node.get_logger().warn(f'correlative_2d init error ({exc}); falling back to Gaussian prior')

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
            # Propagate spin-aware matched pose forward to latest odom->base_footprint TF
            # so AMCL receives the exact current yaw even while chassis is spinning at 4+ rad/s.
            stamp = Time().to_msg()
            if matched_stamp is not None:
                drain_callbacks(node, first_timeout=0.02)
                try:
                    tf_match = buffer.lookup_transform('odom', 'base_footprint', Time.from_msg(matched_stamp))
                    tf_latest = buffer.lookup_transform('odom', 'base_footprint', Time())
                    yaw_m = yaw(tf_match.transform.rotation)
                    yaw_l = yaw(tf_latest.transform.rotation)
                    # T_map_odom = T_map_base(match) * inv(T_odom_base(match))
                    map_odom_yaw = wrap_angle(seed_yaw - yaw_m)
                    dx_odom = tf_latest.transform.translation.x - tf_match.transform.translation.x
                    dy_odom = tf_latest.transform.translation.y - tf_match.transform.translation.y
                    c_mo, s_mo = math.cos(map_odom_yaw), math.sin(map_odom_yaw)
                    seed_x = seed_x + c_mo * dx_odom - s_mo * dy_odom
                    seed_y = seed_y + s_mo * dx_odom + c_mo * dy_odom
                    seed_yaw = wrap_angle(map_odom_yaw + yaw_l)
                    stamp = tf_latest.header.stamp
                    report['initial_pose_prior']['x'] = seed_x
                    report['initial_pose_prior']['y'] = seed_y
                    report['initial_pose_prior']['yaw'] = seed_yaw
                    report['initial_pose_prior']['propagated_dyaw_deg'] = round(
                        math.degrees(wrap_angle(yaw_l - yaw_m)), 2
                    )
                except Exception as exc:
                    node.get_logger().warn(f'spin forward propagation skipped ({exc}); using raw match')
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
            drain_callbacks(node, first_timeout=0.05)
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
