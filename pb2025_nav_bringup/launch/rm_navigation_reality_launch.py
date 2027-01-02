# Copyright 2025 Lihan Chen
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


import os
from datetime import datetime
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
    TextSubstitution,
)
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    auto_global_localization = LaunchConfiguration("auto_global_localization")
    auto_local_localization = LaunchConfiguration("auto_local_localization")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    map_semantics_file = LaunchConfiguration("map_semantics_file")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    log_dir = LaunchConfiguration("log_dir")
    initial_pose_x = LaunchConfiguration("initial_pose_x")
    initial_pose_y = LaunchConfiguration("initial_pose_y")
    initial_pose_yaw = LaunchConfiguration("initial_pose_yaw")
    use_referee_color = LaunchConfiguration("use_referee_color")
    referee_color_topic = LaunchConfiguration("referee_color_topic")
    red_initial_pose_x = LaunchConfiguration("red_initial_pose_x")
    red_initial_pose_y = LaunchConfiguration("red_initial_pose_y")
    red_initial_pose_yaw = LaunchConfiguration("red_initial_pose_yaw")
    blue_initial_pose_x = LaunchConfiguration("blue_initial_pose_x")
    blue_initial_pose_y = LaunchConfiguration("blue_initial_pose_y")
    blue_initial_pose_yaw = LaunchConfiguration("blue_initial_pose_yaw")
    initial_pose_cov_x = LaunchConfiguration("initial_pose_cov_x")
    initial_pose_cov_y = LaunchConfiguration("initial_pose_cov_y")
    initial_pose_cov_yaw = LaunchConfiguration("initial_pose_cov_yaw")
    init_gimbal_scan = LaunchConfiguration("init_gimbal_scan")
    init_gimbal_scan_yaw_vel = LaunchConfiguration("init_gimbal_scan_yaw_vel")
    init_nomotion_interval = LaunchConfiguration("init_nomotion_interval")
    init_timeout_seconds = LaunchConfiguration("init_timeout_seconds")
    localizer_backend = LaunchConfiguration("localizer_backend")
    starting_zones_file = LaunchConfiguration("starting_zones_file")
    zone_half_x = LaunchConfiguration("zone_half_x")
    zone_half_y = LaunchConfiguration("zone_half_y")

    default_log_dir = os.path.abspath(
        os.path.join(
            bringup_dir,
            "..",
            "..",
            "..",
            "..",
            "log",
            "nav_runtime",
            datetime.now().strftime("%Y%m%d_%H%M%S"),
        )
    )
    os.makedirs(default_log_dir, exist_ok=True)

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Use mapping mode when True; saved-map AMCL localization when False",
    )

    declare_auto_global_localization_cmd = DeclareLaunchArgument(
        "auto_global_localization",
        default_value="False",
        description="Opt-in full-map AMCL global initialization (disable on symmetric RM fields)",
    )

    declare_auto_local_localization_cmd = DeclareLaunchArgument(
        "auto_local_localization",
        default_value="True",
        description="Seed AMCL locally around initial_pose_x/y/yaw in saved-map mode",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="map_full2",
        description="Select world name matching map/reality/<world>/<world>.yaml (with flat fallback)",
    )

    declare_map_semantics_file_cmd = DeclareLaunchArgument(
        "map_semantics_file",
        default_value="",
        description="Optional per-map semantics YAML; defaults to <map_stem>.semantics.yaml or semantics.yaml next to map YAML",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value="",
        description="Optional explicit path to map YAML (empty = auto-resolve from world under map/reality/<world>/)",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params_rmsim.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="False",
        description="Whether to start the robot state publisher",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_log_dir_cmd = DeclareLaunchArgument(
        "log_dir",
        default_value=default_log_dir,
        description="Directory used to store ROS runtime log files for this navigation session",
    )

    declare_initial_pose_x_cmd = DeclareLaunchArgument(
        "initial_pose_x",
        default_value="",
        description="Robot initial x in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_initial_pose_y_cmd = DeclareLaunchArgument(
        "initial_pose_y",
        default_value="",
        description="Robot initial y in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_initial_pose_yaw_cmd = DeclareLaunchArgument(
        "initial_pose_yaw",
        default_value="",
        description="Robot initial yaw in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_use_referee_color_cmd = DeclareLaunchArgument(
        "use_referee_color",
        default_value="True",
        description="Auto-select red/blue spawn pose prior from /referee/parsed/common/self_color",
    )

    declare_referee_color_topic_cmd = DeclareLaunchArgument(
        "referee_color_topic",
        default_value="/referee/parsed/common/self_color",
        description="Referee SelfColor topic for red/blue spawn selection",
    )

    declare_red_initial_pose_x_cmd = DeclareLaunchArgument(
        "red_initial_pose_x",
        default_value="",
        description="Red team spawn X in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_red_initial_pose_y_cmd = DeclareLaunchArgument(
        "red_initial_pose_y",
        default_value="",
        description="Red team spawn Y in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_red_initial_pose_yaw_cmd = DeclareLaunchArgument(
        "red_initial_pose_yaw",
        default_value="",
        description="Red team spawn yaw in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_blue_initial_pose_x_cmd = DeclareLaunchArgument(
        "blue_initial_pose_x",
        default_value="",
        description="Blue team spawn X in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_blue_initial_pose_y_cmd = DeclareLaunchArgument(
        "blue_initial_pose_y",
        default_value="",
        description="Blue team spawn Y in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_blue_initial_pose_yaw_cmd = DeclareLaunchArgument(
        "blue_initial_pose_yaw",
        default_value="",
        description="Blue team spawn yaw in map frame (empty = auto from <world>.semantics.yaml)",
    )

    declare_initial_pose_cov_x_cmd = DeclareLaunchArgument(
        "initial_pose_cov_x",
        default_value="0.25",
        description="Initial AMCL X covariance (m^2) for local spawn-pose seeding",
    )

    declare_initial_pose_cov_y_cmd = DeclareLaunchArgument(
        "initial_pose_cov_y",
        default_value="0.25",
        description="Initial AMCL Y covariance (m^2) for local spawn-pose seeding",
    )

    declare_initial_pose_cov_yaw_cmd = DeclareLaunchArgument(
        "initial_pose_cov_yaw",
        default_value="3.0",
        description="Initial AMCL yaw covariance (rad^2); 3.0 covers full 360-deg heading around fixed spawn",
    )

    declare_init_gimbal_scan_cmd = DeclareLaunchArgument(
        "init_gimbal_scan",
        default_value="True",
        description="Slowly rotate yaw gimbal via /gimbal_scan_cmd during AMCL initialization (effective in autonomous/nav mode)",
    )

    declare_init_gimbal_scan_yaw_vel_cmd = DeclareLaunchArgument(
        "init_gimbal_scan_yaw_vel",
        default_value="0.8",
        description="Gimbal yaw scan speed (rad/s) during AMCL initialization",
    )

    declare_init_nomotion_interval_cmd = DeclareLaunchArgument(
        "init_nomotion_interval",
        default_value="0.15",
        description="Interval (s) between AMCL request_nomotion_update calls during initialization",
    )

    declare_init_timeout_seconds_cmd = DeclareLaunchArgument(
        "init_timeout_seconds",
        default_value="35",
        description="Maximum wait time (s) for AMCL initialization convergence",
    )

    declare_localizer_backend_cmd = DeclareLaunchArgument(
        "localizer_backend",
        default_value="correlative_2d",
        description="Cold-start localization backend: correlative_2d (RMSim deterministic) or gaussian_prior",
    )

    declare_starting_zones_file_cmd = DeclareLaunchArgument(
        "starting_zones_file",
        default_value="",
        description="Optional RMSim-format starting-zones.json polygon file",
    )

    declare_zone_half_x_cmd = DeclareLaunchArgument(
        "zone_half_x",
        default_value="",
        description="Half-width X (m) of box starting zone (empty = auto from <world>.semantics.yaml or 1.5)",
    )

    declare_zone_half_y_cmd = DeclareLaunchArgument(
        "zone_half_y",
        default_value="",
        description="Half-height Y (m) of box starting zone (empty = auto from <world>.semantics.yaml or 1.5)",
    )

    ros_log_dir_envvar = SetEnvironmentVariable("ROS_LOG_DIR", log_dir)
    log_info_action = LogInfo(msg=["[NAV] ROS logs will be saved to: ", log_dir])

    # Create our own temporary YAML files that include substitutions

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    def _resolve_and_build_nav_actions(context):
        def _val(cfg):
            return str(cfg.perform(context)).strip()

        def _pick(cli_str, fallback_val):
            return cli_str if cli_str != "" else str(fallback_val)

        # [2027-01-02] 优先按 map/reality/<world>/<world>.yaml（及 map.yaml）按文件夹查找，同时兼容旧平铺路径
        explicit_map = _val(map_yaml_file)
        if explicit_map:
            map_path = Path(explicit_map)
        else:
            world_name = _val(world)
            map_root = Path(bringup_dir) / "map" / "reality"
            map_candidates = [
                map_root / world_name / f"{world_name}.yaml",
                map_root / world_name / "map.yaml",
                map_root / f"{world_name}.yaml",
            ]
            map_path = next((c for c in map_candidates if c.is_file()), map_candidates[0])

        explicit_sem = _val(map_semantics_file)
        if explicit_sem:
            sem_path = Path(explicit_sem)
            if not sem_path.is_file():
                raise FileNotFoundError(f"Specified map_semantics_file not found: {sem_path}")
        else:
            sem_candidates = [
                map_path.with_suffix(".semantics.yaml"),
                map_path.parent / "semantics.yaml",
            ]
            sem_path = next((c for c in sem_candidates if c.is_file()), None)

        sem_data = {}
        if sem_path is not None:
            loaded = yaml.safe_load(sem_path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                sem_data = loaded

        spawns = sem_data.get("spawns", {}) if isinstance(sem_data.get("spawns"), dict) else {}
        red_cfg = spawns.get("red", {}) if isinstance(spawns.get("red"), dict) else {}
        blue_cfg = spawns.get("blue", {}) if isinstance(spawns.get("blue"), dict) else {}
        default_team = str(sem_data.get("default_team", "blue")).strip().lower()
        default_cfg = red_cfg if default_team == "red" else blue_cfg

        # Fallback defaults match map_full2 blue spawn when no semantics file exists
        fb_blue = {"x": -0.50, "y": 0.91, "yaw": 0.05, "zone_half_x": 1.5, "zone_half_y": 1.5}
        fb_red = {"x": 0.0, "y": 0.0, "yaw": 0.0, "zone_half_x": 1.5, "zone_half_y": 1.5}
        fb_def = fb_red if default_team == "red" else fb_blue

        res_red_x = _pick(_val(red_initial_pose_x), red_cfg.get("x", fb_red["x"]))
        res_red_y = _pick(_val(red_initial_pose_y), red_cfg.get("y", fb_red["y"]))
        res_red_yaw = _pick(_val(red_initial_pose_yaw), red_cfg.get("yaw", fb_red["yaw"]))

        res_blue_x = _pick(_val(blue_initial_pose_x), blue_cfg.get("x", fb_blue["x"]))
        res_blue_y = _pick(_val(blue_initial_pose_y), blue_cfg.get("y", fb_blue["y"]))
        res_blue_yaw = _pick(_val(blue_initial_pose_yaw), blue_cfg.get("yaw", fb_blue["yaw"]))

        res_init_x = _pick(_val(initial_pose_x), default_cfg.get("x", fb_def["x"]))
        res_init_y = _pick(_val(initial_pose_y), default_cfg.get("y", fb_def["y"]))
        res_init_yaw = _pick(_val(initial_pose_yaw), default_cfg.get("yaw", fb_def["yaw"]))

        cli_zhx = _val(zone_half_x)
        cli_zhy = _val(zone_half_y)
        res_zhx = _pick(cli_zhx, default_cfg.get("zone_half_x", sem_data.get("zone_half_x", 1.5)))
        res_zhy = _pick(cli_zhy, default_cfg.get("zone_half_y", sem_data.get("zone_half_y", 1.5)))
        res_red_zhx = _pick(cli_zhx, red_cfg.get("zone_half_x", res_zhx))
        res_red_zhy = _pick(cli_zhy, red_cfg.get("zone_half_y", res_zhy))
        res_blue_zhx = _pick(cli_zhx, blue_cfg.get("zone_half_x", res_zhx))
        res_blue_zhy = _pick(cli_zhy, blue_cfg.get("zone_half_y", res_zhy))

        res_zones_file = _val(starting_zones_file)
        if not res_zones_file:
            sem_zones = str(sem_data.get("starting_zones_file", "")).strip()
            if sem_zones:
                zp = Path(sem_zones)
                if not zp.is_absolute():
                    base_dir = sem_path.parent if sem_path is not None else map_path.parent
                    zp = base_dir / zp
                res_zones_file = str(zp)
            else:
                zone_candidates = [
                    map_path.with_suffix(".starting_zones.json"),
                    map_path.parent / "starting_zones.json",
                ]
                auto_zones = next((c for c in zone_candidates if c.is_file()), None)
                if auto_zones is not None:
                    res_zones_file = str(auto_zones)

        sem_source = str(sem_path) if sem_path is not None else "builtin fallback"
        sem_log = LogInfo(
            condition=UnlessCondition(slam),
            msg=(
                f"[NAV] Map semantics ({sem_source}): default({default_team})="
                f"({res_init_x}, {res_init_y}, yaw={res_init_yaw}), "
                f"blue=({res_blue_x}, {res_blue_y}, yaw={res_blue_yaw}), "
                f"red=({res_red_x}, {res_red_y}, yaw={res_red_yaw}), "
                f"zone_half=({res_zhx}, {res_zhy})"
                + (f", starting_zones_file={res_zones_file}" if res_zones_file else "")
            )
        )

        bringup_cmd = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
            launch_arguments={
                "namespace": namespace,
                "slam": slam,
                "use_amcl": "True",
                "map": str(map_path),
                "prior_pcd_file": prior_pcd_file,
                "use_sim_time": use_sim_time,
                "params_file": params_file,
                "autostart": autostart,
                "use_composition": use_composition,
                "use_respawn": use_respawn,
                "initial_pose_x": res_init_x,
                "initial_pose_y": res_init_y,
                "initial_pose_yaw": res_init_yaw,
            }.items(),
        )

        initialize_amcl_cmd = GroupAction(
            condition=UnlessCondition(slam),
            actions=[
                Node(
                    package="pb2025_nav_bringup",
                    executable="amcl_initializer.py",
                    namespace=namespace,
                    condition=IfCondition(
                        PythonExpression(
                            [
                                "'",
                                auto_local_localization,
                                "'.lower() == 'true' and '",
                                auto_global_localization,
                                "'.lower() != 'true'",
                            ]
                        )
                    ),
                    arguments=[
                        "--initial-x",
                        res_init_x,
                        "--initial-y",
                        res_init_y,
                        "--initial-yaw",
                        res_init_yaw,
                        "--default-team",
                        default_team,
                        "--use-referee-color",
                        use_referee_color,
                        "--referee-color-topic",
                        referee_color_topic,
                        "--red-initial-x",
                        res_red_x,
                        "--red-initial-y",
                        res_red_y,
                        "--red-initial-yaw",
                        res_red_yaw,
                        "--blue-initial-x",
                        res_blue_x,
                        "--blue-initial-y",
                        res_blue_y,
                        "--blue-initial-yaw",
                        res_blue_yaw,
                        "--cov-x",
                        initial_pose_cov_x,
                        "--cov-y",
                        initial_pose_cov_y,
                        "--cov-yaw",
                        initial_pose_cov_yaw,
                        "--gimbal-scan",
                        init_gimbal_scan,
                        "--gimbal-scan-yaw-vel",
                        init_gimbal_scan_yaw_vel,
                        "--nomotion-interval",
                        init_nomotion_interval,
                        "--seconds",
                        init_timeout_seconds,
                        "--localizer-backend",
                        localizer_backend,
                        "--starting-zones-file",
                        res_zones_file,
                        "--zone-half-x",
                        res_zhx,
                        "--zone-half-y",
                        res_zhy,
                        "--red-zone-half-x",
                        res_red_zhx,
                        "--red-zone-half-y",
                        res_red_zhy,
                        "--blue-zone-half-x",
                        res_blue_zhx,
                        "--blue-zone-half-y",
                        res_blue_zhy,
                        "--output",
                        PathJoinSubstitution([log_dir, "localization.json"]),
                    ],
                    parameters=[{"use_sim_time": use_sim_time}],
                    remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
                    output="screen",
                ),
                Node(
                    package="pb2025_nav_bringup",
                    executable="amcl_initializer.py",
                    namespace=namespace,
                    condition=IfCondition(auto_global_localization),
                    arguments=[
                        "--globalize",
                        "--gimbal-scan",
                        init_gimbal_scan,
                        "--gimbal-scan-yaw-vel",
                        init_gimbal_scan_yaw_vel,
                        "--nomotion-interval",
                        init_nomotion_interval,
                        "--seconds",
                        init_timeout_seconds,
                        "--output",
                        PathJoinSubstitution([log_dir, "localization.json"]),
                    ],
                    parameters=[{"use_sim_time": use_sim_time}],
                    remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
                    output="screen",
                ),
            ],
        )

        return [sem_log, bringup_cmd, initialize_amcl_cmd]

    resolve_and_launch_nav_cmd = OpaqueFunction(function=_resolve_and_build_nav_actions)

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_auto_global_localization_cmd)
    ld.add_action(declare_auto_local_localization_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_map_semantics_file_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_log_dir_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_initial_pose_x_cmd)
    ld.add_action(declare_initial_pose_y_cmd)
    ld.add_action(declare_initial_pose_yaw_cmd)
    ld.add_action(declare_use_referee_color_cmd)
    ld.add_action(declare_referee_color_topic_cmd)
    ld.add_action(declare_red_initial_pose_x_cmd)
    ld.add_action(declare_red_initial_pose_y_cmd)
    ld.add_action(declare_red_initial_pose_yaw_cmd)
    ld.add_action(declare_blue_initial_pose_x_cmd)
    ld.add_action(declare_blue_initial_pose_y_cmd)
    ld.add_action(declare_blue_initial_pose_yaw_cmd)
    ld.add_action(declare_initial_pose_cov_x_cmd)
    ld.add_action(declare_initial_pose_cov_y_cmd)
    ld.add_action(declare_initial_pose_cov_yaw_cmd)
    ld.add_action(declare_init_gimbal_scan_cmd)
    ld.add_action(declare_init_gimbal_scan_yaw_vel_cmd)
    ld.add_action(declare_init_nomotion_interval_cmd)
    ld.add_action(declare_init_timeout_seconds_cmd)
    ld.add_action(declare_localizer_backend_cmd)
    ld.add_action(declare_starting_zones_file_cmd)
    ld.add_action(declare_zone_half_x_cmd)
    ld.add_action(declare_zone_half_y_cmd)
    ld.add_action(ros_log_dir_envvar)
    ld.add_action(log_info_action)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(resolve_and_launch_nav_cmd)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)

    return ld
