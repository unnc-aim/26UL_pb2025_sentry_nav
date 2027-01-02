# One-command RMUL 2027 Complete-Form 6m x 1m Slalom Assessment Launch
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    world = LaunchConfiguration("world")
    speed_limit = LaunchConfiguration("speed_limit")
    spin_speed = LaunchConfiguration("spin_speed")
    use_rviz = LaunchConfiguration("use_rviz")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    wait_for_rc = LaunchConfiguration("wait_for_rc")
    params_file = LaunchConfiguration("params_file")

    def _build_slalom_runner(context):
        # [2027-01-02] 优先按 map/reality/<world>/<world>.semantics.yaml（及 semantics.yaml）查找，兼容旧平铺路径
        world_name = str(world.perform(context)).strip()
        map_root = Path(bringup_dir) / "map" / "reality"
        candidates = [
            map_root / world_name / f"{world_name}.semantics.yaml",
            map_root / world_name / "semantics.yaml",
            map_root / f"{world_name}.semantics.yaml",
        ]
        sem_path = next((c for c in candidates if c.is_file()), candidates[0])
        return [
            Node(
                package="pb2025_nav_bringup",
                executable="run_slalom_assessment.py",
                name="rmul_slalom_assessment_runner",
                output="screen",
                on_exit=Shutdown(reason="Slalom runner exited"),
                arguments=[
                    "--log-dir",
                    output,
                    "--semantics-file",
                    str(sem_path),
                    "--bt-xml",
                    os.path.join(
                        bringup_dir, "behavior_trees", "slalom_through_poses.xml"
                    ),
                    "--speed-limit",
                    speed_limit,
                    "--spin-speed",
                    spin_speed,
                    "--wait-for-rc",
                    wait_for_rc,
                ],
            )
        ]

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "rm_navigation_reality_launch.py")
        ),
        launch_arguments={
            "slam": "False",
            "use_referee_color": "False",
            "auto_local_localization": "True",
            "init_gimbal_scan": "False",
            "auto_global_localization": "False",
            "localizer_backend": "correlative_2d",
            "world": world,
            "use_robot_state_pub": use_robot_state_pub,
            "use_rviz": use_rviz,
            "params_file": params_file,
        }.items(),
    )

    output = os.path.expanduser(
        "~/sentry_ws/log/slalom/"
        + time.strftime("%Y%m%d_%H%M%S")
        + f"_{time.time_ns()}"
    )
    output = os.environ.get("RMSIM_SLALOM_LOG", output)
    os.makedirs(output, exist_ok=True)
    recorder = Node(
        package="rmsim_motion_trace",
        executable="motion_trace",
        arguments=[os.path.join(output, "motion.csv")],
        output="screen",
    )
    slalom_runner = OpaqueFunction(function=_build_slalom_runner)

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="field_20261223_235945",
                choices=["field_20261223_235945"],
                description="Slalom map name in map/reality/<world>/ (must have <world>.semantics.yaml or semantics.yaml with slalom_course)",
            ),
            DeclareLaunchArgument(
                "speed_limit",
                default_value="0.0",
                description="Nav2 linear speed cap in m/s (0.0 = full 4.5 m/s RMSim speed; use e.g. 2.0 for cautious first run)",
            ),
            DeclareLaunchArgument(
                "spin_speed",
                default_value="0.0",
                description="Optional /cmd_spin angular velocity in rad/s during slalom",
            ),
            DeclareLaunchArgument("use_rviz", default_value="True"),
            DeclareLaunchArgument("use_robot_state_pub", default_value="True"),
            DeclareLaunchArgument(
                "wait_for_rc", default_value="True", choices=["True"]
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(
                    bringup_dir, "config", "reality", "nav2_params_field.yaml"
                ),
            ),
            recorder,
            slalom_runner,
            nav_launch,
        ]
    )
