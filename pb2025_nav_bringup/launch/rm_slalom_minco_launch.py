# One-command RMUL 2027 6m x 1m Slalom Launch — Continuous MINCO + ROG-Map + 0.15s Gimbal Extrapolation
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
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

    semantics_file = [
        TextSubstitution(text=os.path.join(bringup_dir, "map", "reality", "")),
        world,
        TextSubstitution(text=".semantics.yaml"),
    ]

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "rm_navigation_reality_launch.py")
        ),
        launch_arguments={
            "slam": "False",
            "world": world,
            "use_robot_state_pub": use_robot_state_pub,
            "use_rviz": use_rviz,
            "params_file": params_file,
        }.items(),
    )

    slalom_runner = Node(
        package="pb2025_nav_bringup",
        executable="run_slalom_minco.py",
        name="rmul_slalom_minco_runner",
        output="screen",
        on_exit=Shutdown(reason="MINCO slalom runner exited"),
        arguments=[
            "--semantics-file",
            semantics_file,
            "--bt-xml",
            os.path.join(bringup_dir, "behavior_trees", "slalom_through_poses_minco.xml"),
            "--speed-limit",
            speed_limit,
            "--spin-speed",
            spin_speed,
            "--wait-for-rc",
            wait_for_rc,
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="slalom_6m_20261222",
                description="Slalom map name in map/reality/",
            ),
            DeclareLaunchArgument(
                "speed_limit",
                default_value="0.0",
                description="Nav2 linear speed cap in m/s (0.0 = defer to YAML triple-cap)",
            ),
            DeclareLaunchArgument(
                "spin_speed",
                default_value="0.0",
                description="Optional /cmd_spin angular velocity in rad/s during slalom",
            ),
            DeclareLaunchArgument("use_rviz", default_value="False"),
            DeclareLaunchArgument("use_robot_state_pub", default_value="True"),
            DeclareLaunchArgument("wait_for_rc", default_value="True"),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(
                    bringup_dir, "config", "reality", "nav2_params_minco_slalom_fast.yaml"
                ),
            ),
            nav_launch,
            slalom_runner,
        ]
    )
