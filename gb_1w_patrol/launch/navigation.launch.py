"""
Launch the Navigation2 stack for GB-1W.

Launches: map_server, AMCL, planner_server, controller_server,
bt_navigator, waypoint_follower, and behavior_server.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("gb_1w_patrol")

    # Launch args
    map_file_arg = DeclareLaunchArgument(
        "map_file",
        default_value="",
        description="Full path to map YAML file",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="false", description="Use simulation time"
    )
    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution([pkg_share, "config", "nav2_params.yaml"]),
        description="Full path to Nav2 params YAML",
    )
    autostart_arg = DeclareLaunchArgument(
        "autostart", default_value="true", description="Auto-start Nav2 lifecycle"
    )

    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
    ]

    return LaunchDescription(
        [
            map_file_arg,
            use_sim_time_arg,
            params_file_arg,
            autostart_arg,
            # ======================================================
            # Map Server
            # ======================================================
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"yaml_filename": LaunchConfiguration("map_file")},
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            # ======================================================
            # AMCL
            # ======================================================
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            # ======================================================
            # Lifecycle Manager (auto-start)
            # ======================================================
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "autostart": LaunchConfiguration("autostart"),
                        "node_names": lifecycle_nodes,
                    }
                ],
            ),
            # ======================================================
            # Planner Server
            # ======================================================
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            # ======================================================
            # Controller Server
            # ======================================================
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            # ======================================================
            # Behavior Tree Navigator
            # ======================================================
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            # ======================================================
            # Waypoint Follower
            # ======================================================
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            # ======================================================
            # Behavior Server (recovery behaviors)
            # ======================================================
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
        ]
    )
