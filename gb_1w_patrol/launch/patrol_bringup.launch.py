"""
Master bringup launch for the GB-1W Patrol Inspection System.

Brings up:
1. Sensor drivers (Livox LiDAR) — livox_ros2_driver or livox_ros_driver2
2. FAST-LIO2 LiDAR-inertial odometry (optional, replaces odom_bridge)
3. mc_sdk_bridge (robot SDK <-> ROS2)
4. Bridge nodes (cmd_vel_bridge, odom_bridge if no FAST-LIO2)
5. Navigation2 stack (planner, controller, AMCL, BT navigator)
6. Patrol nodes (patrol_controller, safety_monitor, inspection)

Usage:
    # Standard (robot SDK odometry):
    ros2 launch gb_1w_patrol patrol_bringup.launch.py \
        map_file:=/path/to/map.yaml \
        waypoints_file:=/path/to/waypoints.yaml

    # With FAST-LIO2 odometry (must source ~/ws_slam/install/setup.bash first):
    ros2 launch gb_1w_patrol patrol_bringup.launch.py \
        use_fastlio:=true \
        map_file:=/path/to/map.yaml

Separate terminals (wireless keyboard teleop):
    ros2 run gb_1w_patrol keyboard_teleop_node

Patrol control commands:
    ros2 topic pub /patrol/cmd std_msgs/String "data: 'start'"
    ros2 topic pub /patrol/cmd std_msgs/String "data: 'pause'"
    ros2 topic pub /patrol/cmd std_msgs/String "data: 'resume'"
    ros2 topic pub /patrol/cmd std_msgs/String "data: 'abort'"
    ros2 topic pub /patrol/cmd std_msgs/String "data: 'manual'"
    ros2 topic pub /patrol/cmd std_msgs/String "data: 'exit_manual'"
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("gb_1w_patrol")

    # ----------------------------------------------------------------
    # Launch arguments
    # ----------------------------------------------------------------
    map_file_arg = DeclareLaunchArgument(
        "map_file",
        default_value=PathJoinSubstitution([pkg_share, "maps", "patrol_site.yaml"]),
        description="Full path to the pre-built occupancy grid map YAML",
    )
    waypoints_file_arg = DeclareLaunchArgument(
        "waypoints_file",
        default_value=PathJoinSubstitution([pkg_share, "config", "patrol_waypoints.yaml"]),
        description="Full path to patrol waypoints YAML",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock instead of system clock",
    )
    autostart_arg = DeclareLaunchArgument(
        "autostart",
        default_value="false",
        description="Auto-start patrol on bringup",
    )
    nav2_params_file_arg = DeclareLaunchArgument(
        "nav2_params_file",
        default_value=PathJoinSubstitution([pkg_share, "config", "nav2_params.yaml"]),
        description="Nav2 parameters YAML file",
    )
    # ----------------------------------------------------------------
    # FAST-LIO2 arguments
    # ----------------------------------------------------------------
    use_fastlio_arg = DeclareLaunchArgument(
        "use_fastlio",
        default_value="false",
        description="Use FAST-LIO2 for LiDAR-inertial odometry "
                    "(requires livox_ros_driver2 + fast_lio in ~/ws_slam/)",
    )
    fastlio_params_file_arg = DeclareLaunchArgument(
        "fastlio_params_file",
        default_value="",
        description="FAST-LIO2 YAML config path (empty = use fast_lio package default)",
    )

    # ----------------------------------------------------------------
    # Include sub-launches
    # ----------------------------------------------------------------
    # 1. Sensor drivers (Livox LiDAR)
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [pkg_share, "/launch/sensors.launch.py"]
        ),
        launch_arguments={
            "use_fastlio": LaunchConfiguration("use_fastlio"),
        }.items(),
    )

    # 2. Bridge nodes (cmd_vel_bridge + odom_bridge)
    #    odom_bridge is disabled when FAST-LIO2 provides odometry
    bridges_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [pkg_share, "/launch/bridges.launch.py"]
        ),
        launch_arguments={
            "enable_odom_bridge": PythonExpression(
                ['"false" if "', LaunchConfiguration("use_fastlio"), '" == "true" else "true"']
            ),
        }.items(),
    )

    # 2b. FAST-LIO2 LiDAR-inertial odometry (optional)
    #     Replaces odom_bridge, publishes /Odometry + /tf (odom->base_link)
    try:
        fastlio_pkg_share = FindPackageShare("fast_lio")
        fastlio_default_params = os.path.join(
            fastlio_pkg_share, "config", "mid360.yaml"
        )
        fastlio_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [fastlio_pkg_share, "/launch", "/mapping_mid360.launch.py"]
            ),
            condition=IfCondition(LaunchConfiguration("use_fastlio")),
            launch_arguments={
                "config_file": PythonExpression([
                    '"', LaunchConfiguration("fastlio_params_file"), '" if "',
                    LaunchConfiguration("fastlio_params_file"), '" != "" else "',
                    fastlio_default_params, '"',
                ]),
            }.items(),
        )
    except Exception:
        # fast_lio package not installed — create a no-op placeholder
        fastlio_launch = LogInfo(
            msg="[GB-1W] fast_lio package not found, FAST-LIO2 disabled"
        )

    # 3. Navigation2 stack
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [pkg_share, "/launch/navigation.launch.py"]
        ),
        launch_arguments={
            "map_file": LaunchConfiguration("map_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "params_file": LaunchConfiguration("nav2_params_file"),
            "autostart": "true",
        }.items(),
    )

    # ----------------------------------------------------------------
    # Patrol nodes
    # ----------------------------------------------------------------
    patrol_controller_node = Node(
        package="gb_1w_patrol",
        executable="patrol_controller_node",
        name="patrol_controller",
        output="screen",
        parameters=[
            {
                "waypoints_file": LaunchConfiguration("waypoints_file"),
                "autostart": LaunchConfiguration("autostart"),
                "patrol_loop": False,
                "loop_delay": 30.0,
                "goal_tolerance_xy": 0.15,
                "goal_tolerance_yaw": 0.1,
                "max_retries": 3,
                "timeout_per_waypoint": 120.0,
            }
        ],
    )

    safety_monitor_node = Node(
        package="gb_1w_patrol",
        executable="safety_monitor_node",
        name="safety_monitor",
        output="screen",
        parameters=[
            {
                "battery_warn_threshold": 30,
                "battery_return_threshold": 20,
                "battery_critical_threshold": 10,
                "heartbeat_timeout": 2.0,
                "check_rate": 2.0,
            }
        ],
    )

    inspection_node = Node(
        package="gb_1w_patrol",
        executable="inspection_node",
        name="inspection_node",
        output="screen",
    )

    # ----------------------------------------------------------------
    # Build launch description
    # ----------------------------------------------------------------
    return LaunchDescription(
        [
            map_file_arg,
            waypoints_file_arg,
            use_sim_time_arg,
            autostart_arg,
            nav2_params_file_arg,
            use_fastlio_arg,
            fastlio_params_file_arg,
            # Step 1: Launch sensors first (0s)
            sensors_launch,
            LogInfo(msg="[GB-1W] Sensors started"),
            # Step 2: Launch FAST-LIO2 (if enabled) + bridges (2s)
            TimerAction(
                period=2.0,
                actions=[
                    fastlio_launch,
                    bridges_launch,
                ],
            ),
            LogInfo(msg="[GB-1W] FAST-LIO2/bridges started"),
            # Step 3: Launch Nav2 (4s — needs /odom + /tf from FAST-LIO2 or odom_bridge)
            TimerAction(period=4.0, actions=[navigation_launch]),
            LogInfo(msg="[GB-1W] Navigation2 started"),
            # Step 4: Launch patrol nodes after Nav2 is up
            TimerAction(
                period=8.0,
                actions=[
                    safety_monitor_node,
                    inspection_node,
                    LogInfo(msg="[GB-1W] Safety + Inspection nodes started"),
                ],
            ),
            # Step 5: Launch patrol controller last
            TimerAction(
                period=10.0,
                actions=[
                    patrol_controller_node,
                    LogInfo(
                        msg="[GB-1W] Patrol controller started. "
                        "Send 'ros2 topic pub /patrol/cmd std_msgs/String \"data: 'start'\"' to begin."
                    ),
                ],
            ),
        ]
    )
