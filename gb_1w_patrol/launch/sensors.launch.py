"""
Launch sensor drivers for the GB-1W robot.

Supports two Livox driver modes:
  - Standard:  livox_ros2_driver  (Nav2 obstacle detection only)
  - FAST-LIO2: livox_ros_driver2  (FAST-LIO2 odometry + Nav2)
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Whether to use livox_ros_driver2 (for FAST-LIO2) or livox_ros2_driver
    use_fastlio_arg = DeclareLaunchArgument(
        "use_fastlio",
        default_value="false",
        description="Use livox_ros_driver2 (required by FAST-LIO2) instead of livox_ros2_driver",
    )

    # Path to standard Livox ROS2 driver (livox_ros2_driver)
    livox_ros2_pkg = FindPackageShare("livox_ros2_driver")
    livox_ros2_launch = os.path.join(livox_ros2_pkg, "launch", "livox_lidar_launch.py")

    # Path to FAST-LIO2-compatible Livox driver (livox_ros_driver2)
    livox_ros_driver2_pkg = FindPackageShare("livox_ros_driver2")
    livox_ros_driver2_launch = os.path.join(
        livox_ros_driver2_pkg, "launch", "msg_MID360_launch.py"
    )

    return LaunchDescription(
        [
            use_fastlio_arg,
            # When use_fastlio=false: use livox_ros2_driver (standard)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(livox_ros2_launch),
                condition=UnlessCondition(LaunchConfiguration("use_fastlio")),
            ),
            # When use_fastlio=true: use livox_ros_driver2 (FAST-LIO2 compatible)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(livox_ros_driver2_launch),
                condition=IfCondition(LaunchConfiguration("use_fastlio")),
            ),
        ]
    )
