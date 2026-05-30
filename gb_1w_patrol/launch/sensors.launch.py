"""
Launch sensor drivers for the GB-1W robot.

References the existing Livox ROS2 driver for LiDAR and expects
camera drivers to be launched separately or included here as needed.
"""

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Path to existing Livox driver launch
    livox_pkg = FindPackageShare("livox_ros2_driver")
    livox_launch = os.path.join(livox_pkg, "launch", "livox_lidar_launch.py")

    return LaunchDescription(
        [
            # Include the existing Livox LiDAR launch
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(livox_launch),
            ),
        ]
    )
