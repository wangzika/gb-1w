"""
Launch the GB-1W bridge nodes: cmd_vel_bridge + odom_bridge.

When FAST-LIO2 is active, odom_bridge is disabled (FAST-LIO2 publishes
/odom and /tf directly).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    enable_odom_arg = DeclareLaunchArgument(
        "enable_odom_bridge",
        default_value="true",
        description="Disable when using FAST-LIO2 (which publishes /odom + /tf)",
    )

    return LaunchDescription(
        [
            enable_odom_arg,
            # ========================================================
            # cmd_vel_bridge: Nav2 /cmd_vel -> /highlevel_cmd
            # ========================================================
            Node(
                package="gb_1w_patrol",
                executable="cmd_vel_bridge_node",
                name="cmd_vel_bridge",
                output="screen",
                parameters=[
                    {
                        "linear_scale": 1.0,
                        "angular_scale": 1.0,
                        "max_linear": 0.5,
                        "max_angular": 1.0,
                        "watchdog_timeout": 0.5,
                        "command_rate": 50.0,
                    }
                ],
                remappings=[],
            ),
            # ========================================================
            # odom_bridge: /highlevel_robotstate -> /odom + /tf
            # Disabled when FAST-LIO2 provides odometry
            # ========================================================
            Node(
                package="gb_1w_patrol",
                executable="odom_bridge_node",
                name="odom_bridge",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_odom_bridge")),
                parameters=[
                    {
                        "odom_frame": "odom",
                        "base_frame": "base_link",
                        "publish_tf": True,
                        "publish_rate": 50.0,
                    }
                ],
            ),
        ]
    )
