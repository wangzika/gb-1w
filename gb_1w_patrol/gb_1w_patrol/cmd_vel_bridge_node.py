#!/usr/bin/env python3
"""
Nav2 /cmd_vel (Twist) to /highlevel_cmd (HighLevelCmd) bridge.

Converts Nav2's standard Twist velocity commands to the robot SDK's
HighLevelCmd message format. Includes a watchdog that automatically
sends zero-velocity when no cmd_vel is received for a configurable timeout,
preventing the robot from continuing on stale commands.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from mc_sdk_msg.msg import HighLevelCmd


class CmdVelBridgeNode(Node):
    """Bridges Nav2 /cmd_vel (Twist) to /highlevel_cmd (HighLevelCmd)."""

    def __init__(self):
        super().__init__("cmd_vel_bridge")

        # Parameters
        self.declare_parameter("linear_scale", 1.0)
        self.declare_parameter("angular_scale", 1.0)
        self.declare_parameter("max_linear", 0.5)
        self.declare_parameter("max_angular", 1.0)
        self.declare_parameter("watchdog_timeout", 0.5)
        self.declare_parameter("command_rate", 50.0)

        self._linear_scale = self.get_parameter("linear_scale").value
        self._angular_scale = self.get_parameter("angular_scale").value
        self._max_linear = self.get_parameter("max_linear").value
        self._max_angular = self.get_parameter("max_angular").value
        self._watchdog_timeout = self.get_parameter("watchdog_timeout").value

        # Subscriber: Nav2 cmd_vel
        self._sub = self.create_subscription(
            Twist, "/cmd_vel", self._cmd_vel_callback, 10
        )

        # Publisher: robot SDK highlevel_cmd
        self._pub = self.create_publisher(HighLevelCmd, "/highlevel_cmd", 10)

        # Watchdog: ensure stop command if no cmd_vel for a while
        self._last_cmd_time = self.get_clock().now()
        self._watchdog_timer = self.create_timer(
            self._watchdog_timeout * 0.5, self._watchdog_tick
        )

        self.get_logger().info("cmd_vel_bridge started")

    def _cmd_vel_callback(self, msg: Twist) -> None:
        """Convert Twist to HighLevelCmd and publish."""
        cmd = HighLevelCmd()
        cmd.control_mode = 2  # velocity control
        cmd.motion_mode = 2  # walk gait
        cmd.cmd_vel.x = self._clamp(
            msg.linear.x * self._linear_scale, self._max_linear
        )
        cmd.cmd_vel.y = self._clamp(
            msg.linear.y * self._linear_scale, self._max_linear
        )
        cmd.cmd_vel.z = 0.0
        cmd.cmd_angular.x = 0.0
        cmd.cmd_angular.y = 0.0
        cmd.cmd_angular.z = self._clamp(
            msg.angular.z * self._angular_scale, self._max_angular
        )

        self._pub.publish(cmd)
        self._last_cmd_time = self.get_clock().now()

    def _watchdog_tick(self) -> None:
        """If no recent cmd_vel, publish zero-velocity stop."""
        elapsed = (
            self.get_clock().now() - self._last_cmd_time
        ).nanoseconds * 1e-9
        if elapsed > self._watchdog_timeout:
            stop = HighLevelCmd()
            stop.control_mode = 2
            stop.motion_mode = 2
            # All zeros → stop
            self._pub.publish(stop)

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        """Clamp a value to [-limit, limit]."""
        return max(-limit, min(limit, value))


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
