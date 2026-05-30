#!/usr/bin/env python3
"""
Safety monitor node for the GB-1W patrol inspection system.

Monitors:
- Robot heartbeat (connection health)
- Battery level (via reserved_uint in HighLevelRobotState)
- Emergency stop signals

Triggers emergency stop (control_mode=0, passive/damping) when
safety thresholds are exceeded.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from mc_sdk_msg.msg import HighLevelCmd, HighLevelRobotState


class SafetyMonitorNode(Node):
    """
    Monitors safety conditions and triggers emergency stop if needed.

    Subscribes to /highlevel_robotstate for heartbeat and battery data.
    Publishes emergency stop commands to /highlevel_cmd when thresholds
    are exceeded.
    """

    def __init__(self):
        super().__init__("safety_monitor")

        # Parameters
        self.declare_parameter("battery_warn_threshold", 30)
        self.declare_parameter("battery_return_threshold", 20)
        self.declare_parameter("battery_critical_threshold", 10)
        self.declare_parameter("heartbeat_timeout", 2.0)
        self.declare_parameter("check_rate", 1.0)

        self._battery_warn = self.get_parameter("battery_warn_threshold").value
        self._battery_return = self.get_parameter("battery_return_threshold").value
        self._battery_critical = self.get_parameter("battery_critical_threshold").value
        self._heartbeat_timeout = self.get_parameter("heartbeat_timeout").value
        self._check_rate = self.get_parameter("check_rate").value

        # State
        self._battery_pct: float = 100.0
        self._last_heartbeat = self.get_clock().now()
        self._heartbeat_ok = False
        self._stopped = False
        self._warned = False

        # Subscribers
        self._state_sub = self.create_subscription(
            HighLevelRobotState,
            "/highlevel_robotstate",
            self._robot_state_callback,
            10,
        )
        self._estop_sub = self.create_subscription(
            Bool, "/patrol/emergency_stop", self._estop_callback, 10
        )

        # Publishers
        self._cmd_pub = self.create_publisher(HighLevelCmd, "/highlevel_cmd", 10)
        self._status_pub = self.create_publisher(String, "/patrol/safety_status", 10)

        # Timer for heartbeat check
        self._timer = self.create_timer(
            1.0 / self._check_rate, self._check_heartbeat
        )

        self.get_logger().info("safety_monitor started")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _robot_state_callback(self, msg: HighLevelRobotState) -> None:
        """Update heartbeat and read battery from reserved fields."""
        self._last_heartbeat = self.get_clock().now()
        self._heartbeat_ok = True

        # Battery: try reserved_uint[0] if available
        if msg.reserved_uint and len(msg.reserved_uint) > 0:
            self._battery_pct = float(msg.reserved_uint[0])

    def _estop_callback(self, msg: Bool) -> None:
        """Handle external emergency stop request."""
        if msg.data:
            self._trigger_estop("external")
        elif self._stopped:
            # Release stop
            self._release_estop()

    def _check_heartbeat(self) -> None:
        """Periodic heartbeat and battery check."""
        now = self.get_clock().now()
        elapsed = (now - self._last_heartbeat).nanoseconds * 1e-9

        # Heartbeat check
        if self._heartbeat_ok and elapsed > self._heartbeat_timeout:
            self._heartbeat_ok = False
            self.get_logger().error(
                f"Heartbeat lost ({elapsed:.1f}s)! Triggering emergency stop."
            )
            self._trigger_estop("heartbeat_lost")

        # Battery check
        if self._battery_pct <= self._battery_critical and not self._stopped:
            self.get_logger().error(
                f"Battery critical ({self._battery_pct:.0f}%)! Emergency stop."
            )
            self._trigger_estop("battery_critical")
        elif self._battery_pct <= self._battery_return and not self._warned:
            self.get_logger().warn(
                f"Battery low ({self._battery_pct:.0f}%). Return to home recommended."
            )
            self._warned = True
            status = String()
            status.data = "low_battery"
            self._status_pub.publish(status)
        elif self._battery_pct <= self._battery_warn and not self._warned:
            self.get_logger().warn(
                f"Battery warning ({self._battery_pct:.0f}%)."
            )
            self._warned = True

        if self._battery_pct > self._battery_warn:
            self._warned = False

    # ------------------------------------------------------------------
    # Emergency stop
    # ------------------------------------------------------------------

    def _trigger_estop(self, reason: str = "") -> None:
        """Send passive/damping command to robot."""
        cmd = HighLevelCmd()
        cmd.control_mode = 0  # Passive / damping = emergency stop
        cmd.motion_mode = 0
        self._cmd_pub.publish(cmd)
        self._stopped = True
        self.get_logger().error(f"EMERGENCY STOP triggered: {reason}")

        status = String()
        status.data = f"emergency_stop:{reason}"
        self._status_pub.publish(status)

    def _release_estop(self) -> None:
        """Release emergency stop (send zero-velocity instead)."""
        cmd = HighLevelCmd()
        cmd.control_mode = 2  # Back to velocity control
        cmd.motion_mode = 2
        # All zeros = stand still
        self._cmd_pub.publish(cmd)
        self._stopped = False
        self.get_logger().info("Emergency stop released")


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
