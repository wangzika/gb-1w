#!/usr/bin/env python3
"""
HighLevelRobotState to /odom + /tf bridge.

Converts the robot SDK's HighLevelRobotState message to standard ROS2
nav_msgs/Odometry and tf2_msgs/TFMessage, providing the odometry data
chain (odom -> base_link) that Navigation2 requires.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, TransformStamped, TwistWithCovariance
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from mc_sdk_msg.msg import HighLevelRobotState


def _rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles (radians) to a geometry_msgs/Quaternion."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class OdomBridgeNode(Node):
    """
    Converts /highlevel_robotstate to /odom and TF (odom -> base_link).

    The robot SDK reports position and orientation in world frame.
    This node wraps that data as standard ROS2 odometry.
    """

    def __init__(self):
        super().__init__("odom_bridge")

        # Parameters
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_rate", 50.0)

        self._odom_frame = self.get_parameter("odom_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._publish_tf = self.get_parameter("publish_tf").value

        # Subscriber
        self._sub = self.create_subscription(
            HighLevelRobotState,
            "/highlevel_robotstate",
            self._callback,
            10,
        )

        # Publishers
        self._odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        self._last_orientation = Quaternion(w=1.0)

    def _callback(self, msg: HighLevelRobotState) -> None:
        """Convert HighLevelRobotState to Odometry + TF."""
        now = self.get_clock().now().to_msg()

        # --- Orientation from RPY ---
        q = _rpy_to_quaternion(
            float(msg.rpy.x),
            float(msg.rpy.y),
            float(msg.rpy.z),
        )
        self._last_orientation = q

        # --- Odometry message ---
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame

        # Position
        odom.pose.pose.position.x = float(msg.pos.x)
        odom.pose.pose.position.y = float(msg.pos.y)
        odom.pose.pose.position.z = float(msg.pos.z)
        odom.pose.pose.orientation = q

        # Pose covariance (unknown -> large values)
        for i in range(36):
            odom.pose.covariance[i] = 0.0
        odom.pose.covariance[0] = 0.01   # x
        odom.pose.covariance[7] = 0.01   # y
        odom.pose.covariance[14] = 0.01  # z

        # Twist (world velocity)
        odom.twist.twist.linear.x = float(msg.vel_world.x)
        odom.twist.twist.linear.y = float(msg.vel_world.y)
        odom.twist.twist.linear.z = float(msg.vel_world.z)
        odom.twist.twist.angular.x = float(msg.gyro.x)
        odom.twist.twist.angular.y = float(msg.gyro.y)
        odom.twist.twist.angular.z = float(msg.gyro.z)

        for i in range(36):
            odom.twist.covariance[i] = 0.0
        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[7] = 0.05
        odom.twist.covariance[14] = 0.05

        self._odom_pub.publish(odom)

        # --- TF transform (odom -> base_link) ---
        if self._publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = now
            tf_msg.header.frame_id = self._odom_frame
            tf_msg.child_frame_id = self._base_frame
            tf_msg.transform.translation.x = float(msg.pos.x)
            tf_msg.transform.translation.y = float(msg.pos.y)
            tf_msg.transform.translation.z = float(msg.pos.z)
            tf_msg.transform.rotation = q
            self._tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
