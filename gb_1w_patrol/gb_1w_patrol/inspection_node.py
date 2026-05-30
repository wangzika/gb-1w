#!/usr/bin/env python3
"""
Inspection node for the GB-1W patrol system.

Handles per-waypoint inspection actions:
- 360° in-place rotation while capturing images
- Sensor data snapshots (IMU, battery, position)
- Configurable dwell time at each waypoint
- Extra custom actions
"""

import math
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool

# Try to import OpenCV (optional)
try:
    import cv2
    import numpy as np

    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False

from mc_sdk_msg.msg import HighLevelCmd, HighLevelRobotState

from .inspection_logger import InspectionLogger
from .waypoint_manager import InspectionAction


class InspectionNode(Node):
    """
    Handles per-waypoint inspection actions.

    Actions:
    - Rotate 360° in place while capturing images
    - Dwell (pause) at waypoint
    - Log sensor data snapshots
    - Execute extra custom actions
    """

    def __init__(self):
        super().__init__("inspection_node")

        # Publisher: robot commands
        self._cmd_pub = self.create_publisher(HighLevelCmd, "/highlevel_cmd", 10)

        # Subscribers: camera + robot state
        self._img_sub = self.create_subscription(
            CompressedImage,
            "/image_raw/compressed",
            self._image_callback,
            10,
        )
        self._state_sub = self.create_subscription(
            HighLevelRobotState,
            "/highlevel_robotstate",
            self._state_callback,
            10,
        )

        # State
        self._current_image: Optional["np.ndarray"] = None
        self._current_robot_state: Optional[HighLevelRobotState] = None
        self._capturing: bool = False
        self._captured_images: List["np.ndarray"] = []
        self._camera_image_count: int = 0
        self._inspection_running: bool = False

        # Logger
        self._logger = InspectionLogger()

        self.get_logger().info("inspection_node started")

    # ------------------------------------------------------------------
    # Sensor callbacks
    # ------------------------------------------------------------------

    def _image_callback(self, msg: CompressedImage) -> None:
        """Buffer the latest camera image."""
        self._camera_image_count += 1

        if not self._capturing or not HAS_CV2:
            return

        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is not None:
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                self._current_image = rgb
        except Exception as e:
            self.get_logger().warn(f"Image decode failed: {e}")

    def _state_callback(self, msg: HighLevelRobotState) -> None:
        """Buffer the latest robot state."""
        self._current_robot_state = msg

    # ------------------------------------------------------------------
    # Main inspection runner
    # ------------------------------------------------------------------

    def run_inspection(
        self,
        action: InspectionAction,
        waypoint_name: str = "",
        waypoint_id: int = 0,
    ) -> bool:
        """
        Execute the full inspection sequence at a waypoint.

        Returns True on success.
        """
        if self._inspection_running:
            self.get_logger().warn("Inspection already running, skipping")
            return False

        self._inspection_running = True
        self._captured_images = []
        success = True

        self.get_logger().info(
            f"Inspection start: {waypoint_name} (id={waypoint_id})"
        )

        # Setup logging
        self._logger.start_waypoint(waypoint_name, waypoint_id)

        try:
            # Step 1: 360° rotation + image capture
            if action.rotate_360 and action.capture_images:
                self.get_logger().info(
                    f"Rotating 360° over {action.rotate_duration:.1f}s, "
                    f"capturing {action.image_count} images"
                )
                self._rotate_and_capture(
                    action.rotate_duration, action.image_count
                )
                # Save captured images
                for img in self._captured_images:
                    self._logger.save_image(img)
            elif action.capture_images:
                # Capture stationary images during dwell
                self._capturing = True
                time.sleep(1.0)  # Let camera buffer fill
                for _ in range(action.image_count):
                    if self._current_image is not None:
                        self._logger.save_image(self._current_image)
                    time.sleep(action.dwell_time / max(action.image_count, 1))
                self._capturing = False

            # Step 2: Dwell
            if action.dwell_time > 0:
                self.get_logger().info(f"Dwelling for {action.dwell_time:.1f}s")
                time.sleep(action.dwell_time)

            # Step 3: Sensor data snapshot
            snapshot = self._build_sensor_snapshot(action.log_sensors)
            self._logger.log_sensor_snapshot(snapshot)

            # Step 4: Extra actions
            for extra in action.extra_actions:
                self.get_logger().info(
                    f"Extra action: {extra.action_type} ({extra.duration}s)"
                )
                time.sleep(extra.duration)

            # Write report
            self._logger.log_inspection_report(
                waypoint_id, waypoint_name, True,
                details={"images_captured": len(self._captured_images)},
            )

        except Exception as e:
            self.get_logger().error(f"Inspection failed: {e}")
            self._logger.log_inspection_report(
                waypoint_id, waypoint_name, False, details={"error": str(e)}
            )
            success = False

        finally:
            self._inspection_running = False

        return success

    # ------------------------------------------------------------------
    # Rotation + capture
    # ------------------------------------------------------------------

    def _rotate_and_capture(self, duration: float, image_count: int) -> None:
        """
        Rotate 360° in place while capturing images at regular intervals.

        The rotation is done by sending a constant angular velocity command
        via /highlevel_cmd. Images are captured on a separate timer.
        """
        if not HAS_CV2:
            self.get_logger().warn("OpenCV not available, skipping image capture")
            # Still rotate, but no capture
            self._rotate_only(duration)
            return

        yaw_rate = 2.0 * math.pi / duration
        interval = duration / max(image_count, 1)

        cmd = HighLevelCmd()
        cmd.control_mode = 2  # velocity control
        cmd.motion_mode = 2  # walk gait
        cmd.cmd_angular.z = yaw_rate

        # Start capturing
        self._capturing = True
        self._captured_images = []

        start = time.time()
        next_capture = start + interval

        # Publish rotation command at ~50 Hz
        rate = 0.02  # 50 Hz

        while time.time() - start < duration:
            self._cmd_pub.publish(cmd)

            # Capture on interval
            if time.time() >= next_capture and self._current_image is not None:
                self._captured_images.append(self._current_image.copy())
                next_capture += interval
                self.get_logger().info(
                    f"Captured image {len(self._captured_images)}/{image_count}"
                )

            time.sleep(rate)

        # Stop rotation
        self._capturing = False
        cmd.cmd_angular.z = 0.0
        self._cmd_pub.publish(cmd)
        time.sleep(0.5)  # Let robot settle

    def _rotate_only(self, duration: float) -> None:
        """Rotate without capturing images."""
        yaw_rate = 2.0 * math.pi / duration
        cmd = HighLevelCmd()
        cmd.control_mode = 2
        cmd.motion_mode = 2
        cmd.cmd_angular.z = yaw_rate

        start = time.time()
        rate = 0.02
        while time.time() - start < duration:
            self._cmd_pub.publish(cmd)
            time.sleep(rate)

        cmd.cmd_angular.z = 0.0
        self._cmd_pub.publish(cmd)
        time.sleep(0.5)

    # ------------------------------------------------------------------
    # Sensor snapshot
    # ------------------------------------------------------------------

    def _build_sensor_snapshot(self, sensor_list: List[str]) -> dict:
        """Build a sensor data snapshot dict from current state."""
        snapshot = {}
        state = self._current_robot_state

        if state is None:
            return {"error": "No robot state available"}

        for sensor in sensor_list:
            if sensor == "imu":
                snapshot["imu"] = {
                    "acc": {"x": state.acc.x, "y": state.acc.y, "z": state.acc.z},
                    "gyro": {"x": state.gyro.x, "y": state.gyro.y, "z": state.gyro.z},
                    "rpy": {"roll": state.rpy.x, "pitch": state.rpy.y, "yaw": state.rpy.z},
                }
            elif sensor == "position":
                snapshot["position"] = {
                    "x": state.pos.x, "y": state.pos.y, "z": state.pos.z
                }
            elif sensor == "velocity":
                snapshot["velocity"] = {
                    "vx": state.vel_world.x,
                    "vy": state.vel_world.y,
                    "vz": state.vel_world.z,
                }
            elif sensor == "battery":
                battery = 0
                if state.reserved_uint and len(state.reserved_uint) > 0:
                    battery = state.reserved_uint[0]
                snapshot["battery_percent"] = battery

        return snapshot

    # ------------------------------------------------------------------
    # Public helpers
    # ------------------------------------------------------------------

    def set_logger(self, logger: InspectionLogger) -> None:
        """Share an external InspectionLogger instance."""
        self._logger = logger

    @property
    def is_running(self) -> bool:
        return self._inspection_running


def main(args=None):
    rclpy.init(args=args)
    node = InspectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
