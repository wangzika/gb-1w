#!/usr/bin/env python3
"""
Main patrol controller node for the GB-1W inspection system.

Orchestrates the patrol inspection workflow:
1. Load waypoints from YAML config
2. Navigate to each waypoint using Nav2 Simple Commander
3. Execute inspection actions at each waypoint
4. Monitor safety conditions (battery, faults)
5. Return home on low battery or patrol completion

Also supports manual keyboard teleop mode toggle.
"""

import math
import signal
import sys
import time
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String

from mc_sdk_msg.msg import HighLevelRobotState

from .inspection_logger import InspectionLogger
from .inspection_node import InspectionNode
from .patrol_enums import PatrolEvent, PatrolState
from .patrol_state_machine import PatrolStateMachine
from .waypoint_manager import Waypoint, WaypointManager


def _yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert a yaw angle (radians) to a geometry_msgs/Quaternion."""
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    return q


class PatrolControllerNode(Node):
    """
    Main patrol orchestrator node.

    Owns the patrol state machine, waypoint manager, Nav2 interface,
    and coordinates inspection actions.
    """

    # pylint: disable=too-many-instance-attributes

    def __init__(self):
        super().__init__("patrol_controller")

        # Parameters
        self.declare_parameter("waypoints_file", "")
        self.declare_parameter("patrol_loop", False)
        self.declare_parameter("loop_delay", 30.0)
        self.declare_parameter("goal_tolerance_xy", 0.15)
        self.declare_parameter("goal_tolerance_yaw", 0.1)
        self.declare_parameter("max_retries", 3)
        self.declare_parameter("timeout_per_waypoint", 120.0)
        self.declare_parameter("autostart", False)

        self._waypoints_file = self.get_parameter("waypoints_file").value
        self._patrol_loop = self.get_parameter("patrol_loop").value
        self._loop_delay = self.get_parameter("loop_delay").value
        self._autostart = self.get_parameter("autostart").value

        # Internal components
        self._fsm = PatrolStateMachine()
        self._waypoint_mgr = WaypointManager()
        self._logger = InspectionLogger()

        # Patrol state
        self._current_waypoint_id: int = 0
        self._current_waypoint_index: int = 0
        self._retry_count: int = 0
        self._current_robot_state: Optional[HighLevelRobotState] = None
        self._start_time: float = 0.0
        self._completed_count: int = 0
        self._failed_count: int = 0
        self._battery_pct: float = 100.0

        # Nav2 action client
        self._nav_action_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose"
        )
        self._nav_goal_handle = None
        self._nav_result_received = False
        self._nav_success = False

        # Publishers
        self._state_pub = self.create_publisher(String, "/patrol/state", 10)
        self._status_pub = self.create_publisher(String, "/patrol/status", 10)

        # Subscribers
        self._cmd_sub = self.create_subscription(
            String, "/patrol/cmd", self._cmd_callback, 10
        )
        self._estop_sub = self.create_subscription(
            Bool, "/patrol/emergency_stop", self._estop_callback, 10
        )
        self._robot_state_sub = self.create_subscription(
            HighLevelRobotState, "/highlevel_robotstate", self._state_callback, 10
        )

        # Timers
        self._fsm_timer = self.create_timer(0.1, self._fsm_tick)

        # Register FSM callbacks
        self._register_fsm_callbacks()

        # Inspection node (separate, in-process)
        self._inspection_node = InspectionNode()
        self._inspection_node.set_logger(self._logger)

        # Run ID
        self._run_id = ""

        self.get_logger().info("patrol_controller started (IDLE)")

        # Auto-start if configured
        if self._autostart and self._waypoints_file:
            self.get_logger().info("Auto-starting patrol ...")
            self._fsm.trigger(PatrolEvent.START)

    # ------------------------------------------------------------------
    # FSM callback registration
    # ------------------------------------------------------------------

    def _register_fsm_callbacks(self) -> None:
        """Register enter/exit callbacks for each state."""
        self._fsm.register_enter_callback(PatrolState.LOADING, self._on_enter_loading)
        self._fsm.register_enter_callback(PatrolState.MOVING, self._on_enter_moving)
        self._fsm.register_enter_callback(PatrolState.ARRIVED, self._on_enter_arrived)
        self._fsm.register_enter_callback(
            PatrolState.INSPECTING, self._on_enter_inspecting
        )
        self._fsm.register_enter_callback(PatrolState.RETRY, self._on_enter_retry)
        self._fsm.register_enter_callback(
            PatrolState.RETURNING, self._on_enter_returning
        )
        self._fsm.register_enter_callback(PatrolState.ERROR, self._on_enter_error)
        self._fsm.register_enter_callback(PatrolState.IDLE, self._on_enter_idle)
        self._fsm.register_enter_callback(PatrolState.MANUAL, self._on_enter_manual)

        # Event callbacks
        self._fsm.register_event_callback(
            PatrolEvent.START, lambda: self.get_logger().info("Patrol STARTING")
        )
        self._fsm.register_event_callback(
            PatrolEvent.EMERGENCY_STOP,
            lambda: self.get_logger().error("EMERGENCY STOP!"),
        )

    # ------------------------------------------------------------------
    # State enter handlers
    # ------------------------------------------------------------------

    def _on_enter_loading(self) -> None:
        """Load waypoints file."""
        self.get_logger().info(f"Loading waypoints: {self._waypoints_file}")
        ok = self._waypoint_mgr.load(self._waypoints_file)
        if not ok:
            self.get_logger().error(f"Failed to load waypoints from {self._waypoints_file}")
            self._fsm.trigger(PatrolEvent.LOAD_FAIL)
            return

        errors = self._waypoint_mgr.validate()
        if errors:
            for err in errors:
                self.get_logger().error(f"Waypoint validation error: {err}")
            self._fsm.trigger(PatrolEvent.LOAD_FAIL)
            return

        self._current_waypoint_index = 0
        self._retry_count = 0
        self._completed_count = 0
        self._failed_count = 0
        self._start_time = time.time()
        self._run_id = self._logger.start_run(
            self._waypoint_mgr.config.name if self._waypoint_mgr.config else ""
        )

        self.get_logger().info(
            f"Loaded {self._waypoint_mgr.total_count()} waypoints: "
            f"{self._waypoint_mgr.config.name}"
        )
        self._fsm.trigger(PatrolEvent.LOAD_SUCCESS)

    def _on_enter_moving(self) -> None:
        """Navigate to the current waypoint using Nav2."""
        wp = self._waypoint_mgr.get_waypoint_by_index(self._current_waypoint_index)
        if wp is None:
            self.get_logger().info("No more waypoints. Patrol complete!")
            self._fsm.trigger(PatrolEvent.ALL_COMPLETE)
            return

        self._current_waypoint_id = wp.id
        self.get_logger().info(
            f"Navigating to waypoint {wp.id}: '{wp.name}' "
            f"({wp.pose.x:.2f}, {wp.pose.y:.2f}, yaw={wp.pose.yaw:.2f})"
        )

        # Cancel any existing Nav2 goal
        self._cancel_nav_goal()

        # Build goal pose
        goal = PoseStamped()
        goal.header.frame_id = wp.frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = wp.pose.x
        goal.pose.position.y = wp.pose.y
        goal.pose.position.z = wp.pose.z
        goal.pose.orientation = _yaw_to_quaternion(wp.pose.yaw)

        # Send to Nav2
        self._nav_result_received = False
        self._nav_success = False
        send_goal_future = self._nav_action_client.send_goal_async(
            NavigateToPose.Goal(pose=goal)
        )
        send_goal_future.add_done_callback(self._nav_goal_response_callback)

    def _on_enter_arrived(self) -> None:
        """Waypoint reached, auto-transition to inspection."""
        wp = self._waypoint_mgr.get_waypoint_by_index(self._current_waypoint_index)
        if wp and wp.inspection and wp.inspection.enabled:
            self._fsm.trigger(PatrolEvent.GOAL_REACHED)  # -> INSPECTING
        else:
            # No inspection, move to next waypoint
            self._current_waypoint_index += 1
            self._completed_count += 1
            next_wp = self._waypoint_mgr.get_waypoint_by_index(
                self._current_waypoint_index
            )
            if next_wp:
                self._fsm.force_state(PatrolState.MOVING)
            else:
                self._on_patrol_complete()

    def _on_enter_inspecting(self) -> None:
        """Run inspection at the current waypoint."""
        wp = self._waypoint_mgr.get_waypoint_by_index(self._current_waypoint_index)
        if wp is None or wp.inspection is None:
            self._fsm.trigger(PatrolEvent.INSPECT_FAIL)
            return

        self.get_logger().info(f"Running inspection at '{wp.name}'")
        success = self._inspection_node.run_inspection(
            wp.inspection, wp.name, wp.id
        )

        if success:
            self._completed_count += 1
            self._current_waypoint_index += 1
            next_wp = self._waypoint_mgr.get_waypoint_by_index(
                self._current_waypoint_index
            )
            if next_wp:
                self._fsm.trigger(PatrolEvent.INSPECT_DONE)  # -> MOVING
            else:
                self._on_patrol_complete()
        else:
            self._failed_count += 1
            self._fsm.trigger(PatrolEvent.INSPECT_FAIL)

    def _on_enter_retry(self) -> None:
        """Retry the current waypoint."""
        self._retry_count += 1
        max_retries = 3
        if self._waypoint_mgr.config:
            max_retries = self._waypoint_mgr.config.max_retries

        if self._retry_count <= max_retries:
            self.get_logger().warn(
                f"Retry {self._retry_count}/{max_retries}"
            )
            self._fsm.trigger(PatrolEvent.RETRY_OK)
        else:
            self.get_logger().error(
                f"Max retries ({max_retries}) exceeded. Returning home."
            )
            self._fsm.trigger(PatrolEvent.MAX_RETRIES)

    def _on_enter_returning(self) -> None:
        """Return to home (first waypoint)."""
        home = self._waypoint_mgr.get_home_waypoint()
        if home is None:
            self.get_logger().error("No home waypoint defined!")
            self._fsm.trigger(PatrolEvent.FAULT)
            return

        self.get_logger().info(f"Returning home: '{home.name}'")

        goal = PoseStamped()
        goal.header.frame_id = home.frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = home.pose.x
        goal.pose.position.y = home.pose.y
        goal.pose.position.z = home.pose.z
        goal.pose.orientation = _yaw_to_quaternion(home.pose.yaw)

        self._nav_result_received = False
        self._nav_success = False
        send_goal_future = self._nav_action_client.send_goal_async(
            NavigateToPose.Goal(pose=goal)
        )
        send_goal_future.add_done_callback(self._nav_return_response_callback)

    def _on_enter_error(self) -> None:
        """Error state - publish status and wait for clear."""
        self.get_logger().error("Patrol entered ERROR state")
        self._publish_state()

    def _on_enter_idle(self) -> None:
        """Idle state - reset retries."""
        self._retry_count = 0
        self._publish_state()

    def _on_enter_manual(self) -> None:
        """Manual keyboard teleop mode."""
        self.get_logger().info("Switched to MANUAL mode. Use keyboard_teleop node to control.")

    # ------------------------------------------------------------------
    # Nav2 action callbacks
    # ------------------------------------------------------------------

    def _nav_goal_response_callback(self, future) -> None:
        """Handle Nav2 goal acceptance/rejection."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 goal rejected!")
            self._fsm.trigger(PatrolEvent.FAULT)
            return

        self._nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav_result_callback)

    def _nav_result_callback(self, future) -> None:
        """Handle Nav2 navigation result."""
        result = future.result()
        if result.status == 4:  # SUCCEEDED
            self._nav_success = True
        else:
            self._nav_success = False
        self._nav_result_received = True

    def _nav_return_response_callback(self, future) -> None:
        """Handle Nav2 return-home goal acceptance."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 return-home goal rejected!")
            self._fsm.trigger(PatrolEvent.FAULT)
            return
        self._nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav_return_result_callback)

    def _nav_return_result_callback(self, future) -> None:
        """Handle Nav2 return-home result."""
        result = future.result()
        if result.status == 4:
            self._fsm.trigger(PatrolEvent.HOME_REACHED)
        else:
            self._fsm.trigger(PatrolEvent.FAULT)

    def _cancel_nav_goal(self) -> None:
        """Cancel the current Nav2 goal."""
        if self._nav_goal_handle is not None:
            cancel_future = self._nav_goal_handle.cancel_goal_async()
            self._nav_goal_handle = None

    # ------------------------------------------------------------------
    # FSM tick
    # ------------------------------------------------------------------

    def _fsm_tick(self) -> None:
        """Periodic tick: check Nav2 results, safety conditions."""
        # Check Nav2 result
        if self._fsm.state == PatrolState.MOVING and self._nav_result_received:
            self._nav_result_received = False
            if self._nav_success:
                self.get_logger().info("Goal reached!")
                self._fsm.trigger(PatrolEvent.GOAL_REACHED)
            else:
                self.get_logger().warn("Navigation task failed")
                self._fsm.trigger(PatrolEvent.TIMEOUT)

        # Battery check
        if self._fsm.state in (PatrolState.MOVING, PatrolState.INSPECTING):
            return_threshold = self.get_parameter("goal_tolerance_xy").value
            if self._waypoint_mgr.config:
                return_threshold = self._waypoint_mgr.config.return_on_low_battery
            if self._battery_pct < return_threshold:
                self.get_logger().warn(
                    f"Low battery ({self._battery_pct:.0f}%), returning home"
                )
                self._fsm.trigger(PatrolEvent.LOW_BATTERY)

        # Publish state
        self._publish_state()

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _cmd_callback(self, msg: String) -> None:
        """Handle external patrol commands."""
        cmd_map = {
            "start": PatrolEvent.START,
            "pause": PatrolEvent.PAUSE,
            "resume": PatrolEvent.RESUME,
            "abort": PatrolEvent.CLEAR,
            "stop": PatrolEvent.CLEAR,
            "manual": PatrolEvent.MANUAL_ENTER,
            "exit_manual": PatrolEvent.MANUAL_EXIT,
        }
        event = cmd_map.get(msg.data.lower())
        if event:
            self._fsm.trigger(event)
            self.get_logger().info(f"Command '{msg.data}' -> event {event.name}")
        else:
            self.get_logger().warn(f"Unknown patrol command: '{msg.data}'")

    def _estop_callback(self, msg: Bool) -> None:
        """Handle emergency stop."""
        if msg.data:
            self._fsm.trigger(PatrolEvent.EMERGENCY_STOP)

    def _state_callback(self, msg: HighLevelRobotState) -> None:
        """Track robot state for battery monitoring."""
        self._current_robot_state = msg
        if msg.reserved_uint and len(msg.reserved_uint) > 0:
            self._battery_pct = float(msg.reserved_uint[0])

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _on_patrol_complete(self) -> None:
        """Called when all waypoints are completed."""
        duration = time.time() - self._start_time
        self.get_logger().info(
            f"Patrol complete! {self._completed_count}/{self._waypoint_mgr.total_count()} "
            f"waypoints done in {duration:.1f}s"
        )
        self._logger.log_patrol_report(
            self._waypoint_mgr.total_count(),
            self._completed_count,
            self._failed_count,
            duration,
        )

        if self._patrol_loop:
            self.get_logger().info(f"Looping in {self._loop_delay}s ...")
            time.sleep(self._loop_delay)
            self._current_waypoint_index = 0
            self._retry_count = 0
            self._fsm.force_state(PatrolState.MOVING)
        else:
            self._fsm.trigger(PatrolEvent.ALL_COMPLETE)

    def _publish_state(self) -> None:
        """Publish current patrol state to /patrol/state."""
        msg = String()
        wp = self._waypoint_mgr.get_waypoint_by_index(self._current_waypoint_index)
        wp_name = wp.name if wp else "N/A"
        msg.data = (
            f"state={self._fsm.state.name} "
            f"waypoint={self._current_waypoint_index}/{self._waypoint_mgr.total_count()} "
            f"wp_name='{wp_name}' "
            f"battery={self._battery_pct:.0f}% "
            f"retry={self._retry_count}"
        )
        self._state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = PatrolControllerNode()

    # Graceful shutdown
    def _sigint_handler(sig, frame):
        node.get_logger().info("Shutting down patrol controller ...")
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, _sigint_handler)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
