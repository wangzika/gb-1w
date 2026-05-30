#!/usr/bin/env python3
"""
Keyboard teleop (wireless remote control) node for the GB-1W robot.

Provides wireless keyboard control via SSH or remote terminal.
Supports standard WASD/QE controls mapped to walk-gait velocity commands.

Controls:
    w / ↑       - Forward (+vx)
    s / ↓       - Backward (-vx)
    a / ←       - Left strafe (+vy)
    d / →       - Right strafe (-vy)
    q           - Rotate left (+yaw_rate)
    e           - Rotate right (-yaw_rate)
    SPACE       - Stop (zero velocity)
    1           - Stand up
    2           - Lie down
    0           - Passive / emergency stop

    +/-         - Increase/decrease speed
    CTRL+C      - Quit

Uses the keyboard library for non-blocking key reading.
Works over SSH (keyboard calls are server-side).

Usage:
    ros2 run gb_1w_patrol keyboard_teleop_node
    ros2 run gb_1w_patrol keyboard_teleop_node --ros-args -p max_linear:=0.5
"""

import os
import select
import sys
import termios
import threading
import tty
import time

import rclpy
from rclpy.node import Node
from mc_sdk_msg.msg import HighLevelCmd


# ------------------------------------------------------------------
# Keyboard input (Linux/WSL only)
# ------------------------------------------------------------------

class KeyboardReader:
    """Non-blocking keyboard input reader for Linux terminals."""

    def __init__(self):
        self._old_settings = None
        self._running = False
        self._thread: threading.Thread = None
        self._key_buffer: list = []

    def start(self) -> None:
        """Start the keyboard reading thread."""
        if os.name != "posix":
            return  # Windows not supported for non-blocking termios
        self._old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop reading and restore terminal settings."""
        self._running = False
        if self._old_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old_settings)
            self._old_settings = None

    def _read_loop(self) -> None:
        while self._running:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                try:
                    ch = sys.stdin.read(1)
                    self._key_buffer.append(ch)
                except Exception:
                    pass

    def get_key(self) -> str:
        """Get the next buffered keypress, or empty string."""
        if self._key_buffer:
            return self._key_buffer.pop(0)
        return ""


# ------------------------------------------------------------------
# Keyboard Teleop Node
# ------------------------------------------------------------------


class KeyboardTeleopNode(Node):
    """
    Keyboard teleoperation node for GB-1W.

    Publishes HighLevelCmd to /highlevel_cmd based on keyboard input.
    """

    def __init__(self):
        super().__init__("keyboard_teleop")

        # Parameters
        self.declare_parameter("max_linear", 0.5)
        self.declare_parameter("max_angular", 1.0)
        self.declare_parameter("linear_step", 0.05)
        self.declare_parameter("angular_step", 0.1)
        self.declare_parameter("command_rate", 50.0)

        self._max_linear = self.get_parameter("max_linear").value
        self._max_angular = self.get_parameter("max_angular").value
        self._linear_step = self.get_parameter("linear_step").value
        self._angular_step = self.get_parameter("angular_step").value
        self._rate = self.get_parameter("command_rate").value

        # Current velocity
        self._vx = 0.0
        self._vy = 0.0
        self._yaw_rate = 0.0

        # Speed multiplier
        self._speed_mult = 1.0

        # Publisher
        self._pub = self.create_publisher(HighLevelCmd, "/highlevel_cmd", 10)

        # Keyboard
        self._keyboard = KeyboardReader()
        self._keyboard.start()

        # Control loop timer
        self._timer = self.create_timer(1.0 / self._rate, self._control_loop)

        # Status timer (show info periodically)
        self._status_timer = self.create_timer(2.0, self._print_status)

        self._print_help()
        self.get_logger().info("Keyboard teleop ready. Use WASD to control, Ctrl+C to quit.")

    def _print_help(self) -> None:
        msg = """
╔══════════════════════════════════════════════════════════╗
║            GB-1W Keyboard Teleop Controls                ║
╠══════════════════════════════════════════════════════════╣
║  Movement:                                               ║
║    w / ↑  - Forward          s / ↓  - Backward          ║
║    a / ←  - Strafe Left      d / →  - Strafe Right      ║
║    q      - Rotate Left      e      - Rotate Right      ║
║    SPACE  - STOP (zero velocity)                         ║
║                                                          ║
║  Posture:                                                ║
║    1      - Stand Up                                     ║
║    2      - Lie Down                                     ║
║    0      - PASSIVE (emergency stop)                     ║
║                                                          ║
║  Speed:                                                  ║
║    + / =  - Increase speed                               ║
║    - / _  - Decrease speed                               ║
║                                                          ║
║  CTRL+C   - Quit                                         ║
╚══════════════════════════════════════════════════════════╝
"""
        print(msg)

    def _print_status(self) -> None:
        """Print current teleop status."""
        motion = "STOPPED"
        if abs(self._vx) > 0.001 or abs(self._vy) > 0.001 or abs(self._yaw_rate) > 0.001:
            motion = f"MOVING (vx={self._vx:.2f}, vy={self._vy:.2f}, yaw={self._yaw_rate:.2f})"
        self.get_logger().info(
            f"[Teleop] {motion} | speed={self._speed_mult:.1f}x | "
            f"max_linear={self._max_linear * self._speed_mult:.2f}m/s"
        )

    def _control_loop(self) -> None:
        """Main control loop: read key, update velocity, publish command."""
        # Process all buffered keys
        keys_processed = 0
        while True:
            key = self._keyboard.get_key()
            if not key:
                break
            self._process_key(key)
            keys_processed += 1

        # Publish current command
        cmd = HighLevelCmd()
        cmd.control_mode = 2  # velocity control
        cmd.motion_mode = 2  # walk gait
        cmd.cmd_vel.x = self._vx * self._speed_mult
        cmd.cmd_vel.y = self._vy * self._speed_mult
        cmd.cmd_vel.z = 0.0
        cmd.cmd_angular.x = 0.0
        cmd.cmd_angular.y = 0.0
        cmd.cmd_angular.z = self._yaw_rate * self._speed_mult
        self._pub.publish(cmd)

    def _process_key(self, key: str) -> None:
        """Process a single keyboard input."""
        # Arrow keys are multi-character escape sequences
        # ↑ = \x1b[A, ↓ = \x1b[B, → = \x1b[C, ← = \x1b[D but we handle single chars

        if key == "w" or key == "W":
            self._vx = self._max_linear
        elif key == "s" or key == "S":
            self._vx = -self._max_linear
        elif key == "a" or key == "A":
            self._vy = self._max_linear  # SDK: vy positive = left
        elif key == "d" or key == "D":
            self._vy = -self._max_linear  # SDK: vy negative = right
        elif key == "q" or key == "Q":
            self._yaw_rate = self._max_angular
        elif key == "e" or key == "E":
            self._yaw_rate = -self._max_angular
        elif key == " ":
            # STOP
            self._vx = 0.0
            self._vy = 0.0
            self._yaw_rate = 0.0
        elif key == "+" or key == "=":
            self._speed_mult = min(3.0, self._speed_mult + 0.1)
            self.get_logger().info(f"Speed: {self._speed_mult:.1f}x")
        elif key == "-" or key == "_":
            self._speed_mult = max(0.1, self._speed_mult - 0.1)
            self.get_logger().info(f"Speed: {self._speed_mult:.1f}x")
        elif key == "1":
            self._send_posture_cmd(stand_up=True)
        elif key == "2":
            self._send_posture_cmd(lie_down=True)
        elif key == "0":
            self._send_estop()

    def _send_posture_cmd(self, stand_up=False, lie_down=False) -> None:
        """
        Send posture change command.

        Uses control_mode=2 with appropriate motion_mode.
        stand_up -> motion_mode specific to stand
        lie_down -> motion_mode specific to lie
        """
        cmd = HighLevelCmd()
        cmd.control_mode = 2
        if stand_up:
            cmd.motion_mode = 1  # Stand up
            self.get_logger().info("STAND UP")
        elif lie_down:
            cmd.motion_mode = 0  # Lie down
            self.get_logger().info("LIE DOWN")
        self._pub.publish(cmd)

    def _send_estop(self) -> None:
        """Send emergency stop (passive mode)."""
        cmd = HighLevelCmd()
        cmd.control_mode = 0  # Passive / damping
        cmd.motion_mode = 0
        self._pub.publish(cmd)
        self.get_logger().error("EMERGENCY STOP (passive mode)")

    def destroy_node(self) -> None:
        self._keyboard.stop()
        # Send stop command before shutting down
        cmd = HighLevelCmd()
        cmd.control_mode = 2
        cmd.motion_mode = 2
        self._pub.publish(cmd)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
