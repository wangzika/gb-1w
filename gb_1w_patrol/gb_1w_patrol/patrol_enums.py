"""
Patrol state and event enumerations for the GB-1W patrol inspection system.
"""

from enum import Enum, auto


class PatrolState(Enum):
    """Patrol state machine states."""

    IDLE = 0
    LOADING = 1
    MOVING = 2
    ARRIVED = 3
    INSPECTING = 4
    RETRY = 5
    RETURNING = 6
    ERROR = 7
    PAUSED = 8
    MANUAL = 9  # Manual keyboard teleop mode

    def __str__(self) -> str:
        return self.name


class PatrolEvent(Enum):
    """Events that trigger state transitions."""

    START = auto()
    LOAD_SUCCESS = auto()
    LOAD_FAIL = auto()
    GOAL_REACHED = auto()
    TIMEOUT = auto()
    LOW_BATTERY = auto()
    FAULT = auto()
    INSPECT_DONE = auto()
    INSPECT_FAIL = auto()
    RETRY_OK = auto()
    MAX_RETRIES = auto()
    HOME_REACHED = auto()
    ALL_COMPLETE = auto()
    EMERGENCY_STOP = auto()
    PAUSE = auto()
    RESUME = auto()
    CLEAR = auto()
    MANUAL_ENTER = auto()  # Switch to manual keyboard control
    MANUAL_EXIT = auto()  # Exit manual control back to IDLE


class ControlMode(Enum):
    """Robot control mode values matching the SDK convention."""

    PASSIVE = 0  # Damping / emergency stop
    VELOCITY = 2  # Velocity control (vx, vy, yaw_rate)


class MotionMode(Enum):
    """Robot motion mode values matching the SDK convention."""

    WALK = 2  # Walk gait
