"""
Waypoint manager for the GB-1W patrol inspection system.

Loads, validates, and manages patrol waypoints from YAML configuration.
"""

import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import yaml


# ------------------------------------------------------------------
# Data classes
# ------------------------------------------------------------------


@dataclass
class WaypointPose:
    """A pose in map coordinates."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0


@dataclass
class ExtraAction:
    """An extra inspection action at a waypoint."""

    action_type: str = ""
    duration: float = 0.0
    params: Dict = field(default_factory=dict)


@dataclass
class InspectionAction:
    """Inspection action configuration for a waypoint."""

    enabled: bool = False
    rotate_360: bool = False
    rotate_duration: float = 15.0
    capture_images: bool = False
    image_count: int = 8
    dwell_time: float = 5.0
    log_sensors: List[str] = field(default_factory=list)
    extra_actions: List[ExtraAction] = field(default_factory=list)


@dataclass
class Waypoint:
    """A single patrol waypoint."""

    id: int = 0
    name: str = ""
    pose: WaypointPose = field(default_factory=WaypointPose)
    frame_id: str = "map"
    inspection: Optional[InspectionAction] = None
    description: str = ""


@dataclass
class PatrolConfig:
    """Global patrol configuration."""

    name: str = "Default Patrol"
    version: str = "1.0"
    default_linear_speed: float = 0.3
    default_angular_speed: float = 0.5
    goal_tolerance_xy: float = 0.15
    goal_tolerance_yaw: float = 0.1
    max_retries: int = 3
    timeout_per_waypoint: float = 120.0
    return_on_low_battery: int = 20


# ------------------------------------------------------------------
# WaypointManager
# ------------------------------------------------------------------


class WaypointManager:
    """Loads, validates, and manages patrol waypoints from YAML."""

    def __init__(self):
        self._config: Optional[PatrolConfig] = None
        self._waypoints: List[Waypoint] = []
        self._source_path: str = ""

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def config(self) -> Optional[PatrolConfig]:
        return self._config

    @property
    def waypoints(self) -> List[Waypoint]:
        return list(self._waypoints)

    @property
    def source_path(self) -> str:
        return self._source_path

    # ------------------------------------------------------------------
    # Load / Validate
    # ------------------------------------------------------------------

    def load(self, yaml_path: str) -> bool:
        """
        Load waypoints from a YAML file. Returns True on success.

        Expected YAML structure:
            patrol_config:
              name: ...
              ...
            waypoints:
              - id: 1
                name: ...
                pose: {x: 0, y: 0, z: 0, yaw: 0}
                ...
        """
        if not os.path.isfile(yaml_path):
            return False

        self._source_path = yaml_path
        with open(yaml_path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        if not data:
            return False

        # Parse patrol_config
        raw_cfg = data.get("patrol_config", {})
        self._config = PatrolConfig(
            name=raw_cfg.get("name", self._config.name if self._config else "Default"),
            version=raw_cfg.get("version", "1.0"),
            default_linear_speed=raw_cfg.get("default_linear_speed", 0.3),
            default_angular_speed=raw_cfg.get("default_angular_speed", 0.5),
            goal_tolerance_xy=raw_cfg.get("goal_tolerance_xy", 0.15),
            goal_tolerance_yaw=raw_cfg.get("goal_tolerance_yaw", 0.1),
            max_retries=raw_cfg.get("max_retries", 3),
            timeout_per_waypoint=raw_cfg.get("timeout_per_waypoint", 120.0),
            return_on_low_battery=raw_cfg.get("return_on_low_battery", 20),
        )

        # Parse waypoints
        self._waypoints = []
        for wp_data in data.get("waypoints", []):
            pose_data = wp_data.get("pose", {})
            wp = Waypoint(
                id=wp_data.get("id", 0),
                name=wp_data.get("name", f"WP_{wp_data.get('id', 0)}"),
                pose=WaypointPose(
                    x=pose_data.get("x", 0.0),
                    y=pose_data.get("y", 0.0),
                    z=pose_data.get("z", 0.0),
                    yaw=pose_data.get("yaw", 0.0),
                ),
                frame_id=wp_data.get("frame_id", "map"),
                description=wp_data.get("description", ""),
            )

            # Parse inspection action if present
            insp = wp_data.get("inspection")
            if insp and insp.get("enabled", False):
                extras = []
                for extra in insp.get("extra_actions", []):
                    extras.append(ExtraAction(
                        action_type=extra.get("type", ""),
                        duration=extra.get("duration", 0.0),
                        params=extra.get("params", {}),
                    ))
                wp.inspection = InspectionAction(
                    enabled=True,
                    rotate_360=insp.get("rotate_360", False),
                    rotate_duration=insp.get("rotate_duration", 15.0),
                    capture_images=insp.get("capture_images", False),
                    image_count=insp.get("image_count", 8),
                    dwell_time=insp.get("dwell_time", 5.0),
                    log_sensors=insp.get("log_sensors", []),
                    extra_actions=extras,
                )

            self._waypoints.append(wp)

        return True

    def validate(self) -> List[str]:
        """Validate loaded waypoints. Returns a list of error messages (empty if valid)."""
        errors = []

        if not self._config:
            errors.append("No patrol_config loaded")
            return errors

        if not self._waypoints:
            errors.append("No waypoints defined")
            return errors

        ids_seen = set()
        for wp in self._waypoints:
            if wp.id in ids_seen:
                errors.append(f"Duplicate waypoint id: {wp.id}")
            ids_seen.add(wp.id)

            if not wp.name:
                errors.append(f"Waypoint {wp.id}: name is empty")
            if wp.frame_id not in ("map", "odom"):
                errors.append(f"Waypoint {wp.id}: unsupported frame_id '{wp.frame_id}'")

            # Pose range checks
            p = wp.pose
            if abs(p.yaw) > 3.1416 * 2:
                errors.append(f"Waypoint {wp.id}: yaw {p.yaw} out of range [-2π, 2π]")

            # Inspection checks
            if wp.inspection and wp.inspection.enabled:
                insp = wp.inspection
                if insp.rotate_duration <= 0:
                    errors.append(f"Waypoint {wp.id}: rotate_duration must be positive")
                if insp.image_count <= 0:
                    errors.append(f"Waypoint {wp.id}: image_count must be positive")

        return errors

    # ------------------------------------------------------------------
    # Query
    # ------------------------------------------------------------------

    def get_waypoint(self, waypoint_id: int) -> Optional[Waypoint]:
        """Get a waypoint by its id."""
        for wp in self._waypoints:
            if wp.id == waypoint_id:
                return wp
        return None

    def get_waypoint_by_index(self, index: int) -> Optional[Waypoint]:
        """Get a waypoint by list index (0-based)."""
        if 0 <= index < len(self._waypoints):
            return self._waypoints[index]
        return None

    def get_next_waypoint(self, current_id: int) -> Optional[Waypoint]:
        """Get the waypoint after the given id, or None if at the end."""
        ids = [wp.id for wp in self._waypoints]
        try:
            idx = ids.index(current_id)
        except ValueError:
            return None
        if idx + 1 < len(self._waypoints):
            return self._waypoints[idx + 1]
        return None

    def get_home_waypoint(self) -> Optional[Waypoint]:
        """Returns the first waypoint as the home position."""
        return self._waypoints[0] if self._waypoints else None

    def total_count(self) -> int:
        """Total number of waypoints."""
        return len(self._waypoints)

    def is_last_waypoint(self, waypoint_id: int) -> bool:
        """Check if this is the last waypoint in the list."""
        ids = [wp.id for wp in self._waypoints]
        try:
            return ids.index(waypoint_id) == len(ids) - 1
        except ValueError:
            return False
