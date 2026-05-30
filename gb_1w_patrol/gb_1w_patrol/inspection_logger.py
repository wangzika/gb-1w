#!/usr/bin/env python3
"""
Inspection logger for the GB-1W patrol system.

Writes structured inspection data (images, sensor snapshots) to disk
in timestamped directories.
"""

import json
import os
import time
from datetime import datetime
from typing import Any, Dict, List, Optional

import numpy as np


class InspectionLogger:
    """
    Logs patrol inspection data to disk.

    Directory structure:
        ~/patrol_logs/<run_id>/<waypoint_name>/
            images/
                0000.png
                0001.png
                ...
            sensor_snapshot.json
            inspection_report.json
    """

    def __init__(self, log_root: str = "~/patrol_logs"):
        self._log_root = os.path.expanduser(log_root)
        self._run_id: str = ""
        self._current_waypoint_dir: str = ""
        self._image_dir: str = ""
        self._image_counter: int = 0

    # ------------------------------------------------------------------
    # Run lifecycle
    # ------------------------------------------------------------------

    def start_run(self, patrol_name: str = "") -> str:
        """Begin a new patrol run. Returns the run_id."""
        self._run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        if patrol_name:
            self._run_id += f"_{patrol_name.replace(' ', '_')}"
        run_dir = os.path.join(self._log_root, self._run_id)
        os.makedirs(run_dir, exist_ok=True)
        return self._run_id

    def start_waypoint(self, waypoint_name: str, waypoint_id: int) -> None:
        """Set up directories for the current waypoint."""
        safe_name = f"{waypoint_id:02d}_{waypoint_name.replace(' ', '_')}"
        self._current_waypoint_dir = os.path.join(
            self._log_root, self._run_id, safe_name
        )
        self._image_dir = os.path.join(self._current_waypoint_dir, "images")
        os.makedirs(self._image_dir, exist_ok=True)
        self._image_counter = 0

    # ------------------------------------------------------------------
    # Data recording
    # ------------------------------------------------------------------

    def save_image(self, image: np.ndarray) -> str:
        """
        Save an image (numpy array RGB) as PNG.

        Returns the saved file path.
        """
        if image is None or image.size == 0:
            return ""

        filename = f"{self._image_counter:04d}.png"
        filepath = os.path.join(self._image_dir, filename)

        try:
            import cv2
            # Convert RGB to BGR for OpenCV
            if image.ndim == 3 and image.shape[2] == 3:
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.imwrite(filepath, image)
        except ImportError:
            # Fallback: save raw numpy array
            np.save(filepath.replace(".png", ".npy"), image)

        self._image_counter += 1
        return filepath

    def log_sensor_snapshot(self, data: Dict[str, Any]) -> None:
        """Save a sensor data snapshot as JSON."""
        filepath = os.path.join(
            self._current_waypoint_dir, "sensor_snapshot.json"
        )
        # Convert numpy types for JSON serialization
        safe_data = self._make_json_safe(data)
        safe_data["timestamp"] = time.time()
        safe_data["timestamp_iso"] = datetime.now().isoformat()
        with open(filepath, "w", encoding="utf-8") as f:
            json.dump(safe_data, f, indent=2, ensure_ascii=False)

    def log_inspection_report(
        self,
        waypoint_id: int,
        waypoint_name: str,
        success: bool,
        details: Optional[Dict[str, Any]] = None,
    ) -> None:
        """Write inspection report for a completed waypoint."""
        report = {
            "waypoint_id": waypoint_id,
            "waypoint_name": waypoint_name,
            "success": success,
            "timestamp_iso": datetime.now().isoformat(),
            "images_captured": self._image_counter,
            "details": details or {},
        }
        filepath = os.path.join(
            self._current_waypoint_dir, "inspection_report.json"
        )
        with open(filepath, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2, ensure_ascii=False)

    def log_patrol_report(
        self,
        total_waypoints: int,
        completed: int,
        failed: int,
        duration_s: float,
        details: Optional[Dict[str, Any]] = None,
    ) -> None:
        """Write the final patrol report."""
        report = {
            "run_id": self._run_id,
            "total_waypoints": total_waypoints,
            "completed": completed,
            "failed": failed,
            "duration_seconds": duration_s,
            "timestamp_iso": datetime.now().isoformat(),
            "details": details or {},
        }
        filepath = os.path.join(
            self._log_root, self._run_id, "patrol_report.json"
        )
        with open(filepath, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2, ensure_ascii=False)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _make_json_safe(obj: Any) -> Any:
        """Recursively convert numpy types to native Python types."""
        if isinstance(obj, dict):
            return {k: InspectionLogger._make_json_safe(v) for k, v in obj.items()}
        if isinstance(obj, (list, tuple)):
            return [InspectionLogger._make_json_safe(v) for v in obj]
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        if isinstance(obj, (np.integer,)):
            return int(obj)
        if isinstance(obj, (np.floating,)):
            return float(obj)
        if isinstance(obj, np.bool_):
            return bool(obj)
        return obj
