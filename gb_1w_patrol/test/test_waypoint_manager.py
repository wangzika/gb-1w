#!/usr/bin/env python3
"""Tests for the GB-1W waypoint manager."""

import os
import tempfile
import unittest

import yaml

from gb_1w_patrol.waypoint_manager import WaypointManager


class TestWaypointManager(unittest.TestCase):
    """Unit tests for WaypointManager."""

    @staticmethod
    def _write_temp_yaml(content: dict) -> str:
        """Write a dict as YAML to a temp file and return the path."""
        fd, path = tempfile.mkstemp(suffix=".yaml")
        with os.fdopen(fd, "w") as f:
            yaml.dump(content, f)
        return path

    def test_load_basic_waypoints(self):
        content = {
            "patrol_config": {"name": "Test Patrol", "version": "1.0"},
            "waypoints": [
                {"id": 1, "name": "Start", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
                {"id": 2, "name": "Point A", "pose": {"x": 5, "y": 3, "z": 0, "yaw": 1.57}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        self.assertTrue(mgr.load(path))
        self.assertEqual(mgr.total_count(), 2)
        self.assertEqual(mgr.config.name, "Test Patrol")
        os.unlink(path)

    def test_load_with_inspection(self):
        content = {
            "patrol_config": {"name": "Inspect Patrol"},
            "waypoints": [
                {
                    "id": 1,
                    "name": "WP1",
                    "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0},
                    "inspection": {
                        "enabled": True,
                        "rotate_360": True,
                        "rotate_duration": 10.0,
                        "capture_images": True,
                        "image_count": 4,
                        "dwell_time": 2.0,
                        "log_sensors": ["imu", "battery"],
                    },
                },
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        self.assertTrue(mgr.load(path))
        wp = mgr.get_waypoint(1)
        self.assertIsNotNone(wp)
        self.assertIsNotNone(wp.inspection)
        self.assertTrue(wp.inspection.enabled)
        self.assertTrue(wp.inspection.rotate_360)
        self.assertEqual(wp.inspection.image_count, 4)
        os.unlink(path)

    def test_load_nonexistent_file(self):
        mgr = WaypointManager()
        self.assertFalse(mgr.load("/nonexistent/path.yaml"))

    def test_validate_duplicate_ids(self):
        content = {
            "patrol_config": {"name": "Test"},
            "waypoints": [
                {"id": 1, "name": "WP1", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
                {"id": 1, "name": "WP1_dup", "pose": {"x": 1, "y": 1, "z": 0, "yaw": 0}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        errors = mgr.validate()
        self.assertTrue(any("Duplicate" in e for e in errors))
        os.unlink(path)

    def test_get_waypoint_by_id(self):
        content = {
            "patrol_config": {"name": "Test"},
            "waypoints": [
                {"id": 10, "name": "A", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
                {"id": 20, "name": "B", "pose": {"x": 5, "y": 5, "z": 0, "yaw": 3.14}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        self.assertEqual(mgr.get_waypoint(10).name, "A")
        self.assertEqual(mgr.get_waypoint(20).name, "B")
        self.assertIsNone(mgr.get_waypoint(99))
        os.unlink(path)

    def test_get_next_waypoint(self):
        content = {
            "patrol_config": {"name": "Test"},
            "waypoints": [
                {"id": 1, "name": "Start", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
                {"id": 2, "name": "Mid", "pose": {"x": 1, "y": 1, "z": 0, "yaw": 0}},
                {"id": 3, "name": "End", "pose": {"x": 2, "y": 2, "z": 0, "yaw": 0}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        self.assertEqual(mgr.get_next_waypoint(1).id, 2)
        self.assertEqual(mgr.get_next_waypoint(2).id, 3)
        self.assertIsNone(mgr.get_next_waypoint(3))
        os.unlink(path)

    def test_get_home_waypoint(self):
        content = {
            "patrol_config": {"name": "Test"},
            "waypoints": [
                {"id": 5, "name": "Home", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
                {"id": 6, "name": "Away", "pose": {"x": 10, "y": 10, "z": 0, "yaw": 0}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        home = mgr.get_home_waypoint()
        self.assertIsNotNone(home)
        self.assertEqual(home.id, 5)
        os.unlink(path)

    def test_is_last_waypoint(self):
        content = {
            "patrol_config": {"name": "Test"},
            "waypoints": [
                {"id": 1, "name": "First", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
                {"id": 2, "name": "Last", "pose": {"x": 5, "y": 5, "z": 0, "yaw": 0}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        self.assertFalse(mgr.is_last_waypoint(1))
        self.assertTrue(mgr.is_last_waypoint(2))
        os.unlink(path)

    def test_validate_empty(self):
        content = {
            "patrol_config": {"name": "Empty"},
            "waypoints": [],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        errors = mgr.validate()
        self.assertTrue(len(errors) > 0)
        os.unlink(path)

    def test_default_values(self):
        content = {
            "patrol_config": {"name": "Default Test"},
            "waypoints": [
                {"id": 1, "name": "Only", "pose": {"x": 0, "y": 0, "z": 0, "yaw": 0}},
            ],
        }
        path = self._write_temp_yaml(content)
        mgr = WaypointManager()
        mgr.load(path)
        cfg = mgr.config
        self.assertEqual(cfg.default_linear_speed, 0.3)
        self.assertEqual(cfg.default_angular_speed, 0.5)
        self.assertEqual(cfg.max_retries, 3)
        os.unlink(path)


if __name__ == "__main__":
    unittest.main()
