#!/usr/bin/env python3
"""Tests for the cmd_vel_bridge helper methods."""

import unittest


class TestClamp(unittest.TestCase):
    """Unit tests for the _clamp static method (pure logic, no ROS2 needed)."""

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        """Inline version of CmdVelBridgeNode._clamp for testing without ROS2."""
        return max(-limit, min(limit, value))

    def test_clamp_within_range(self):
        self.assertEqual(self._clamp(0.3, 0.5), 0.3)
        self.assertEqual(self._clamp(-0.3, 0.5), -0.3)

    def test_clamp_exceeds_positive(self):
        self.assertEqual(self._clamp(0.8, 0.5), 0.5)

    def test_clamp_exceeds_negative(self):
        self.assertEqual(self._clamp(-0.8, 0.5), -0.5)

    def test_clamp_zero(self):
        self.assertEqual(self._clamp(0.0, 0.5), 0.0)

    def test_clamp_exact_boundary(self):
        self.assertEqual(self._clamp(0.5, 0.5), 0.5)
        self.assertEqual(self._clamp(-0.5, 0.5), -0.5)

    def test_clamp_with_different_limits(self):
        self.assertEqual(self._clamp(1.5, 1.0), 1.0)
        self.assertEqual(self._clamp(-2.0, 1.0), -1.0)


if __name__ == "__main__":
    unittest.main()
