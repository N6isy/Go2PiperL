from __future__ import annotations

import unittest

import numpy as np

from integration.lidar_turn_clearance import (
    odom_points_to_body,
    swept_footprint_clearance,
    translated_footprint_clearance,
)


class LidarTurnClearanceTests(unittest.TestCase):
    def test_direction_specific_sweep_prefers_clear_side(self) -> None:
        obstacle = np.array([[0.35, 0.35, 0.0]], dtype=np.float32)
        left = swept_footprint_clearance(obstacle, turn_sign=1.0)
        right = swept_footprint_clearance(obstacle, turn_sign=-1.0)
        self.assertLess(left, 0.03)
        self.assertGreater(right, 0.09)

    def test_ground_and_self_returns_are_ignored(self) -> None:
        points = np.array([[0.1, 0.1, 0.0], [0.7, 0.0, -0.30]], dtype=np.float32)
        self.assertTrue(np.isinf(swept_footprint_clearance(points, turn_sign=1.0)))

    def test_odom_transform_accounts_for_robot_yaw(self) -> None:
        point = np.array([[2.0, 3.0, 0.5]], dtype=np.float32)
        body = odom_points_to_body(
            point,
            robot_x_m=1.0,
            robot_y_m=3.0,
            robot_z_m=0.5,
            robot_yaw_rad=np.pi / 2.0,
        )
        np.testing.assert_allclose(body[0], [0.0, -1.0, 0.0], atol=1e-6)

    def test_forward_sweep_detects_obstacle_entering_footprint(self) -> None:
        obstacle = np.array([[0.64, 0.0, 0.0]], dtype=np.float32)
        stationary = translated_footprint_clearance(
            obstacle, forward_distance_m=0.0
        )
        advanced = translated_footprint_clearance(
            obstacle, forward_distance_m=0.10
        )
        self.assertGreater(stationary, 0.10)
        self.assertLess(advanced, 0.061)

    def test_forward_sweep_ignores_ground_and_side_obstacles(self) -> None:
        points = np.array(
            [[0.60, 0.0, -0.30], [0.60, 0.50, 0.0]], dtype=np.float32
        )
        clearance = translated_footprint_clearance(
            points, forward_distance_m=0.10
        )
        self.assertGreater(clearance, 0.20)


if __name__ == "__main__":
    unittest.main()
