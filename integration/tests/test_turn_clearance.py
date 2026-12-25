from __future__ import annotations

import unittest

import numpy as np

from integration.turn_clearance import choose_turn_direction, visible_turn_clearances


class VisibleTurnClearanceTests(unittest.TestCase):
    def test_reports_left_and_right_sectors_independently(self) -> None:
        depth = np.full((480, 640), 2.0, dtype=np.float32)
        depth[100:300, :260] = 0.55
        result = visible_turn_clearances(depth)
        self.assertAlmostEqual(result["left_m"], 0.55, places=2)
        self.assertAlmostEqual(result["right_m"], 2.0, places=2)

    def test_invalid_depth_is_unknown(self) -> None:
        result = visible_turn_clearances(np.zeros((480, 640), dtype=np.float32))
        self.assertIsNone(result["left_m"])
        self.assertIsNone(result["right_m"])

    def test_direction_uses_clearer_side_and_reports_target_side(self) -> None:
        self.assertEqual(
            choose_turn_direction(0.8, 1.4, 0.75),
            (-1.0, "right", "left", 1.4),
        )
        self.assertEqual(
            choose_turn_direction(1.0, 1.0, 0.75),
            (1.0, "left", "right", 1.0),
        )

    def test_direction_fails_closed_when_both_sides_are_blocked(self) -> None:
        self.assertIsNone(choose_turn_direction(0.5, 0.7, 0.75))


if __name__ == "__main__":
    unittest.main()
