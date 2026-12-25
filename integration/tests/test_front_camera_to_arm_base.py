from __future__ import annotations

import unittest

from integration.front_camera_to_arm_base import (
    front_optical_to_arm_base,
    load_calibration,
)


class FrontCameraToArmBaseTests(unittest.TestCase):
    def test_optical_origin_maps_to_calibrated_camera_origin(self) -> None:
        result = front_optical_to_arm_base((0.0, 0.0, 0.0), load_calibration())
        expected = (0.365216404321, 0.037316066345, 0.045620331537)
        for actual, wanted in zip(result, expected):
            self.assertAlmostEqual(actual, wanted, places=11)

    def test_known_point_matches_manual_rigid_transform(self) -> None:
        result = front_optical_to_arm_base((0.1, 0.2, 0.5), load_calibration())
        expected = (0.796376666107, -0.0811685413894, -0.2707058077353)
        for actual, wanted in zip(result, expected):
            self.assertAlmostEqual(actual, wanted, places=10)


if __name__ == "__main__":
    unittest.main()
