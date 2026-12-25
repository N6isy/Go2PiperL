from __future__ import annotations

import unittest

from integration.camera_mount import CameraMount


class CameraMountTests(unittest.TestCase):
    def test_measured_example_projects_to_expected_forward_distance(self) -> None:
        mount = CameraMount()
        point = (0.028, 0.140, 0.520)
        self.assertAlmostEqual(mount.forward_from_camera(point), 0.412, places=3)
        body = mount.optical_to_body(point)
        self.assertAlmostEqual(body[0], 0.591, places=3)

    def test_optical_right_is_body_right(self) -> None:
        mount = CameraMount(lateral_offset_m=0.0, pitch_down_deg=0.0)
        body = mount.optical_to_body((0.1, 0.0, 1.0))
        self.assertAlmostEqual(body[1], -0.1)


if __name__ == "__main__":
    unittest.main()
