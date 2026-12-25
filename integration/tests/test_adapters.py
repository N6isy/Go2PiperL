from __future__ import annotations

import unittest
from types import SimpleNamespace

import numpy as np

from integration.adapters import (
    detections_to_navigation_frame,
    rgb_detections_with_bearing,
)
from integration.camera_mount import CameraMount
from vision.perception_runtime.models import CameraIntrinsics


class FakeMask:
    ndim = 2
    shape = (480, 640)


def detection(**overrides):
    values = {
        "instance_id": 7,
        "class_name": "bowl",
        "confidence": 0.92,
        "accepted": True,
        "bearing_deg": -4.0,
        "depth_m": 1.2,
        "status": "depth_verified",
        "mask_pixels": 321,
        "mask_fraction": 0.01,
        "bbox_xyxy": (10, 20, 50, 70),
        "mask": FakeMask(),
    }
    values.update(overrides)
    return SimpleNamespace(**values)


class AdapterTests(unittest.TestCase):
    def test_only_accepted_targets_with_bearing_are_forwarded(self) -> None:
        frame = detections_to_navigation_frame(
            (
                detection(),
                detection(instance_id=8, accepted=False),
                detection(instance_id=9, bearing_deg=None),
            ),
            timestamp_s=12.5,
        )
        self.assertEqual(len(frame.targets), 1)
        self.assertEqual(frame.timestamp_s, 12.5)
        self.assertEqual(frame.targets[0].source_id, "7")
        self.assertEqual(frame.targets[0].image_size, (640, 480))

    def test_rgb_detection_produces_bearing_without_depth(self) -> None:
        mask = np.zeros((480, 640), dtype=bool)
        mask[200:220, 390:410] = True
        raw = SimpleNamespace(
            instance_id=1,
            class_id=0,
            class_name="bowl",
            confidence=0.9,
            mask=mask,
            bbox_xyxy=(390, 200, 410, 220),
        )
        detections = rgb_detections_with_bearing(
            (raw,),
            intrinsics=CameraIntrinsics(615.0, 615.0, 319.5, 239.5, 640, 480),
            minimum_mask_pixels=20,
        )
        self.assertEqual(len(detections), 1)
        self.assertTrue(detections[0].accepted)
        self.assertGreater(detections[0].bearing_deg, 0.0)
        self.assertIsNone(detections[0].depth_m)
        self.assertEqual(detections[0].status, "rgb_only_unverified")

    def test_rgb_detection_rejects_tiny_mask(self) -> None:
        mask = np.zeros((480, 640), dtype=bool)
        mask[10:12, 10:12] = True
        raw = SimpleNamespace(
            instance_id=1,
            class_id=0,
            class_name="bowl",
            confidence=0.9,
            mask=mask,
            bbox_xyxy=(10, 10, 12, 12),
        )
        detection_3d = rgb_detections_with_bearing(
            (raw,),
            intrinsics=CameraIntrinsics(615.0, 615.0, 319.5, 239.5, 640, 480),
            minimum_mask_pixels=20,
        )[0]
        self.assertFalse(detection_3d.accepted)
        self.assertIn("mask_too_small", detection_3d.reject_reasons)

    def test_navigation_uses_mount_corrected_forward_distance(self) -> None:
        item = detection()
        item.position_camera_m = (0.028, 0.140, 0.520)
        frame = detections_to_navigation_frame(
            (item,), camera_mount=CameraMount()
        )
        self.assertAlmostEqual(frame.targets[0].distance_m, 0.412, places=3)


if __name__ == "__main__":
    unittest.main()
