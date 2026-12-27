from __future__ import annotations

import cv2
import numpy as np

from basket_rgbd_detector import YellowBasketDetector
from camera_intrinsics import CameraIntrinsics


def intrinsics() -> CameraIntrinsics:
    return CameraIntrinsics(500.0, 500.0, 320.0, 240.0, 640, 480)


def test_detects_large_yellow_basket_with_aligned_depth() -> None:
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (180, 150), (460, 370), (0, 220, 255), -1)
    depth = np.zeros((480, 640), dtype=np.float32)
    depth[150:371, 180:461] = 0.80
    result = YellowBasketDetector().detect(color, depth, intrinsics())
    assert result is not None
    assert abs(result.depth_m - 0.80) < 1.0e-4
    assert abs(result.bearing_deg) < 0.5


def test_rejects_small_yellow_cube() -> None:
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (300, 220), (340, 260), (0, 220, 255), -1)
    depth = np.ones((480, 640), dtype=np.float32)
    assert YellowBasketDetector().detect(color, depth, intrinsics()) is None


def test_rejects_incoherent_depth() -> None:
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (180, 150), (460, 370), (0, 220, 255), -1)
    depth = np.zeros((480, 640), dtype=np.float32)
    depth[150:260, 180:461] = 0.5
    depth[260:371, 180:461] = 1.5
    assert YellowBasketDetector().detect(color, depth, intrinsics()) is None


def test_reports_narrow_right_edge_basket_as_clipped_cue() -> None:
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (570, 100), (639, 479), (0, 220, 255), -1)
    depth = np.zeros((480, 640), dtype=np.float32)
    depth[100:480, 570:640] = 0.55
    result = YellowBasketDetector().detect(color, depth, intrinsics())
    assert result is not None
    assert result.clipped
    assert result.narrow_side_fragment
    assert not result.fills_lateral_view
    assert result.bbox_xyxy[0] >= 570


def test_wide_one_sided_yellow_patch_is_still_only_an_edge_cue() -> None:
    # Regression: a non-basket yellow patch occupied ~31% of the image in
    # the 2026-09-26 live camera view; the old 25% cutoff admitted motion.
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (0, 110), (200, 310), (0, 220, 255), -1)
    depth = np.full((480, 640), 0.75, dtype=np.float32)
    result = YellowBasketDetector().detect(color, depth, intrinsics())
    assert result is not None
    assert result.narrow_side_fragment
    assert not result.fills_lateral_view


def test_full_width_near_basket_is_not_a_narrow_edge_cue() -> None:
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (0, 100), (639, 479), (0, 220, 255), -1)
    depth = np.full((480, 640), 0.40, dtype=np.float32)
    result = YellowBasketDetector().detect(color, depth, intrinsics())
    assert result is not None
    assert result.clipped
    assert result.fills_lateral_view
    assert not result.narrow_side_fragment


def test_rejects_narrow_yellow_stripe_away_from_image_edge() -> None:
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (360, 100), (429, 479), (0, 220, 255), -1)
    depth = np.full((480, 640), 0.55, dtype=np.float32)
    assert YellowBasketDetector().detect(color, depth, intrinsics()) is None


def test_detects_angled_full_basket_seeing_both_near_and_inner_back_wall() -> None:
    """回归实机 40° 下俯正对长方形大黄篮：同时拍到近壁 (0.68m) 与篮内远端黄色后壁 (1.12m) 时不得误拒识。"""
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(color, (170, 130), (470, 390), (0, 220, 255), -1)
    depth = np.zeros((480, 640), dtype=np.float32)
    depth[130:260, 170:471] = 1.12  # 篮内远端黄色后壁
    depth[260:391, 170:471] = 0.68  # 篮筐近侧外壁
    result = YellowBasketDetector().detect(color, depth, intrinsics())
    assert result is not None
    assert abs(result.near_depth_m - 0.68) < 1.0e-3
