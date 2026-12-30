"""视觉与靠近全链路升级离线回归测试：
1. 实时 RANSAC 地平面拟合与无类别 3D 前景物体检测（含 ±2.8° 俯仰误差免疫、桌腿剔除、负样本抑制）；
2. 双通道融合去重（YOLOE 语义 + 深度前景）；
3. 复现 T01 香蕉案（远距误判 yellow cube -> 靠近不断链 -> 0.60m 近距纠偏为 banana）；
4. 复现 T02 碗案（bowl <-> crumpled paper ball 抖动 + 转向对正后偏角同步刷新防狂甩）；
5. 纯深度发现非垃圾杂物在 0.60m 细看拒抓（REJECT_NON_TRASH）不趴下；
6. 方案 B 巡检静止复核支持深度+语义同位置聚合且优先采用语义标签。
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import types
import unittest

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
INTEGRATION_DIR = REPO_ROOT / "integration"
for _p in (REPO_ROOT, INTEGRATION_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from integration.camera_mount import CameraMount

# 在无 torch 的纯系统 Python 单测环境中，避免 vision.perception_runtime.__init__ 急切导入 torch
try:
    import torch  # noqa: F401
except ModuleNotFoundError:
    _stub_pkg = types.ModuleType("vision.perception_runtime")
    _stub_pkg.__path__ = [str(REPO_ROOT / "vision" / "perception_runtime")]
    sys.modules.setdefault("vision.perception_runtime", _stub_pkg)

from integration.open_trash.front_yoloe_detector import ApproachLockFilter
from integration.rl_chassis_actions import (
    compute_updated_bearing_after_motion,
    select_close_range_verified_label,
    transform_body_point_after_motion,
)
from vision.depth_foreground_detector import (
    UNKNOWN_OBJECT_LABEL,
    DepthForegroundConfig,
    detect_depth_foreground_objects,
    merge_semantic_and_depth_detections,
)


def _synth_rgbd_depth_scene(
    *,
    width: int = 640,
    height: int = 480,
    true_mount: CameraMount,
    objects: list[dict],
) -> tuple[np.ndarray, types.SimpleNamespace]:
    """根据真实相机外参生成带平地砖与指定 3D 长方体物体的合成 D435i 对齐深度图。"""
    intr = types.SimpleNamespace(fx=605.0, fy=605.0, cx=width * 0.5, cy=height * 0.5)
    us = np.arange(width, dtype=np.float32)[None, :]
    vs = np.arange(height, dtype=np.float32)[:, None]

    # 相机光轴射线方向（单位 Z_cam = 1）
    rx = (us - intr.cx) / intr.fx
    ry = (vs - intr.cy) / intr.fy
    rz = np.ones((height, width), dtype=np.float32)

    pitch = math.radians(true_mount.pitch_down_deg)
    cos_p, sin_p = math.cos(pitch), math.sin(pitch)

    # 射线在机体坐标系中的方向 (dx_b, dy_b, dz_b)
    dx_b = rz * cos_p - ry * sin_p
    dy_b = -rx
    dz_b = -(rz * sin_p + ry * cos_p)

    # 与地平面 bz = 0 求交：height_m + z_cam * dz_b = 0 -> z_cam = -height_m / dz_b
    depth = np.full((height, width), np.nan, dtype=np.float32)
    ground_hit = dz_b < -1e-4
    z_ground = np.where(ground_hit, -true_mount.height_m / np.where(ground_hit, dz_b, -1.0), np.nan)
    valid_g = ground_hit & (z_ground >= 0.25) & (z_ground <= 3.5)
    depth[valid_g] = z_ground[valid_g]

    # 在给定 (bx, by) 矩形投影上抬高顶面高度 h_m（模拟地面凸起物体/桌腿）
    bx_g = true_mount.forward_offset_m + depth * dx_b
    by_g = true_mount.lateral_offset_m + depth * dy_b
    for obj in objects:
        ox, oy = float(obj["bx"]), float(obj["by"])
        hx, hy = float(obj["sx"]) * 0.5, float(obj["sy"]) * 0.5
        oh = float(obj["h"])
        # 与顶面 bz = oh 求交
        z_top = np.where(ground_hit, (oh - true_mount.height_m) / np.where(ground_hit, dz_b, -1.0), np.nan)
        bx_t = true_mount.forward_offset_m + z_top * dx_b
        by_t = true_mount.lateral_offset_m + z_top * dy_b
        hit_obj = (
            ground_hit
            & np.isfinite(z_top)
            & (z_top >= 0.25)
            & (z_top <= 3.0)
            & (np.abs(bx_t - ox) <= hx)
            & (np.abs(by_t - oy) <= hy)
        )
        # 取更近的深度（遮挡地面）
        closer = hit_obj & (~np.isfinite(depth) | (z_top < depth))
        depth[closer] = z_top[closer]

    return depth, intr


class TestDepthForegroundAndCloseVerify(unittest.TestCase):
    def test_ransac_ground_plane_detects_low_objects_under_pitch_error_and_rejects_table_leg(self) -> None:
        # 真实机身抬头 2.8°（实际下俯 37.54°，但标称外参仍是 40.34°）
        true_mount = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=37.54)
        nominal_mount = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=40.34)

        depth, intr = _synth_rgbd_depth_scene(
            true_mount=true_mount,
            objects=[
                {"name": "banana", "bx": 0.95, "by": 0.16, "sx": 0.06, "sy": 0.18, "h": 0.042},
                {"name": "bowl", "bx": 0.76, "by": -0.14, "sx": 0.14, "sy": 0.14, "h": 0.085},
                {"name": "table_leg", "bx": 1.15, "by": 0.42, "sx": 0.08, "sy": 0.08, "h": 0.34},
            ],
        )

        proposals, diag = detect_depth_foreground_objects(
            depth,
            intr,
            nominal_mount,
            cfg=DepthForegroundConfig(),
        )
        self.assertTrue(diag["plane_fitted"], "应成功拟合当前帧真实地平面")
        self.assertEqual(len(proposals), 2, f"应精准检出香蕉和碗并剔除 34cm 桌腿，实际={proposals}")

        # 核验 3D 坐标精度（误差 < 6cm）
        pts = [(p["body_x"], p["body_y"]) for p in proposals]
        has_bowl = any(math.hypot(x - 0.76, y - (-0.14)) < 0.06 for x, y in pts)
        has_banana = any(math.hypot(x - 0.95, y - 0.16) < 0.06 for x, y in pts)
        has_leg = any(math.hypot(x - 1.15, y - 0.42) < 0.12 for x, y in pts)
        self.assertTrue(has_bowl, f"未检出碗: {pts}")
        self.assertTrue(has_banana, f"2.8°俯仰误差下未检出 4.2cm 矮香蕉: {pts}")
        self.assertFalse(has_leg, f"34cm 桌腿不应通过过滤: {pts}")
        self.assertTrue(all(p["label"] == UNKNOWN_OBJECT_LABEL for p in proposals))

    def test_negative_box_suppresses_depth_proposal(self) -> None:
        mount = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=40.34)
        depth, intr = _synth_rgbd_depth_scene(
            true_mount=mount,
            objects=[{"name": "shoe", "bx": 0.85, "by": 0.0, "sx": 0.12, "sy": 0.22, "h": 0.09}],
        )
        raw_props, _ = detect_depth_foreground_objects(depth, intr, mount)
        self.assertEqual(len(raw_props), 1)
        shoe_box = raw_props[0]["bbox_xyxy"]

        filtered_props, _ = detect_depth_foreground_objects(
            depth,
            intr,
            mount,
            negative_boxes=[{"label": "shoe", "confidence": 0.72, "bbox_xyxy": shoe_box}],
        )
        self.assertEqual(filtered_props, [], "被 YOLOE 负样本框（鞋）覆盖的前景块应被直接抑制")

    def test_merge_semantic_and_depth_deduplicates_and_keeps_unknown(self) -> None:
        sem = [
            {
                "label": "bowl",
                "confidence": 0.62,
                "body_x": 0.78,
                "body_y": 0.10,
                "body_z": 0.08,
                "body_xyz": [0.78, 0.10, 0.08],
                "bearing_deg": -7.3,
                "depth_m": 0.75,
                "mask_pixels": 600,
                "bbox_xyxy": [240, 210, 320, 290],
                "est_height_m": 0.08,
                "est_span_m": 0.15,
            }
        ]
        dep = [
            {
                "label": UNKNOWN_OBJECT_LABEL,
                "confidence": 0.68,
                "body_x": 0.79,
                "body_y": 0.11,
                "body_z": 0.085,
                "body_xyz": [0.79, 0.11, 0.085],
                "bearing_deg": -7.9,
                "depth_m": 0.76,
                "mask_pixels": 640,
                "bbox_xyxy": [242, 212, 318, 288],
                "est_height_m": 0.085,
                "est_span_m": 0.15,
                "source": "depth_geom",
            },
            {
                "label": UNKNOWN_OBJECT_LABEL,
                "confidence": 0.65,
                "body_x": 1.05,
                "body_y": -0.22,
                "body_z": 0.04,
                "body_xyz": [1.05, -0.22, 0.04],
                "bearing_deg": 11.8,
                "depth_m": 1.02,
                "mask_pixels": 420,
                "bbox_xyxy": [420, 180, 490, 230],
                "est_height_m": 0.04,
                "est_span_m": 0.19,
                "source": "depth_geom",
            },
        ]
        merged = merge_semantic_and_depth_detections(sem, dep)
        self.assertEqual(len(merged), 2)
        self.assertEqual(merged[0]["label"], "bowl")
        self.assertTrue(merged[0]["depth_verified"])
        self.assertEqual(merged[1]["label"], UNKNOWN_OBJECT_LABEL)

    def test_t01_banana_misclassified_as_yellow_cube_stays_locked_across_class_flip(self) -> None:
        flt = ApproachLockFilter()
        lock = {
            "active": True,
            "target_label": "yellow cube",
            "fallback_label": "yellow cube",
            "match_any_class": True,
            "anchor_body_xyz": [1.20, 0.0, 0.04],
            "lock_radius_m": 0.45,
            "expose_as_class": "open_target",
            "updated_at": 1798000000.0,
        }
        # 帧 1：转正后 YOLOE 正确改口叫 banana（以前单类锁会直接滤成空！）
        det_banana = {
            "label": "banana",
            "confidence": 0.74,
            "body_x": 1.18,
            "body_y": 0.02,
            "body_z": 0.04,
            "bearing_deg": -1.0,
            "depth_m": 1.15,
            "mask_pixels": 500,
            "bbox_xyxy": [280, 190, 360, 240],
            "source": "yoloe",
        }
        res1 = flt.filter_targets([det_banana], lock, now_mono=10.0)
        self.assertEqual(len(res1), 1)
        self.assertEqual(res1[0]["class_name"], "open_target")
        self.assertEqual(res1[0]["source_label"], "banana")

        # 帧 2：中途 YOLOE 偶发漏检，深度前景块无缝接管不断链
        det_depth = dict(det_banana, label=UNKNOWN_OBJECT_LABEL, source="depth_geom", confidence=0.64)
        res2 = flt.filter_targets([det_depth], lock, now_mono=10.2)
        self.assertEqual(len(res2), 1)
        self.assertEqual(res2[0]["source_label"], UNKNOWN_OBJECT_LABEL)

    def test_t02_bowl_turn_updates_bearing_preventing_wild_sweep(self) -> None:
        # 复现 2026-12-30 T02 实机日志：初始 (0.776, +0.101), brg=-9.2°，实际左转 +11.0°
        nx, ny = transform_body_point_after_motion(0.776, 0.101, delta_yaw_deg=11.0)
        new_brg = compute_updated_bearing_after_motion(nx, ny)
        self.assertIsNotNone(new_brg)
        # 转正后目标已在正前方（|偏角| < 5°），绝不再保留转向前的 -9.2° 诱发 +18°/+36° 盲甩
        self.assertLess(abs(new_brg), 5.0)
        self.assertGreater(new_brg, 0.0)

    def test_close_range_verified_label_decisions(self) -> None:
        sem_set = {"bowl", "yellow cube", "crumpled paper ball", "zucchini", "banana"}

        # 1) 远距错判 yellow cube -> 近距纠偏为 banana
        dec, lbl, _ = select_close_range_verified_label(
            [("banana", 0.72), ("banana", 0.78)],
            initial_label="yellow cube",
            semantic_classes=sem_set,
        )
        self.assertEqual((dec, lbl), ("CONFIRMED", "banana"))

        # 2) 纯深度发现 unknown object -> 近距确认为 bowl
        dec, lbl, _ = select_close_range_verified_label(
            [("bowl", 0.66), ("bowl", 0.71)],
            initial_label="unknown object",
            semantic_classes=sem_set,
        )
        self.assertEqual((dec, lbl), ("CONFIRMED", "bowl"))

        # 3) 纯深度发现 unknown object -> 近距 0 语义命中 -> 拒抓杂物
        dec, lbl, _ = select_close_range_verified_label(
            [],
            initial_label="unknown object",
            semantic_classes=sem_set,
        )
        self.assertEqual((dec, lbl), ("REJECT_NON_TRASH", ""))

        # 4) 原先已确认为 bowl，近距偶发未刷新语义 -> 保守沿用不误杀
        dec, lbl, _ = select_close_range_verified_label(
            [],
            initial_label="bowl",
            semantic_classes=sem_set,
        )
        self.assertEqual((dec, lbl), ("KEEP_INITIAL", "bowl"))

    def test_depth_foreground_returns_empty_when_ground_plane_cannot_be_fitted(self) -> None:
        mount = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=40.34)
        intr = types.SimpleNamespace(fx=605.0, fy=605.0, cx=320.0, cy=240.0)
        # 模拟全画面为贴近墙面（无地面内点）-> 绝不回退硬切爆出一堆假前景
        wall_depth = np.full((480, 640), 0.45, dtype=np.float32)
        props, diag = detect_depth_foreground_objects(wall_depth, intr, mount)
        self.assertFalse(diag["plane_fitted"])
        self.assertEqual(props, [])

    def test_reacquire_cross_class_euclidean_guard_blocks_distant_same_radius_distractor(self) -> None:
        flt = ApproachLockFilter(lost_timeout_s=0.45)
        lock = {
            "active": True,
            "target_label": "banana",
            "fallback_label": "banana",
            "match_any_class": True,
            "anchor_body_xyz": [1.0, 0.0, 0.04],
            "lock_radius_m": 0.35,
            "allow_reacquire": True,
            "reacquire_timeout_s": 0.45,
            "expose_as_class": "open_target",
            "updated_at": 1798000000.0,
        }
        # 同极径 r=1.0m 但位于极偏侧 (0.65, +0.76)，欧氏距离=0.84m > 0.50m 的另一个未知物体，绝不能吸错！
        far_side_unknown = {
            "label": UNKNOWN_OBJECT_LABEL,
            "confidence": 0.65,
            "body_x": 0.65,
            "body_y": 0.76,
            "body_z": 0.06,
            "bearing_deg": -49.5,
            "depth_m": 1.0,
            "mask_pixels": 400,
            "bbox_xyxy": [20, 180, 90, 240],
            "source": "depth_geom",
        }
        out = flt.filter_targets([far_side_unknown], lock, now_mono=10.0)
        self.assertEqual(out, [], "跨类重捕获不应跨越半场吸附到同极径但欧氏距离过远的旁侧物体")

    def test_extract_object_measurements_open_detections_bearing_sign_matches_right_handed_convention(self) -> None:
        from integration.rl_chassis_actions import extract_object_measurements

        st_left = {
            "camera_ok": True,
            "targets": [],
            "open_detections": [{"label": "bowl", "body_xyz": [0.80, +0.20, 0.07], "confidence": 0.75}],
        }
        st_right = {
            "camera_ok": True,
            "targets": [],
            "open_detections": [{"label": "bowl", "body_xyz": [0.80, -0.20, 0.07], "confidence": 0.75}],
        }
        m_left = extract_object_measurements(st_left, {"bowl"})
        m_right = extract_object_measurements(st_right, {"bowl"})
        # 目标在左侧 (+by) -> bearing < 0（驱动左转 +yaw）；目标在右侧 (-by) -> bearing > 0（驱动右转 -yaw）
        self.assertLess(m_left[0].bearing_deg, -10.0)
        self.assertGreater(m_right[0].bearing_deg, 10.0)


if __name__ == "__main__":
    unittest.main()
