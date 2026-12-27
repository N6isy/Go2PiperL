"""阶段一单元测试：负样本竞争抑制、掩码编解码、3D 锚点实例锁防跳变。"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from vision.open_vocab_yoloe_server import (  # noqa: E402
    DEFAULT_PROMPTS_YAML,
    decode_mask_packbits_zlib_b64,
    encode_mask_packbits_zlib_b64,
    load_open_trash_config,
    suppress_negative_detections,
)
from integration.open_trash.front_yoloe_detector import ApproachLockFilter  # noqa: E402


class TestOpenVocabAndApproachLock(unittest.TestCase):
    def test_prompts_yaml_valid_and_no_abstract_words(self) -> None:
        cfg = load_open_trash_config(DEFAULT_PROMPTS_YAML)
        self.assertEqual(
            set(cfg["positive_prompts"]),
            {"bowl", "yellow cube", "crumpled paper ball", "zucchini", "banana"},
        )
        self.assertIn("shoe", cfg["negative_prompts"])
        self.assertIn("power cable", cfg["negative_prompts"])
        self.assertIn("yellow basket", cfg["negative_prompts"])
        self.assertIn("plastic basket", cfg["negative_prompts"])
        per_cls = (cfg.get("physical_filter_3d") or {}).get("per_class_max_dims") or {}
        self.assertIn("yellow cube", per_cls)
        self.assertLessEqual(float(per_cls["yellow cube"]["max_horizontal_span_m"]), 0.18)

    def test_negative_containment_blocks_yellow_cube_inside_yellow_basket(self) -> None:
        """大黄篮框内误检出的篮角/已投方块（IoU 很低但包含率 >= 0.45）必须被彻底抑制，篮外真方块正常放行。"""
        raw = [
            {"label": "yellow basket", "confidence": 0.62, "bbox_xyxy": [100, 100, 460, 380]},
            {"label": "yellow cube", "confidence": 0.78, "bbox_xyxy": [160, 180, 230, 240]},  # 篮内误检/已入筐
            {"label": "yellow cube", "confidence": 0.85, "bbox_xyxy": [520, 300, 570, 350]},  # 篮外真实方块
        ]
        kept, suppressed = suppress_negative_detections(
            raw,
            positive_labels={"yellow cube"},
            negative_labels={"yellow basket", "plastic basket"},
            iou_threshold=0.45,
            containment_threshold=0.45,
            negative_min_conf=0.28,
        )
        self.assertEqual(len(kept), 1)
        self.assertEqual(kept[0]["bbox_xyxy"], [520, 300, 570, 350])
        self.assertEqual(len(suppressed), 1)
        self.assertEqual(suppressed[0]["suppressed_by"]["label"], "yellow basket")
        self.assertGreaterEqual(suppressed[0]["suppressed_by"]["containment"], 0.99)

    def test_per_class_3d_filter_blocks_large_basket_as_yellow_cube(self) -> None:
        """3D 物理尺子必须拦截大尺寸伪 yellow cube（如露出的黄篮壁），同时放行 5cm 真实方块。"""
        from types import SimpleNamespace
        from integration.camera_mount import CameraMount
        from integration.camera_intrinsics import CameraIntrinsics
        from integration.open_trash.front_yoloe_detector import apply_physical_filter_3d_detailed

        class _FakeDepthFilter:
            def measure(self, raw_det, depth_m, intrinsics):
                if raw_det.bbox_xyxy[0] < 200:
                    # 模拟黄篮一角：跨度 0.28m、高度 0.20m
                    return SimpleNamespace(
                        position_camera_m=(0.0, 0.0, 0.90),
                        depth_m=0.90,
                        bearing_deg=0.0,
                        dimensions_m=(0.20, 0.22, 0.28),
                        apparent_size_m=0.28,
                        mask_pixels=5000,
                    )
                # 模拟真实 5cm 黄色方块（位于地面附近）
                return SimpleNamespace(
                    position_camera_m=(0.0, 0.20, 0.80),
                    depth_m=0.80,
                    bearing_deg=0.0,
                    dimensions_m=(0.05, 0.05, 0.06),
                    apparent_size_m=0.06,
                    mask_pixels=400,
                )

        mount = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=40.34)
        intr = CameraIntrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0, width=640, height=480)
        depth = np.ones((480, 640), dtype=np.float32)
        mask = np.ones((480, 640), dtype=bool)
        raw_items = [
            {"label": "yellow cube", "confidence": 0.72, "bbox_xyxy": [50, 100, 190, 260], "mask_bool": mask},
            {"label": "yellow cube", "confidence": 0.90, "bbox_xyxy": [300, 280, 345, 325], "mask_bool": mask},
        ]
        cfg = load_open_trash_config(DEFAULT_PROMPTS_YAML)["physical_filter_3d"]
        acc, dropped = apply_physical_filter_3d_detailed(raw_items, depth, intr, _FakeDepthFilter(), mount, cfg)
        self.assertEqual(len(acc), 1)
        self.assertEqual(acc[0]["bbox_xyxy"], [300, 280, 345, 325])
        self.assertEqual(len(dropped), 1)
        self.assertIn("过滤", dropped[0]["reason"] + "过滤")

    def test_negative_suppression_blocks_slipper_and_keeps_bottle(self) -> None:
        raw = [
            {"label": "plastic bottle", "confidence": 0.82, "bbox_xyxy": [100, 100, 180, 220]},
            {"label": "snack bag", "confidence": 0.41, "bbox_xyxy": [300, 200, 420, 310]},
            {"label": "slipper", "confidence": 0.65, "bbox_xyxy": [305, 205, 415, 305]},
        ]
        kept, suppressed = suppress_negative_detections(
            raw,
            positive_labels={"plastic bottle", "snack bag"},
            negative_labels={"slipper", "shoe", "power cable"},
            iou_threshold=0.45,
            negative_min_conf=0.28,
        )
        self.assertEqual([d["label"] for d in kept], ["plastic bottle"])
        self.assertEqual(len(suppressed), 1)
        self.assertEqual(suppressed[0]["suppressed_by"]["label"], "slipper")

    def test_mask_packbits_roundtrip(self) -> None:
        mask = np.zeros((48, 64), dtype=bool)
        mask[10:25, 20:45] = True
        b64 = encode_mask_packbits_zlib_b64(mask)
        dec = decode_mask_packbits_zlib_b64(b64, (48, 64))
        self.assertTrue(np.array_equal(mask, dec))

    def test_approach_lock_prevents_same_class_jump(self) -> None:
        flt = ApproachLockFilter(lost_timeout_s=1.5, ema_alpha=0.7)
        lock_doc = {
            "active": True,
            "target_label": "plastic bottle",
            "anchor_body_xyz": [0.95, -0.05, 0.06],
            "lock_radius_m": 0.25,
            "expose_as_class": "open_target",
            "updated_at": 100.0,
        }
        # 同框出现 2 个同类矿泉水瓶 + 1 个纸杯
        frame1 = [
            {
                "track_id": "t1",
                "label": "plastic bottle",
                "confidence": 0.86,
                "body_x": 0.92,
                "body_y": -0.04,
                "body_z": 0.06,
                "bearing_deg": -2.5,
                "depth_m": 0.95,
                "bbox_xyxy": [280, 200, 350, 310],
            },
            {
                "track_id": "t2",
                "label": "plastic bottle",
                "confidence": 0.95,  # 置信度更高但离锚点远 0.45m，必须被屏蔽！
                "body_x": 0.88,
                "body_y": 0.42,
                "body_z": 0.06,
                "bearing_deg": 25.0,
                "depth_m": 0.98,
                "bbox_xyxy": [100, 200, 170, 310],
            },
            {
                "track_id": "t3",
                "label": "paper cup",
                "confidence": 0.91,
                "body_x": 0.94,
                "body_y": -0.02,
                "body_z": 0.05,
                "bearing_deg": -1.2,
                "depth_m": 0.96,
                "bbox_xyxy": [290, 205, 340, 290],
            },
        ]
        out1 = flt.filter_targets(frame1, lock_doc, now_mono=10.0)
        self.assertEqual(len(out1), 1)
        self.assertEqual(out1[0]["class_name"], "open_target")
        self.assertEqual(out1[0]["track_id"], "t1")

        # 机器狗前进一步，t1 移动至 body_x=0.76，仍应平滑跟踪 t1 而不跳到 t2
        frame2 = [
            dict(frame1[0], body_x=0.76, body_y=-0.03),
            dict(frame1[1], body_x=0.72, body_y=0.42),
        ]
        out2 = flt.filter_targets(frame2, lock_doc, now_mono=10.3)
        self.assertEqual(len(out2), 1)
        self.assertEqual(out2[0]["track_id"], "t1")

        # 释放锁后应暴露所有正样本
        out_unlocked = flt.filter_targets(frame1, None, now_mono=10.6)
        self.assertEqual(len(out_unlocked), 3)
        self.assertEqual({x["class_name"] for x in out_unlocked}, {"plastic bottle", "paper cup"})

    def test_unrotate_detections_restores_exact_mask_and_bbox(self) -> None:
        import cv2
        from vision.open_vocab_yoloe_server import OpenVocabYoloeEngine

        orig_mask = np.zeros((48, 64), dtype=bool)
        orig_mask[10:22, 35:52] = True
        eng = OpenVocabYoloeEngine.__new__(OpenVocabYoloeEngine)
        for rot_code in (cv2.ROTATE_90_CLOCKWISE, cv2.ROTATE_90_COUNTERCLOCKWISE, cv2.ROTATE_180):
            rot_mask = cv2.rotate(orig_mask.astype(np.uint8), rot_code) > 0
            out = eng._unrotate_detections_to_orig(
                [{"label": "mug", "confidence": 0.5, "bbox_xyxy": [0, 0, 1, 1], "mask_bool": rot_mask}],
                rot_code,
                (48, 64),
            )
            self.assertTrue(np.array_equal(out[0]["mask_bool"], orig_mask))
            self.assertEqual(out[0]["bbox_xyxy"], [35, 10, 52, 22])

    def test_approach_lock_reacquires_after_stop_slip_or_sector_turn(self) -> None:
        """巡检刹停惯性偏移或扇扫原地转头 (+22° -> 居中) 后，极径环守恒应精准重捕获目标而不吸远距干扰物。"""
        flt = ApproachLockFilter(lost_timeout_s=1.4, ema_alpha=0.65)
        lock_doc = {
            "active": True,
            "target_label": "yellow cube",
            "fallback_label": "yellow cube",
            "anchor_body_xyz": [1.0865, 0.4549, 0.04],  # r_anchor ≈ 1.178m
            "lock_radius_m": 0.35,
            "allow_reacquire": True,
            "reacquire_timeout_s": 1.4,
            "expose_as_class": "open_target",
            "updated_at": 200.0,
        }
        # 场景 1：首帧 (_hit_count==0) 机器狗已原地左转 20°，黄块转到正前方 (1.15, +0.05)（距原锚点 0.41m > 0.35m，但极径 1.151m 守恒），且 2.2m 处有远距干扰黄块
        dets_turned = [
            {
                "track_id": "far_cube",
                "label": "yellow cube",
                "confidence": 0.92,
                "body_x": 2.15,
                "body_y": 0.10,
                "body_z": 0.04,
                "bearing_deg": 2.6,
                "depth_m": 2.15,
                "bbox_xyxy": [200, 120, 240, 160],
            },
            {
                "track_id": "t02_cube",
                "label": "yellow cube",
                "confidence": 0.55,
                "body_x": 1.15,
                "body_y": 0.05,
                "body_z": 0.04,
                "bearing_deg": 2.5,
                "depth_m": 1.15,
                "bbox_xyxy": [290, 220, 340, 270],
            },
        ]
        out1 = flt.filter_targets(dets_turned, lock_doc, now_mono=20.0)
        self.assertEqual(len(out1), 1)
        self.assertEqual(out1[0]["track_id"], "t02_cube")
        self.assertEqual(out1[0]["class_name"], "open_target")

        # 场景 2：中途短暂跟丢 >1.4s 并扇扫到另一侧 (1.10, -0.12)，超时后应再次按极径环重捕获 t02_cube
        self.assertEqual(flt.filter_targets([], lock_doc, now_mono=21.0), [])
        dets_resweep = [dict(dets_turned[0]), dict(dets_turned[1], body_x=1.10, body_y=-0.12)]
        out2 = flt.filter_targets(dets_resweep, lock_doc, now_mono=21.6)
        self.assertEqual(len(out2), 1)
        self.assertEqual(out2[0]["track_id"], "t02_cube")

    def test_imu_pitch_compensation_adjusts_camera_mount_sign_correctly(self) -> None:
        import json, tempfile, time
        from integration.camera_mount import CameraMount
        from integration.open_trash.front_yoloe_detector import (
            compute_pitch_compensated_mount,
            read_live_imu_pitch_deg,
        )

        base = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=40.34)
        # 抬头后仰 (pitch_deg = -3.0) -> 有效下俯角减小为 37.34°
        m_up = compute_pitch_compensated_mount(base, -3.0)
        self.assertAlmostEqual(m_up.pitch_down_deg, 37.34, places=2)
        # 低头前倾 (pitch_deg = +4.0) -> 有效下俯角增大为 44.34°
        m_dn = compute_pitch_compensated_mount(base, 4.0)
        self.assertAlmostEqual(m_dn.pitch_down_deg, 44.34, places=2)
        # 无 IMU 数据时保持静态外参不变
        self.assertEqual(compute_pitch_compensated_mount(base, None).pitch_down_deg, 40.34)

        # 读取新鲜桥接 JSON 与过期拒绝
        with tempfile.TemporaryDirectory() as td:
            sf = Path(td) / "bridge.json"
            sf.write_text(json.dumps({"wall_ts": time.time(), "lowstate_fresh": True, "pitch_deg": -2.8}), encoding="utf-8")
            self.assertAlmostEqual(read_live_imu_pitch_deg(sf), -2.8, places=2)
            sf.write_text(json.dumps({"wall_ts": time.time() - 10.0, "lowstate_fresh": True, "pitch_deg": -2.8}), encoding="utf-8")
            self.assertIsNone(read_live_imu_pitch_deg(sf))


if __name__ == "__main__":
    unittest.main()
