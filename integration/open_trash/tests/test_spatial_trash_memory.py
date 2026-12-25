"""Gate 3 单元测试（记忆库）：4 道写入门禁 + 真实 lab_full_v1.pgm 12 点圆环零碰撞选点。"""
from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from integration.open_trash.spatial_trash_memory import (  # noqa: E402
    DEFAULT_MAP_YAML,
    OccupancyMapClearance,
    RobotMotionState,
    SpatialTrashMemory,
    load_site_geometry,
    point_in_polygon,
)


class TestSpatialTrashMemory(unittest.TestCase):
    def _make_memory(self, persist_path: Path | None = None) -> SpatialTrashMemory:
        basket_xy, ignore_r, poly = load_site_geometry()
        return SpatialTrashMemory(
            persist_path=persist_path,
            basket_center_xy=basket_xy,
            ignore_basket_radius_m=ignore_r,
            boundary_polygon=poly,
        )

    def test_four_write_gates_static_confirmed_and_dynamic_hint(self) -> None:
        mem = self._make_memory()
        # 机器狗位于 (0.5, 1.0, yaw=0)，前方 1.0m 目标投影到 map=(1.5, 1.0)（框内、离篮 > 1.2m）
        tf_ok = lambda ts: (0.5, 1.0, 0.0, ts + 0.02)
        det = [{"label": "plastic bottle", "body_xyz": [1.0, 0.0, 0.06]}]

        # 1) 趴卧 (mode=7) 严格拒写
        s_lie = mem.ingest_observation(
            open_detections=det,
            capture_ts=100.0,
            motion_state=RobotMotionState(mode=7, vx=0.0, vy=0.0, wz=0.0),
            tf_lookup_fn=tf_ok,
        )
        self.assertEqual(s_lie["rejected_motion"], 1)
        self.assertEqual(len(mem.entries), 0)

        # 2) 快速转向 (|wz|=0.40 > 0.25) 严格拒写
        s_spin = mem.ingest_observation(
            open_detections=det,
            capture_ts=100.1,
            motion_state=RobotMotionState(mode=1, vx=0.0, vy=0.0, wz=0.40),
            tf_lookup_fn=tf_ok,
        )
        self.assertEqual(s_spin["rejected_motion"], 1)
        self.assertEqual(len(mem.entries), 0)

        # 3) TF 时间戳偏移 > 0.15s 严格拒写
        s_skew = mem.ingest_observation(
            open_detections=det,
            capture_ts=100.2,
            motion_state=RobotMotionState(mode=1, vx=0.0, vy=0.0, wz=0.0),
            tf_lookup_fn=lambda ts: (0.5, 1.0, 0.0, ts + 0.25),
        )
        self.assertEqual(s_skew["rejected_tf"], 1)
        self.assertEqual(len(mem.entries), 0)

        # 4) 动态平稳行进 -> 写入 HINT，连续 5 次也不得直接晋升 CONFIRMED
        for i in range(5):
            s_dyn = mem.ingest_observation(
                open_detections=det,
                capture_ts=101.0 + 0.2 * i,
                motion_state=RobotMotionState(mode=1, vx=0.25, vy=0.0, wz=0.10),
                tf_lookup_fn=tf_ok,
            )
            self.assertEqual(s_dyn["accepted_hint"], 1)
        self.assertEqual(len(mem.entries), 1)
        self.assertEqual(mem.entries[0].status, "HINT")
        self.assertEqual(mem.entries[0].hint_obs_count, 5)

        # 5) 静止帧 1, 2 -> TENTATIVE；第 3 帧晋升 CONFIRMED，坐标取中位数
        for idx, bx in enumerate([1.02, 0.98, 1.00], start=1):
            mem.ingest_observation(
                open_detections=[{"label": "plastic bottle", "body_xyz": [bx, 0.0, 0.06]}],
                capture_ts=105.0 + 0.2 * idx,
                motion_state=RobotMotionState(mode=1, vx=0.0, vy=0.0, wz=0.0),
                tf_lookup_fn=tf_ok,
            )
            if idx < 3:
                self.assertEqual(mem.entries[0].status, "TENTATIVE")
            else:
                self.assertEqual(mem.entries[0].status, "CONFIRMED")
        self.assertAlmostEqual(mem.entries[0].map_x, 1.50, places=3)

        # 6) 已有 CONFIRMED 后，动态漂移观测不得覆盖其精确坐标
        mem.ingest_observation(
            open_detections=[{"label": "plastic bottle", "body_xyz": [1.18, 0.05, 0.06]}],
            capture_ts=107.0,
            motion_state=RobotMotionState(mode=1, vx=0.30, vy=0.0, wz=0.05),
            tf_lookup_fn=tf_ok,
        )
        self.assertEqual(mem.entries[0].status, "CONFIRMED")
        self.assertAlmostEqual(mem.entries[0].map_x, 1.50, places=3)

    def test_domain_filters_basket_skip_and_in_transit(self) -> None:
        mem = self._make_memory()
        tf_ok = lambda ts: (0.8, 0.2, 0.0, ts)
        static = RobotMotionState(mode=1, vx=0.0, vy=0.0, wz=0.0)

        # 太近 (0.40m < 0.65m) 与太远 (2.80m > 2.60m) 拒写
        s = mem.ingest_observation(
            open_detections=[
                {"label": "paper cup", "body_xyz": [0.40, 0.0, 0.05]},
                {"label": "paper cup", "body_xyz": [2.80, 0.0, 0.05]},
            ],
            capture_ts=10.0,
            motion_state=static,
            tf_lookup_fn=tf_ok,
        )
        self.assertEqual(s["rejected_domain"], 2)

        # 黄篮禁区内 (map ≈ 1.85, -0.20) 拒写
        s_basket = mem.ingest_observation(
            open_detections=[{"label": "yellow cube", "body_xyz": [1.05, -0.40, 0.05]}],
            capture_ts=11.0,
            motion_state=static,
            tf_lookup_fn=tf_ok,
        )
        self.assertEqual(s_basket["rejected_domain"], 1)

        # 正常入库 -> 连续 2 次失败自动转 SKIP_TEMP -> 附近 0.20m 内新观测被屏蔽
        for i in range(3):
            mem.ingest_observation(
                open_detections=[{"label": "beverage can", "body_xyz": [1.0, 0.8, 0.05]}],
                capture_ts=12.0 + i * 0.2,
                motion_state=static,
                tf_lookup_fn=tf_ok,
            )
        eid = mem.entries[0].id
        mem.record_attempt_failure(eid)
        self.assertEqual(mem.get_entry(eid).status, "CONFIRMED")
        mem.record_attempt_failure(eid)
        self.assertEqual(mem.get_entry(eid).status, "SKIP_TEMP")

        s_near_skip = mem.ingest_observation(
            open_detections=[{"label": "beverage can", "body_xyz": [1.05, 0.85, 0.05]}],
            capture_ts=15.0,
            motion_state=static,
            tf_lookup_fn=tf_ok,
        )
        self.assertEqual(s_near_skip["rejected_domain"], 1)
        self.assertEqual(len(mem.entries), 1)

    def test_12_point_ring_solver_on_real_lab_full_v1_map(self) -> None:
        if not DEFAULT_MAP_YAML.is_file():
            self.skipTest(f"未找到真实地图 {DEFAULT_MAP_YAML}")
        occ = OccupancyMapClearance(DEFAULT_MAP_YAML)
        mem = self._make_memory()
        bx, by = mem.basket_center_xy

        # 用例 1：靠北墙目标 (1.20, 1.55)
        e_wall = mem.entries.append(
            __import__("integration.open_trash.spatial_trash_memory", fromlist=["TrashMemoryEntry"]).TrashMemoryEntry(
                id="T01", label="plastic bottle", map_x=1.20, map_y=1.55, status="CONFIRMED", static_obs_count=3
            )
        )
        pose_wall = mem.plan_ring_pre_observation_pose("T01", (1.80, 0.90, 0.0), occ, min_clearance_m=0.42)
        self.assertIsNotNone(pose_wall)
        assert pose_wall is not None
        self.assertTrue(point_in_polygon(pose_wall.map_x, pose_wall.map_y, mem.boundary_polygon))
        self.assertGreater(math.hypot(pose_wall.map_x - bx, pose_wall.map_y - by), mem.ignore_basket_radius_m)
        self.assertGreaterEqual(pose_wall.clearance_m, 0.42)
        # 航向必须精确朝向目标
        expected_yaw = math.atan2(1.55 - pose_wall.map_y, 1.20 - pose_wall.map_x)
        self.assertAlmostEqual(
            math.atan2(math.sin(pose_wall.map_yaw_rad - expected_yaw), math.cos(pose_wall.map_yaw_rad - expected_yaw)),
            0.0,
            places=2,
        )

        # 用例 2：靠黄篮边缘目标 (1.85, 0.72)（距篮 0.936m > 0.80m），确保圆环选点自动绕开黄篮禁区
        from integration.open_trash.spatial_trash_memory import TrashMemoryEntry

        mem.entries.append(
            TrashMemoryEntry(id="T02", label="paper cup", map_x=1.85, map_y=0.72, status="HINT", hint_obs_count=2)
        )
        pose_near_basket = mem.plan_ring_pre_observation_pose("T02", (1.80, 0.90, 0.0), occ, min_clearance_m=0.42)
        self.assertIsNotNone(pose_near_basket)
        assert pose_near_basket is not None
        self.assertAlmostEqual(pose_near_basket.radius_m, 1.20, places=2)
        self.assertGreater(math.hypot(pose_near_basket.map_x - bx, pose_near_basket.map_y - by), mem.ignore_basket_radius_m)
        self.assertGreaterEqual(pose_near_basket.clearance_m, 0.42)

        # 用例 3：极端地图外目标应标为 UNREACHABLE
        mem.entries.append(
            TrashMemoryEntry(id="T03", label="snack bag", map_x=-5.0, map_y=-5.0, status="CONFIRMED", static_obs_count=3)
        )
        pose_bad = mem.plan_ring_pre_observation_pose("T03", (1.0, 1.0, 0.0), occ, min_clearance_m=0.42)
        self.assertIsNone(pose_bad)
        self.assertEqual(mem.get_entry("T03").status, "UNREACHABLE")

    def test_persist_and_reload(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "trash_memory.json"
            mem = self._make_memory(persist_path=p)
            tf_ok = lambda ts: (0.5, 1.0, 0.0, ts)
            for i in range(3):
                mem.ingest_observation(
                    open_detections=[{"label": "paper ball", "body_xyz": [1.0, 0.0, 0.05]}],
                    capture_ts=50.0 + i * 0.1,
                    motion_state=RobotMotionState(mode=1),
                    tf_lookup_fn=tf_ok,
                )
            self.assertTrue(p.is_file())
            mem2 = self._make_memory(persist_path=p)
            mem2.load()
            self.assertEqual(len(mem2.entries), 1)
            self.assertEqual(mem2.entries[0].id, "T01")
            self.assertEqual(mem2.entries[0].status, "CONFIRMED")


if __name__ == "__main__":
    unittest.main()
