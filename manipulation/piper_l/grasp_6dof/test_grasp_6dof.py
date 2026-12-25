#!/usr/bin/env python3
"""阶段四 6-DoF 点云抓取与安全过滤栈单元测试（纯 numpy + scipy，可在系统 Python / 板端容器零依赖直接运行）。"""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest
import numpy as np

PIPER_ROOT = Path(__file__).resolve().parents[1]
if str(PIPER_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPER_ROOT))

from grasp_6dof.antipodal_sampler import AntipodalPointCloudGraspGenerator
from grasp_6dof.safety_filter import PiperGo2SafetyFilter, export_offline_proposal_dict
from grasp_6dof.models import LocalPointCloudScene


def _make_scene_from_pts(pts: np.ndarray, *, plane_z: float = -0.05, class_hint: str = "synthetic") -> LocalPointCloudScene:
    pn = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    pd = -float(plane_z)
    cam = np.array([0.42, 0.0, 0.35], dtype=np.float64)
    centroid = pts.mean(axis=0)
    # 简易朝外/朝上法向
    vec = pts - centroid
    vec[:, 2] = np.maximum(vec[:, 2], 0.01)
    nrm = vec / np.maximum(np.linalg.norm(vec, axis=1, keepdims=True), 1e-8)
    heights = pts @ pn + pd
    xy = pts[:, :2] - centroid[:2]
    cov = np.cov(xy.T)
    _, eigv = np.linalg.eigh(cov)
    rot = xy @ eigv
    s0 = float(np.percentile(rot[:, 0], 98) - np.percentile(rot[:, 0], 2))
    s1 = float(np.percentile(rot[:, 1], 98) - np.percentile(rot[:, 1], 2))
    return LocalPointCloudScene(
        object_points_base=pts,
        object_normals_base=nrm,
        support_plane_normal=pn,
        support_plane_offset=pd,
        base_from_camera=np.eye(4, dtype=np.float64),
        camera_origin_base=cam,
        object_centroid_base=centroid,
        object_height_m=float(np.percentile(heights, 96)),
        object_xy_span_m=(max(s0, s1), min(s0, s1)),
        class_hint=class_hint,
    )


class TestGrasp6DoF(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.gen = AntipodalPointCloudGraspGenerator()
        cls.flt = PiperGo2SafetyFilter()
        # 典型 Go2 正前方俯视粗观察起始关节角
        cls.q_coarse = np.deg2rad([0.0, 58.0, -52.0, 0.0, 62.0, 0.0])

    def test_solid_cube_generates_safe_ik_and_stl_clearance(self) -> None:
        rng = np.random.default_rng(1)
        plane_z = -0.14
        # 在狗头前方黄金抓取区 x=0.45, y=0.0 放一个 50mm 立方体点云
        xs = rng.uniform(0.425, 0.475, 500)
        ys = rng.uniform(-0.025, 0.025, 500)
        zs = rng.uniform(plane_z + 0.005, plane_z + 0.050, 500)
        pts = np.column_stack((xs, ys, zs))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="unknown_box")
        cands = self.gen.generate(scene)
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "solid_antipodal")
        self.assertTrue(0.035 <= cands[0].width_m <= 0.062)
        # 实心物体下插前保持满张开 92mm，最大化容差不提前收爪
        self.assertAlmostEqual(cands[0].approach_opening_m, 0.092, places=3)

    def test_top_down_tall_cube_only_top_face_points_preserves_full_width_and_center(self) -> None:
        rng = np.random.default_rng(11)
        plane_z = -0.24
        # 复现 20261214_100958 实机近距俯视：51mm 高立方体几乎只能拍到顶面点云 (z ∈ [top-2mm, top])
        xs = rng.uniform(0.515, 0.565, 350)
        ys = rng.uniform(-0.025, 0.025, 350)
        zs = rng.uniform(plane_z + 0.049, plane_z + 0.052, 350)
        pts = np.column_stack((xs, ys, zs))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="yellow_cube")
        cands = self.gen.generate(scene)
        self.assertGreater(len(cands), 0)
        best = cands[0]
        self.assertEqual(best.grasp_mode, "solid_antipodal")
        # 必须准确测出 ~50mm 真实宽度并锁死在中心 (0.540, 0.000)，绝不能退化成 12.7mm 残边
        self.assertTrue(0.044 <= best.width_m <= 0.056, f"width_m={best.width_m*1000:.1f}mm")
        self.assertLess(math.hypot(float(best.tcp_pose[0, 3]) - 0.540, float(best.tcp_pose[1, 3]) - 0.0), 0.008)

        sols, stats = self.flt.filter_and_rank(cands, scene, self.q_coarse)
        self.assertGreater(len(sols), 0, f"应能产出安全可行解: {stats}")
        best = sols[0]
        self.assertGreaterEqual(best.finger_ground_clearance_m, 0.004)
        self.assertGreaterEqual(best.go2_min_clearance_m, 0.0)
        prop = export_offline_proposal_dict(best, scene, carry_only=True)
        self.assertEqual(prop["kind"], "PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL")
        self.assertGreater(prop["command_count"], 5)

    def test_slender_object_locks_onto_short_axis(self) -> None:
        rng = np.random.default_rng(2)
        plane_z = -0.14
        # 160mm 长 x 32mm 宽的细长条（旋转 35°），无需告知其类别名
        theta = math.radians(35.0)
        lx = rng.uniform(-0.080, 0.080, 700)
        ly = rng.uniform(-0.016, 0.016, 700)
        lz = rng.uniform(plane_z + 0.005, plane_z + 0.034, 700)
        wx = 0.45 + lx * math.cos(theta) - ly * math.sin(theta)
        wy = 0.00 + lx * math.sin(theta) + ly * math.cos(theta)
        scene = _make_scene_from_pts(np.column_stack((wx, wy, lz)), plane_z=plane_z, class_hint="unknown_rod")
        cands = self.gen.generate(scene)
        self.assertGreater(len(cands), 0)
        # 最优候选的闭合宽度应锁定在短轴 (~32mm)，绝非长轴 (160mm)
        self.assertLess(cands[0].width_m, 0.045)
        sols, _ = self.flt.filter_and_rank(cands, scene, self.q_coarse)
        self.assertGreater(len(sols), 0)
        self.assertGreaterEqual(sols[0].finger_ground_clearance_m, 0.004)

    def test_hollow_rim_container_switches_automatically_to_rim_grasp(self) -> None:
        rng = np.random.default_rng(3)
        plane_z = -0.14
        # 135mm 外径、7mm 壁厚的空心碗（超过 92mm 最大张口），完全不依赖类别名自动触发 rim_wall
        ang = rng.uniform(0, 2 * math.pi, 900)
        rad = rng.uniform(0.060, 0.068, 900)
        z = rng.uniform(plane_z + 0.010, plane_z + 0.062, 900)
        pts = np.column_stack((0.46 + rad * np.cos(ang), 0.02 + rad * np.sin(ang), z))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="unknown_hollow")
        cands = self.gen.generate(scene)
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "rim_wall")
        self.assertLess(cands[0].width_m, 0.020)
        sols, stats = self.flt.filter_and_rank(cands, scene, self.q_coarse)
        self.assertGreater(len(sols), 0, f"空心容器边缘抓取应通过 IK 与防撞: {stats}")
        self.assertGreaterEqual(sols[0].finger_ground_clearance_m, 0.004)
        self.assertGreaterEqual(sols[0].go2_min_clearance_m, 0.0)

    def test_rim_wall_ref_xy_locks_same_rim_sector(self) -> None:
        rng = np.random.default_rng(4)
        plane_z = -0.14
        ang = rng.uniform(0, 2 * math.pi, 900)
        rad = rng.uniform(0.060, 0.068, 900)
        z = rng.uniform(plane_z + 0.010, plane_z + 0.062, 900)
        pts = np.column_stack((0.46 + rad * np.cos(ang), 0.02 + rad * np.sin(ang), z))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="unknown_hollow")
        # 故意把参考点设在碗的左侧沿 (+Y 方向)，验证细校验能稳定锁定该段碗沿而不跳回近基座侧
        ref_xy = (0.46, 0.02 + 0.064)
        cands = self.gen.generate(scene, ref_xy_base=ref_xy)
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "rim_wall")
        top_xy = cands[0].tcp_pose[:2, 3]
        d_ref = math.hypot(float(top_xy[0]) - ref_xy[0], float(top_xy[1]) - ref_xy[1])
        self.assertLess(d_ref, 0.025, f"传入 ref_xy 后应锁定同侧碗沿，实际偏差 {d_ref*1000:.1f}mm")

    def test_l1_speed_schedule_profiles_and_debug_clamp(self) -> None:
        import os
        from grasp_6dof.run_grasp6dof_cycle import resolve_speed_schedule

        old_env = os.environ.pop("PIPER_GRASP6DOF_SPEED_PROFILE", None)
        try:
            steady = resolve_speed_schedule(5)
            self.assertEqual(steady["fold_to_obs"], 14)
            self.assertEqual(steady["approach"], 8)
            self.assertEqual(steady["fine_align"], 6)
            self.assertEqual(steady["insert"], 4)
            self.assertEqual(steady["lift"], 6)
            self.assertEqual(steady["carry"], 12)

            fast = resolve_speed_schedule(5, "fast")
            self.assertEqual(fast["fold_to_obs"], 25)
            self.assertEqual(fast["approach"], 25)
            self.assertEqual(fast["insert"], 12)
            self.assertEqual(fast["lift"], 15)
            self.assertEqual(fast["carry"], 25)

            safe = resolve_speed_schedule(5, "safe")
            self.assertEqual((safe["approach"], safe["insert"], safe["carry"]), (10, 5, 10))

            dbg = resolve_speed_schedule(1, "steady")
            self.assertLessEqual(max(dbg.values()), 4)

            os.environ["PIPER_GRASP6DOF_SPEED_PROFILE"] = "safe"
            self.assertEqual(resolve_speed_schedule(5, "steady")["approach"], 10)
        finally:
            if old_env is None:
                os.environ.pop("PIPER_GRASP6DOF_SPEED_PROFILE", None)
            else:
                os.environ["PIPER_GRASP6DOF_SPEED_PROFILE"] = old_env

    def test_force_mode_rim_wall_and_ref_xy_prevents_cross_bowl_jump(self) -> None:
        rng = np.random.default_rng(7)
        plane_z = -0.14
        ang = rng.uniform(0, 2 * math.pi, 900)
        rad = rng.uniform(0.060, 0.068, 900)
        z = rng.uniform(plane_z + 0.010, plane_z + 0.062, 900)
        pts = np.column_stack((0.46 + rad * np.cos(ang), 0.02 + rad * np.sin(ang), z))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="bowl")
        ref_xy = (0.46 - 0.064, 0.02)
        cands = self.gen.generate(scene, ref_xy_base=ref_xy, force_mode="rim_wall")
        self.assertGreater(len(cands), 0)
        self.assertTrue(all(c.grasp_mode == "rim_wall" for c in cands))
        for c in cands:
            d_ref = math.hypot(float(c.tcp_pose[0, 3]) - ref_xy[0], float(c.tcp_pose[1, 3]) - ref_xy[1])
            self.assertLessEqual(d_ref, 0.075, f"不应跳到对侧碗沿，实际偏差 {d_ref*1000:.1f}mm")

    def test_l1_fine_r2_threshold_and_gripper_settled(self) -> None:
        from grasp_6dof.run_grasp6dof_cycle import is_gripper_settled, should_run_fine_r2

        # 常规粗定位误差 12~35mm 不再触发 R2 复拍；>35mm 触发 R2 兜底；第 2 轮不再触发
        self.assertFalse(should_run_fine_r2(1, 0.018))
        self.assertFalse(should_run_fine_r2(1, 0.035))
        self.assertTrue(should_run_fine_r2(1, 0.036))
        self.assertFalse(should_run_fine_r2(2, 0.050))

        self.assertFalse(is_gripper_settled(None, 0.045))
        self.assertFalse(is_gripper_settled(0.050, 0.048))
        self.assertTrue(is_gripper_settled(0.0452, 0.0450))

    def test_l1_fold_to_obs_plan_and_signature_cache_invalidation(self) -> None:
        import tempfile
        from grasp_6dof.run_grasp6dof_cycle import (
            build_fold_to_obs_plan,
            compute_fold_to_obs_signature,
            load_fold_to_obs_cache,
            save_fold_to_obs_cache,
        )

        plan = build_fold_to_obs_plan("front", root=PIPER_ROOT)
        self.assertEqual(plan["kind"], "PIPER_L_GRASP_6DOF_FOLD_TO_OBS_PLAN")
        self.assertGreater(len(plan["segments"]["fold_to_obs"]), 10)
        cam_prof = PIPER_ROOT / "config" / "go2_camera.json"
        sig1 = compute_fold_to_obs_signature(
            cam_prof, plan["waypoints"]["q_ready"], plan["waypoints"]["q_obs"], root=PIPER_ROOT
        )
        # 起终点略微改变 -> 签名立即变化，自动失效
        q_mod = list(plan["waypoints"]["q_obs"])
        q_mod[0] += 0.02
        sig2 = compute_fold_to_obs_signature(
            cam_prof, plan["waypoints"]["q_ready"], q_mod, root=PIPER_ROOT
        )
        self.assertNotEqual(sig1, sig2)

        with tempfile.TemporaryDirectory() as td:
            cpath = Path(td) / "fold_cache.json"
            self.assertIsNone(load_fold_to_obs_cache(cpath, sig1))
            save_fold_to_obs_cache(cpath, sig1, {"passed": True, "checked_states": 55})
            hit = load_fold_to_obs_cache(cpath, sig1)
            self.assertIsNotNone(hit)
            assert hit is not None
            self.assertEqual(hit["checked_states"], 55)
            self.assertIsNone(load_fold_to_obs_cache(cpath, sig2))

    def test_l1_desktop_console_routes_grasp6dof_to_from_fold_fast_lane(self) -> None:
        import tempfile
        from types import SimpleNamespace
        from tools.run_desktop_task import Console
        from piper_l_task.desktop_session import TOKEN

        with tempfile.TemporaryDirectory() as td:
            c = object.__new__(Console)
            c.out = Path(td)
            c.a = SimpleNamespace(
                command="run",
                execute=True,
                confirm=TOKEN,
                side="front",
                object="yellow_cube",
                start="fold",
                grasp_backend="grasp6dof",
                speed_percent=5,
                speed_profile="fast",
                hover_only=False,
            )
            c.camera = PIPER_ROOT / "config/go2_camera.json"
            c.profile = PIPER_ROOT / "config/grasp_sensor_calibration.json"
            c.session = None
            called: list[str] = []
            c.event = lambda *a, **kw: None
            c.check_sensor_geometry = lambda: called.append("check_sensor_geometry")
            c._start_task_accelerators = lambda: called.append("start_accelerators")
            c.capture = lambda name, **kw: called.append(f"capture:{name}") or (c.out / name)
            c.run_grasp6dof = lambda *, from_fold=False: called.append(f"run_grasp6dof:from_fold={from_fold}")

            import tools.run_desktop_task as rdt
            orig_create = rdt.create
            rdt.create = lambda *a, **kw: "fake_session"
            try:
                c.run_cube()
            finally:
                rdt.create = orig_create

            self.assertIn("check_sensor_geometry", called)
            self.assertIn("start_accelerators", called)
            self.assertIn("run_grasp6dof:from_fold=True", called)
            self.assertFalse(any(x.startswith("capture:") for x in called), f"不应再走贴背拍图: {called}")

    def test_poweroff_park_waypoints_and_teach_mode_guard(self) -> None:
        from types import SimpleNamespace
        from tools.park_for_poweroff import PARK_POSE_DEG, _check_arm_ready_for_park, build_park_waypoints

        # 从贴背平衡位出发：必须分两段，先抬腕 J5=+27° 避开后背，再慢放 J2=1°/J3=-1°
        q_carry = [math.radians(x) for x in (0.0, 61.0, -6.0, 0.0, -50.0, 0.0)]
        wps = build_park_waypoints(q_carry)
        self.assertEqual([name for name, _ in wps], ["park_align_wrist_and_base", "park_fold_to_rest"])
        self.assertAlmostEqual(math.degrees(wps[0][1][4]), 27.0, places=2)
        self.assertAlmostEqual(math.degrees(wps[0][1][1]), 61.0, places=2)
        self.assertEqual([round(math.degrees(x), 1) for x in wps[1][1]], list(PARK_POSE_DEG))

        # 示教模式下必须 Fail-Closed 拒绝运动
        with self.assertRaises(RuntimeError):
            _check_arm_ready_for_park(SimpleNamespace(ctrl_mode=2, teach_status=1, arm_status=0))

    def test_auto_geometry_75mm_paper_cup_routes_to_rim_wall(self) -> None:
        """75mm 纸杯（外径小于 78mm 但顶部为中空环）必须优先路由至 rim_wall 而非硬夹实心。"""
        rng = np.random.default_rng(101)
        plane_z = -0.22
        thetas = rng.uniform(-math.pi, math.pi, 900)
        rs = rng.uniform(0.032, 0.0375, 900)  # 外径 75mm，壁厚 5.5mm
        zs = rng.uniform(plane_z + 0.006, plane_z + 0.085, 900)
        pts = np.column_stack((0.43 + rs * np.cos(thetas), rs * np.sin(thetas), zs))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="paper cup")
        gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
        cands = gen.generate(scene, grasp_mode="auto_geometry")
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "rim_wall")
        self.assertLessEqual(cands[0].approach_tilt_deg, 5.0)

    def test_auto_geometry_95mm_solid_rejects_object_too_wide(self) -> None:
        """95mm 实心宽物体在 auto_geometry 下必须 Fail-Closed 抛出 OBJECT_TOO_WIDE。"""
        from grasp_6dof.antipodal_sampler import ObjectTooWideError

        rng = np.random.default_rng(102)
        plane_z = -0.22
        xs = rng.uniform(0.43 - 0.060, 0.43 + 0.060, 1200)
        ys = rng.uniform(-0.0475, 0.0475, 1200)  # 宽 95mm > 78mm
        zs = np.full(1200, plane_z + 0.065)
        pts = np.column_stack((xs, ys, zs))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="large_box")
        gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
        with self.assertRaises(ObjectTooWideError) as ctx:
            gen.generate(scene, grasp_mode="auto_geometry")
        self.assertIn("OBJECT_TOO_WIDE", str(ctx.exception))

    def test_auto_geometry_60mm_bottle_routes_to_solid_antipodal(self) -> None:
        """60mm 实心圆柱矿泉水瓶应路由至 solid_antipodal 且满张开 92mm。"""
        rng = np.random.default_rng(103)
        plane_z = -0.22
        xs = rng.uniform(0.43 - 0.095, 0.43 + 0.095, 1000)
        ys = rng.uniform(-0.030, 0.030, 1000)  # 直径 60mm <= 78mm
        zs = plane_z + 0.030 + np.sqrt(np.maximum(0.0, 0.030**2 - ys**2))
        pts = np.column_stack((xs, ys, zs))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="plastic bottle")
        gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
        cands = gen.generate(scene, grasp_mode="auto_geometry")
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "solid_antipodal")
        self.assertAlmostEqual(cands[0].approach_opening_m, 0.092, places=3)

    def test_depth_inpaint_fills_sparse_holes_and_rejects_sparse_mask(self) -> None:
        """掩码内零散空洞应被 5x5 邻域中值补全；有效占比 < 35% 必须抛 DEPTH_INSUFFICIENT。"""
        from grasp_6dof.pointcloud import DepthInsufficientError, inpaint_depth_in_mask

        depth = np.full((60, 60), 0.35, dtype=np.float32)
        mask = np.zeros((60, 60), dtype=bool)
        mask[10:50, 10:50] = True
        # 挖 10% 孤立空洞 -> 应成功补全
        depth[20:24, 20:24] = 0.0
        depth[30, 30] = np.nan
        filled, ratio = inpaint_depth_in_mask(depth, mask, min_valid_ratio=0.35)
        self.assertGreater(ratio, 0.85)
        self.assertTrue(np.isfinite(filled[30, 30]))
        self.assertAlmostEqual(float(filled[30, 30]), 0.35, places=3)

        # 挖 80% 空洞（仅剩 20% < 35%）-> 必须 Fail-Closed 抛 DEPTH_INSUFFICIENT
        bad_depth = np.zeros((60, 60), dtype=np.float32)
        bad_depth[12:20, 12:20] = 0.35
        with self.assertRaises(DepthInsufficientError) as ctx:
            inpaint_depth_in_mask(bad_depth, mask, min_valid_ratio=0.35)
        self.assertIn("DEPTH_INSUFFICIENT", str(ctx.exception))

    def test_grounded_collision_box_and_remote_vision_selection(self) -> None:
        """验证单视角接地碰撞盒贴合支撑平面，及 remote_vision 多实例按黄金中心择优。"""
        from grasp_6dof.pointcloud import compute_grounded_collision_box
        from grasp_6dof.remote_vision import select_best_wrist_detection

        rng = np.random.default_rng(104)
        plane_z = -0.22
        pts = np.column_stack((
            rng.uniform(0.40, 0.46, 300),
            rng.uniform(-0.03, 0.03, 300),
            np.full(300, plane_z + 0.08),  # 仅顶面点云（单视角无底面）
        ))
        scene = _make_scene_from_pts(pts, plane_z=plane_z, class_hint="plastic bottle")
        box = compute_grounded_collision_box(scene)
        dims = box["dimensions_m"]
        cz = box["center_base"][2]
        # 盒底 = cz - dims[2]/2 必须紧贴 plane_z (-0.22)
        self.assertAlmostEqual(cz - 0.5 * dims[2], plane_z, places=3)
        self.assertAlmostEqual(dims[2], 0.08, places=3)

        # remote_vision 多实例择优（不传深度时优先画面中心）
        dets = [
            {"label": "plastic bottle", "confidence": 0.95, "bbox_xyxy": [10, 10, 70, 90]},
            {"label": "plastic bottle", "confidence": 0.80, "bbox_xyxy": [280, 200, 360, 280]},
        ]
        _, conf, chosen = select_best_wrist_detection(dets, (480, 640))
        self.assertEqual(chosen["bbox_xyxy"], [280, 200, 360, 280])
        self.assertAlmostEqual(conf, 0.80, places=2)



    def test_synced_joint_trajectory_proportioned_and_smooth(self):
        """100Hz 五次多项式同步轨迹应保证 6 轴同比例推进、首末平滑且速度受控。"""
        import math
        from grasp_6dof.run_grasp6dof_cycle import build_synced_joint_trajectory

        q0 = [0.0, math.radians(61.0), math.radians(-6.0), 0.0, math.radians(-50.0), 0.0]
        q1 = [math.radians(8.0), math.radians(105.0), math.radians(-85.0), math.radians(-5.0), math.radians(30.0), math.radians(12.0)]
        pts, dur_s, dt_s = build_synced_joint_trajectory(q0, q1, spd=12, hz=100.0)
        self.assertGreater(len(pts), 50)
        self.assertGreater(dur_s, 1.0)
        # 终点精确收敛
        for a, b in zip(pts[-1], q1):
            self.assertAlmostEqual(a, b, places=9)
        # 中间任意帧各运动轴完成进度比例完全一致（消除慢轴掉队）
        mid = pts[len(pts) // 2]
        ratios = [(mid[i] - q0[i]) / (q1[i] - q0[i]) for i in range(6)]
        for r in ratios[1:]:
            self.assertAlmostEqual(r, ratios[0], places=6)
        # 首末步长极小（Minimum-Jerk 启停无冲击），峰值角速度不越限
        max_step_deg = max(
            math.degrees(max(abs(pts[k][j] - (q0[j] if k == 0 else pts[k - 1][j])) for j in range(6)))
            for k in range(len(pts))
        )
        peak_deg_s = max_step_deg / dt_s
        self.assertLessEqual(peak_deg_s, 12 * 5.8 * 1.08)
        first_step_deg = math.degrees(max(abs(pts[0][j] - q0[j]) for j in range(6)))
        self.assertLess(first_step_deg, 0.05)


    def test_auto_geometry_oblique_tall_mug_routes_to_rim_wall(self) -> None:
        """100mm 立式马克杯在斜视仅见半圈杯沿 + 低杯底时，仍应路由至 rim_wall 且 close_target=0。"""
        rng = np.random.default_rng(204)
        plane_z = -0.22
        # 半圈高杯沿 (theta in [-pi/2, pi/2], r=38..42mm, h=96..102mm)
        th_rim = rng.uniform(-0.55 * math.pi, 0.55 * math.pi, 260)
        r_rim = rng.uniform(0.036, 0.042, 260)
        z_rim = plane_z + rng.uniform(0.094, 0.102, 260)
        pts_rim = np.column_stack((0.46 + r_rim * np.cos(th_rim), r_rim * np.sin(th_rim), z_rim))
        # 空心杯底 (r<=34mm, h=5..12mm)
        th_bot = rng.uniform(-math.pi, math.pi, 500)
        r_bot = np.sqrt(rng.uniform(0.0, 1.0, 500)) * 0.034
        z_bot = plane_z + rng.uniform(0.005, 0.012, 500)
        pts_bot = np.column_stack((0.46 + r_bot * np.cos(th_bot), r_bot * np.sin(th_bot), z_bot))
        scene = _make_scene_from_pts(np.vstack((pts_rim, pts_bot)), plane_z=plane_z, class_hint="mug")
        gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
        cands = gen.generate(scene, grasp_mode="auto_geometry")
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "rim_wall")
        self.assertAlmostEqual(cands[0].close_target_m, 0.0, places=6)

    def test_auto_geometry_75mm_apple_with_edge_spikes_not_rejected(self) -> None:
        """75mm 球体混入少量 4mm 边缘毛刺时不应误触发 OBJECT_TOO_WIDE。"""
        rng = np.random.default_rng(205)
        plane_z = -0.22
        th = rng.uniform(-math.pi, math.pi, 900)
        rr = np.sqrt(rng.uniform(0.0, 1.0, 900)) * 0.0375
        zs = plane_z + 0.035 + 0.032 * np.sqrt(np.maximum(0.0, 1.0 - (rr / 0.038) ** 2))
        pts = np.column_stack((0.46 + rr * np.cos(th), rr * np.sin(th), zs))
        # 注入 8 颗边缘深度毛刺（撑到 84mm）
        sp_th = np.linspace(0, 2 * math.pi, 8, endpoint=False)
        spikes = np.column_stack((0.46 + 0.042 * np.cos(sp_th), 0.042 * np.sin(sp_th), np.full(8, plane_z + 0.045)))
        scene = _make_scene_from_pts(np.vstack((pts, spikes)), plane_z=plane_z, class_hint="apple")
        gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
        cands = gen.generate(scene, grasp_mode="auto_geometry")
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "solid_antipodal")

    def test_auto_geometry_single_arc_thin_wall_cup_routes_to_rim_wall(self) -> None:
        """薄壁高容器仅单侧窄弧有口沿深度 + 完整低凹杯底时，应借全轮廓环心路由至 rim_wall 且 close_target=0。"""
        rng = np.random.default_rng(206)
        plane_z = -0.22
        # 仅单侧 40° 窄弧高口沿 (r=38..46mm, h=95..102mm)
        th_rim = rng.uniform(0.35 * math.pi, 0.58 * math.pi, 90)
        r_rim = rng.uniform(0.038, 0.046, 90)
        z_rim = plane_z + rng.uniform(0.095, 0.102, 90)
        pts_rim = np.column_stack((0.46 + r_rim * np.cos(th_rim), r_rim * np.sin(th_rim), z_rim))
        # 完整低凹杯底 (r<=38mm, h=4..10mm)
        th_bot = rng.uniform(-math.pi, math.pi, 520)
        r_bot = np.sqrt(rng.uniform(0.0, 1.0, 520)) * 0.038
        z_bot = plane_z + rng.uniform(0.004, 0.010, 520)
        pts_bot = np.column_stack((0.46 + r_bot * np.cos(th_bot), r_bot * np.sin(th_bot), z_bot))
        scene = _make_scene_from_pts(np.vstack((pts_rim, pts_bot)), plane_z=plane_z, class_hint="thin_cup")
        gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
        cands = gen.generate(scene, grasp_mode="auto_geometry")
        self.assertGreater(len(cands), 0)
        self.assertEqual(cands[0].grasp_mode, "rim_wall")
        self.assertAlmostEqual(cands[0].close_target_m, 0.0, places=6)
        self.assertLessEqual(cands[0].approach_tilt_deg, 5.0)

if __name__ == "__main__":
    unittest.main()
