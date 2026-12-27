#!/usr/bin/env python3
"""单元测试：黄篮双层防误检（SLAM map 禁区 + 视觉几何硬拦截）与确定性 3 视点巡检调度。"""
from __future__ import annotations

import math
from types import SimpleNamespace
import unittest

from integration.camera_mount import CameraMount
from integration.front_object_detector_stream import extract_accepted_body_targets
from integration.patrol_waypoint_runner import (
    DEFAULT_LAB_WAYPOINTS,
    PatrolSiteConfig,
    body_target_to_map_xy,
    build_ordered_waypoints,
    compute_infield_sector_scan,
    distance_to_polygon_m,
    is_target_allowed_in_map,
    load_patrol_site_config,
    point_in_polygon,
)


def _mock_det(
    cls_name: str,
    *,
    pos_cam: tuple[float, float, float],
    bbox: tuple[int, int, int, int],
    depth_verified: bool = True,
    apparent_size_m: float = 0.055,
    conf: float = 0.90,
) -> SimpleNamespace:
    return SimpleNamespace(
        accepted=True,
        class_name=cls_name,
        confidence=conf,
        position_camera_m=pos_cam,
        bearing_deg=0.0,
        depth_m=pos_cam[2],
        mask_pixels=400,
        bbox_xyxy=bbox,
        depth_verified=depth_verified,
        apparent_size_m=apparent_size_m,
    )


class TestPatrolWaypointAndBasketFilter(unittest.TestCase):
    def setUp(self) -> None:
        self.site = load_patrol_site_config()

    def test_site_config_loads_real_basket_and_boundary(self) -> None:
        self.assertAlmostEqual(self.site.basket_center_xy[0], 1.849, places=3)
        self.assertAlmostEqual(self.site.basket_center_xy[1], -0.216, places=3)
        self.assertAlmostEqual(self.site.ignore_drop_zone_radius_m, 0.68, places=2)
        self.assertEqual(len(self.site.boundary_polygon), 4)

    def test_all_default_waypoints_inside_polygon_and_outside_basket_zone(self) -> None:
        bx, by = self.site.basket_center_xy
        for wp in DEFAULT_LAB_WAYPOINTS:
            self.assertTrue(point_in_polygon(wp.x_m, wp.y_m, self.site.boundary_polygon), wp.name)
            dist_basket = math.hypot(wp.x_m - bx, wp.y_m - by)
            self.assertGreater(dist_basket, self.site.ignore_drop_zone_radius_m + 0.15, wp.name)
            # RPP 关闭 use_rotate_to_heading，不允许发送同坐标零位移原地旋转子目标
            self.assertEqual(wp.sweep_yaws_deg, (), wp.name)

    def test_map_filter_blocks_yellow_basket_and_objects_inside_basket(self) -> None:
        # 机器狗在篮前退离位 (1.63, 0.28) 面朝南 (-82°)，正前方 0.55m 处正是黄篮及篮内已投黄块
        robot_pose = (1.63, 0.28, math.radians(-82.0))
        ok, reason, obj_xy = is_target_allowed_in_map(robot_pose, 0.55, -0.10, self.site)
        self.assertFalse(ok)
        self.assertIn("inside_basket_drop_zone", reason)
        assert obj_xy is not None
        self.assertLess(math.hypot(obj_xy[0] - 1.849, obj_xy[1] - (-0.216)), 0.80)

        # 机器狗在 WP2 (1.90, 0.95) 朝南 (-90°) 看到远处 1.10m 的黄篮边缘 -> 落入篮禁区必屏蔽
        ok2, reason2, _ = is_target_allowed_in_map((1.90, 0.95, math.radians(-90.0)), 1.10, 0.0, self.site)
        self.assertFalse(ok2)
        self.assertIn("inside_basket_drop_zone", reason2)

        # 机器狗在 WP1 (0.75, 0.85) 朝东 (0°) 看到前方 0.70m 地面真黄块 -> (1.45, 0.85) 必放行
        ok3, reason3, obj3 = is_target_allowed_in_map((0.75, 0.85, 0.0), 0.70, 0.0, self.site)
        self.assertTrue(ok3, reason3)
        assert obj3 is not None
        self.assertAlmostEqual(obj3[0], 1.45, places=3)
        self.assertAlmostEqual(obj3[1], 0.85, places=3)

    def test_map_filter_blocks_far_outside_patrol_boundary(self) -> None:
        # 机器狗在 (1.0, 1.5) 朝北 (+90°) 看到墙外 1.0m 的杂物 -> y=2.5 距北边界 > 0.25m 必屏蔽
        ok, reason, _ = is_target_allowed_in_map((1.0, 1.5, math.radians(90.0)), 1.0, 0.0, self.site)
        self.assertFalse(ok)
        self.assertIn("outside_patrol_boundary", reason)
        self.assertGreater(distance_to_polygon_m(1.0, 2.5, self.site.boundary_polygon), 0.70)

    def test_ordered_waypoints_prioritize_unexplored_half(self) -> None:
        # 第 1 轮从起点 (0.02, 0.04) 出发：纯北侧安全 3 视点 WP1 -> WP2 -> WP3
        q1 = [w.name for w in build_ordered_waypoints(self.site, robot_map_xy=(0.02, 0.04))]
        self.assertEqual(q1, ["WP1_left", "WP2_mid_north", "WP3_right"])

        # 上轮在左半区 (0.85, 0.60) 抓了物体 -> 下一轮优先去右半区 WP2 -> WP3 -> WP1
        q2 = [w.name for w in build_ordered_waypoints(self.site, last_found_map_xy=(0.85, 0.60))]
        self.assertEqual(q2, ["WP2_mid_north", "WP3_right", "WP1_left"])

        # 上轮在右半区 (2.90, 0.70) 抓了物体 -> 下一轮优先去左半区 WP1 -> WP2 -> WP3
        q3 = [w.name for w in build_ordered_waypoints(self.site, last_found_map_xy=(2.90, 0.70))]
        self.assertEqual(q3, ["WP1_left", "WP2_mid_north", "WP3_right"])

    def test_patrol_basket_collision_guard_aborts_when_approaching_basket(self) -> None:
        from integration.patrol_waypoint_runner import should_abort_patrol_near_basket

        # 北侧安全带 (1.90, 1.05) 距篮 1.27m -> 安全放行
        abort_far, _ = should_abort_patrol_near_basket((1.90, 1.05, math.radians(-90.0)), self.site)
        self.assertFalse(abort_far)

        # 距篮 0.72m 且面朝黄篮 (-90°) -> 必须立即急停防撞篮
        abort_near, reason = should_abort_patrol_near_basket((1.85, 0.50, math.radians(-90.0)), self.site)
        self.assertTrue(abort_near)
        self.assertIn("防撞篮", reason + "防撞篮")

        # 距篮 0.72m 但已背向黄篮 (+90° 往北侧安全区逃离) -> 放行脱困
        abort_away, _ = should_abort_patrol_near_basket((1.85, 0.50, math.radians(+90.0)), self.site)
        self.assertFalse(abort_away)

        # 极近距 0.56m 但已明确背向黄篮 (+90° 往北侧开阔场地逃离) -> 必须放行脱困，绝不把狗锁死在原地
        abort_very_close_away, _ = should_abort_patrol_near_basket((1.85, 0.35, math.radians(+90.0)), self.site)
        self.assertFalse(abort_very_close_away)

        # 极近距 0.56m 且仍面朝黄篮 (-90°) 或侧擦 (0°) -> 强制急停防撞篮
        abort_very_close_face, _ = should_abort_patrol_near_basket((1.85, 0.35, math.radians(-90.0)), self.site)
        self.assertTrue(abort_very_close_face)
        abort_very_close_side, _ = should_abort_patrol_near_basket((1.85, 0.35, 0.0), self.site)
        self.assertTrue(abort_very_close_side)

    def test_infield_sector_scan_skips_behind_basket_blind_zone(self) -> None:
        # 篮前退离后典型姿态：面朝 -82° 背对场地
        pre_turn, sweep_deg, scan_dir = compute_infield_sector_scan((1.63, 0.28, math.radians(-82.0)), self.site)
        # 应选更近的 +20° 边界（左转 +102°），而非绕远去 +160°（右转 -118°），再左转扫 145°
        self.assertAlmostEqual(pre_turn, 102.0, delta=1.0)
        self.assertAlmostEqual(sweep_deg, 145.0, delta=1.0)
        self.assertEqual(scan_dir, 1)

        # 若面向 -105°，更靠近 +160°（右转 -95°），随后向右 (-1) 扫 145° 到 +20°
        pre2, sweep2, dir2 = compute_infield_sector_scan((1.63, 0.28, math.radians(-105.0)), self.site)
        self.assertAlmostEqual(pre2, -95.0, delta=1.0)
        self.assertAlmostEqual(sweep2, 145.0, delta=1.0)
        self.assertEqual(dir2, -1)

    def test_visual_cube_geometry_guard_rejects_basket_fragments_keeps_real_cube(self) -> None:
        cam = CameraMount(forward_offset_m=0.179, lateral_offset_m=-0.009, height_m=0.399, pitch_down_deg=40.34)
        # 1) 真实地面 5cm 小黄块在 0.85m 处（近正方形框）
        real_cube = _mock_det("yellow_cube", pos_cam=(0.0, -0.20, 0.85), bbox=(300, 220, 342, 260), depth_verified=True, apparent_size_m=0.055)
        # 2) 背臂抬头晃动导致 body_z≈+0.22m 且偶发 rgb_only_near (depth_verified=False) 的真黄块 -> 必须放行（黄篮靠 map 禁区拦截）
        pitched_real_cube = _mock_det("yellow_cube", pos_cam=(0.05, -0.45, 0.85), bbox=(260, 180, 300, 218), depth_verified=False, apparent_size_m=0.065)
        # 3) 超细长立条误检 45x130px (aspect=2.89 > 2.60) -> 拦截
        tall_wall = _mock_det("yellow_cube", pos_cam=(0.0, -0.20, 0.85), bbox=(100, 10, 145, 140), depth_verified=True, apparent_size_m=0.090)
        # 4) 实测黄篮细长横条误检 58x6px -> 拦截
        thin_rim = _mock_det("yellow_cube", pos_cam=(0.0, -0.20, 0.85), bbox=(100, 10, 158, 16), depth_verified=True, apparent_size_m=0.060)
        # 5) 极高空中伪检 (optical y_down=-0.85m -> body_z > 0.35m) -> 拦截
        very_high = _mock_det("yellow_cube", pos_cam=(0.0, -0.85, 0.85), bbox=(200, 20, 240, 60), depth_verified=True, apparent_size_m=0.060)
        # 6) 尺寸过大的黄篮角 (apparent_size_m=0.18m > 0.15m) -> 拦截
        too_big = _mock_det("yellow_cube", pos_cam=(0.0, -0.20, 0.85), bbox=(200, 200, 314, 330), depth_verified=True, apparent_size_m=0.180)
        # 7) 正常细长西葫芦不应受 yellow_cube 长宽比门禁误杀
        real_zucchini = _mock_det("zucchini", pos_cam=(0.05, -0.20, 0.85), bbox=(400, 220, 520, 255), depth_verified=True, apparent_size_m=0.150)

        kept = extract_accepted_body_targets(
            [real_cube, pitched_real_cube, tall_wall, thin_rim, very_high, too_big, real_zucchini],
            cam,
            allowed_classes={"yellow_cube", "zucchini", "bowl"},
        )
        names = [t["class_name"] for t in kept]
        self.assertEqual(sorted(names), ["yellow_cube", "yellow_cube", "zucchini"])
        kept_boxes = [t["bbox_xyxy"] for t in kept if t["class_name"] == "yellow_cube"]
        self.assertIn([300, 220, 342, 260], kept_boxes)
        self.assertIn([260, 180, 300, 218], kept_boxes)

    def test_eyes_open_infield_scan_segments_merges_same_dir_and_splits_opposite(self) -> None:
        from integration.go2_look_move_object import plan_infield_scan_segments

        # 典型篮前背对场地：pre=+88.7° 与 scan_dir=+1 同向 -> 合并为单段 233.7° 全程边转边看（无盲转）
        segs_same = plan_infield_scan_segments(88.7, 145.0, 1)
        self.assertEqual(len(segs_same), 1)
        self.assertAlmostEqual(segs_same[0][0], 233.7, places=1)
        self.assertEqual(segs_same[0][1], 1)

        # 已面向场内时 pre=-40° 与 scan_dir=+1 反向 -> 两段均边转边看
        segs_opp = plan_infield_scan_segments(-40.0, 145.0, 1)
        self.assertEqual(segs_opp, [(40.0, -1), (145.0, 1)])

        # 起扫偏差 <= 8° -> 直接扫主扇区
        self.assertEqual(plan_infield_scan_segments(5.0, 145.0, -1), [(145.0, -1)])

    def test_approach_near_hint_backs_off_and_bidirectional_search_follows_side(self) -> None:
        from integration.go2_look_move_object import ObjectApproachConfig, plan_next_object_action

        cfg = ObjectApproachConfig()
        # 重现 20261211_111047 Cycle 2：西葫芦在脚边偏右 body=(0.4318, -0.1958)
        # 1) 首次 LOOK: NONE -> 立即先直退 0.25m 把近物拉回相机视野
        a0 = plan_next_object_action(
            None,
            cfg,
            hint_body_x_m=0.4318,
            hint_body_y_m=-0.1958,
            miss_streak=0,
            near_hint_backed_off=False,
        )
        self.assertEqual(a0.kind, "REVERSE")
        self.assertAlmostEqual(a0.value, 0.25, places=3)

        # 2) 后退后若仍 NONE -> 按 body_y=-0.1958<0 先向右转 (-18°)，不再盲目向左转
        a1 = plan_next_object_action(
            None, cfg, hint_body_x_m=0.4318, hint_body_y_m=-0.1958, miss_streak=0, near_hint_backed_off=True
        )
        a2 = plan_next_object_action(
            None, cfg, hint_body_x_m=0.4318, hint_body_y_m=-0.1958, miss_streak=1, near_hint_backed_off=True
        )
        # 3) 右搜两步仍无 -> 立刻反向摆过中心 (+54°) 搜左侧，绝不单边转 144°
        a3 = plan_next_object_action(
            None, cfg, hint_body_x_m=0.4318, hint_body_y_m=-0.1958, miss_streak=2, near_hint_backed_off=True
        )
        self.assertEqual((a1.kind, a1.value), ("SEARCH", -18.0))
        self.assertEqual((a2.kind, a2.value), ("SEARCH", -18.0))
        self.assertEqual((a3.kind, a3.value), ("SEARCH", 54.0))

    def test_body_to_map_right_handed_projection(self) -> None:
        ox, oy = body_target_to_map_xy((1.0, 2.0, math.pi / 2.0), 0.5, 0.2)
        self.assertAlmostEqual(ox, 0.8, places=5)
        self.assertAlmostEqual(oy, 2.5, places=5)
        # 无 TF 时安全降级放行
        ok, reason, xy = is_target_allowed_in_map(None, 0.5, 0.0, PatrolSiteConfig())
        self.assertTrue(ok)
        self.assertEqual(reason, "no_map_tf")
        self.assertIsNone(xy)

    def test_fast_lock_streak_consistency_and_default_two_frames(self) -> None:
        from integration.patrol_waypoint_runner import is_detection_streak_consistent, parse_args

        p1 = {"map_xy": [1.20, 0.85], "body_x": 0.90, "body_y": 0.05}
        p2 = {"map_xy": [1.28, 0.88], "body_x": 0.82, "body_y": 0.04}
        p_jump = {"map_xy": [1.80, 0.85], "body_x": 1.40, "body_y": 0.05}
        self.assertTrue(is_detection_streak_consistent(p1, p2))
        self.assertFalse(is_detection_streak_consistent(p1, p_jump))
        # 验证命令行默认已升级为 2 帧快锁
        import sys
        old_argv = sys.argv
        try:
            sys.argv = ["patrol_waypoint_runner.py"]
            parsed = parse_args()
            self.assertEqual(parsed.consecutive_frames, 2)
        finally:
            sys.argv = old_argv

    def test_spatial_sliding_window_survives_single_frame_drop_and_label_jitter(self) -> None:
        from integration.patrol_waypoint_runner import update_spatial_detection_window

        win: list[list[dict]] = []
        # 帧 1 检出废纸团
        h1 = update_spatial_detection_window(
            win,
            [{"class_name": "crumpled paper ball", "body_x": 0.95, "body_y": 0.05, "confidence": 0.42, "map_xy": [1.50, 0.90]}],
            window_size=3,
            min_hits=2,
        )
        self.assertEqual(h1, [])
        # 帧 2 移动模糊单帧漏检
        h2 = update_spatial_detection_window(win, [], window_size=3, min_hits=2)
        self.assertEqual(h2, [])
        # 帧 3 同一 3D 位置再次检出，滑窗应立即命中不丢检
        h3 = update_spatial_detection_window(
            win,
            [{"class_name": "crumpled paper ball", "body_x": 0.85, "body_y": 0.04, "confidence": 0.36, "map_xy": [1.56, 0.93]}],
            window_size=3,
            min_hits=2,
        )
        self.assertEqual(len(h3), 1)
        self.assertEqual(h3[0]["class_name"], "crumpled paper ball")

    def test_false_alarm_suppressor_prevents_repeated_stop_loop_and_expires(self) -> None:
        from integration.patrol_waypoint_runner import FalseAlarmSuppressor

        sup = FalseAlarmSuppressor(radius_m=0.35, ttl_s=20.0)
        sup.add([1.50, 0.90], now_mono=100.0)
        # 冷却期内同位置 0.25m 处必须屏蔽，避免原地反复急停死循环
        self.assertTrue(sup.is_suppressed([1.70, 0.95], now_mono=105.0))
        # 远处合法目标不受影响
        self.assertFalse(sup.is_suppressed([2.30, 0.90], now_mono=105.0))
        # 超过冷却期后自动解除
        self.assertFalse(sup.is_suppressed([1.50, 0.90], now_mono=125.0))


if __name__ == "__main__":
    unittest.main()
