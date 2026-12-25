"""篮周可达区选点、篮心投影、零线速度原地转向与前视 D435i 近障护栏单元测试。"""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from basket_approach_zone import (
    BasketZoneConfig,
    infer_basket_center,
    load_basket_zone_config,
    project_basket_center_from_rgbd,
    select_approach_pose,
    within_basket_approach_zone,
)
from basket_rgbd_detector import BasketObservation
from basket_visual_handoff import HandoffConfig, HandoffGate
from calibrate_basket_center import update_basket_center_yaml_text
from face_basket_in_place import (
    FaceBasketConfig,
    SectorBasketSearch,
    basket_close_for_docking,
    compute_anti_creep_reverse_trim,
    compute_turn_step,
    compute_visual_centering_step,
    front_obstacle_depth_m,
    should_skip_turn,
    visual_observation_centered,
)


def _make_grid(width: int, height: int, resolution: float, origin_xy: tuple[float, float], data: list[int]):
    return SimpleNamespace(
        info=SimpleNamespace(
            width=width,
            height=height,
            resolution=resolution,
            origin=SimpleNamespace(position=SimpleNamespace(x=origin_xy[0], y=origin_xy[1])),
        ),
        data=data,
    )


def _make_basket_obs(
    *,
    near_depth_m: float = 0.65,
    safety_depth_m: float | None = None,
    bearing_deg: float = 4.0,
    confidence: float = 0.90,
    clipped: bool = False,
    bbox_xyxy: tuple[int, int, int, int] = (200, 140, 440, 360),
    width: int = 640,
    height: int = 480,
) -> BasketObservation:
    mask = np.zeros((height, width), dtype=np.uint8)
    x1, y1, x2, y2 = bbox_xyxy
    mask[y1:y2, x1:x2] = 255
    return BasketObservation(
        bbox_xyxy=bbox_xyxy,
        center_pixel=((x1 + x2) // 2, (y1 + y2) // 2),
        mask_pixels=(x2 - x1) * (y2 - y1),
        area_fraction=((x2 - x1) * (y2 - y1)) / float(width * height),
        depth_m=near_depth_m + 0.04,
        near_depth_m=near_depth_m,
        safety_depth_m=near_depth_m if safety_depth_m is None else safety_depth_m,
        depth_spread_m=0.05,
        depth_pixels=500,
        bearing_deg=bearing_deg,
        position_camera_m=(0.0, 0.0, near_depth_m),
        confidence=confidence,
        clipped=clipped,
        mask=mask,
    )


def test_load_basket_zone_config_reads_explicit_and_inferred():
    staging = (1.676, -0.062, -82.4)
    doc_explicit = {
        "drop_zone": {
            "basket_center": {
                "x_m": 2.150,
                "y_m": -0.680,
                "approach_standoff_m": 1.00,
                "zone_handoff_radius_m": 1.15,
                "target_handoff_radius_m": 0.32,
                "visual_zone_radius_m": 1.55,
            }
        }
    }
    zone = load_basket_zone_config(doc_explicit, staging)
    assert zone.center_x_m == pytest.approx(2.150)
    assert zone.center_y_m == pytest.approx(-0.680)
    assert zone.approach_standoff_m == pytest.approx(1.00)
    assert zone.zone_handoff_radius_m == pytest.approx(1.15)

    inferred_zone = load_basket_zone_config({"drop_zone": {}}, staging)
    ix, iy = infer_basket_center(staging)
    assert inferred_zone.center_x_m == pytest.approx(ix)
    assert inferred_zone.center_y_m == pytest.approx(iy)


def test_project_basket_center_from_rgbd_and_yaml_update():
    # 机器狗在 (1.0, 0.0) 朝 +X (yaw=0)，篮子正前方 near_depth=0.60, bearing=0
    # 相机前伸 0.28 + 篮前壁 0.60 + 半篮深 0.20 = 1.08 -> (2.08, 0.0)
    bx, by = project_basket_center_from_rgbd((1.0, 0.0, 0.0), near_depth_m=0.60, bearing_deg=0.0)
    assert bx == pytest.approx(2.08, abs=1e-4)
    assert by == pytest.approx(0.0, abs=1e-4)

    # bearing=+30deg 表示在相机右侧 30°（即 map 的 -30° 方向）
    bx2, by2 = project_basket_center_from_rgbd((0.0, 0.0, 0.0), near_depth_m=0.80, bearing_deg=30.0)
    assert bx2 == pytest.approx(0.28 + 1.0 * math.cos(math.radians(-30.0)), abs=1e-4)
    assert by2 == pytest.approx(1.0 * math.sin(math.radians(-30.0)), abs=1e-4)

    sample_yaml = (
        "drop_zone:\n"
        "  basket_center:\n"
        "    frame_id: map\n"
        "    x_m: 1.788\n"
        "    y_m: -0.905\n"
        "    approach_standoff_m: 1.00\n"
    )
    updated = update_basket_center_yaml_text(sample_yaml, 2.1234, -0.6543)
    assert "x_m: 2.123" in updated
    assert "y_m: -0.654" in updated
    assert "approach_standoff_m: 1.00" in updated


def test_select_approach_pose_picks_nearest_side_and_avoids_obstacles():
    zone = BasketZoneConfig(center_x_m=1.80, center_y_m=-0.90, approach_standoff_m=1.00)
    fallback = (1.68, -0.06, -82.4)

    pose_west, reason_west = select_approach_pose((0.0, -0.90), zone, fallback)
    assert "offset=+0deg" in reason_west
    assert pose_west[0] == pytest.approx(0.80, abs=1e-3)
    assert pose_west[1] == pytest.approx(-0.90, abs=1e-3)
    assert pose_west[2] == pytest.approx(0.0, abs=1e-2)

    data = [0] * (40 * 40)
    for iy in range(19, 22):
        for ix in range(9, 12):
            data[iy * 40 + ix] = 99
    grid = _make_grid(40, 40, 0.1, (-2.0, -2.0), data)
    zone0 = BasketZoneConfig(center_x_m=0.0, center_y_m=0.0, approach_standoff_m=1.00, max_cell_cost=50)
    pose_avoid, reason_avoid = select_approach_pose((-1.8, 0.0), zone0, fallback, costmap=grid)
    assert "offset=+0deg" not in reason_avoid
    assert math.hypot(pose_avoid[0], pose_avoid[1]) == pytest.approx(1.00, abs=1e-3)

    blocked = _make_grid(40, 40, 0.1, (-2.0, -2.0), [100] * (40 * 40))
    fb_pose, fb_reason = select_approach_pose((-1.8, 0.0), zone0, fallback, costmap=blocked)
    assert fb_pose == fallback
    assert fb_reason == "fallback_recorded_staging_pose"


def test_within_basket_approach_zone_and_visual_handoff():
    zone = BasketZoneConfig(
        center_x_m=1.788,
        center_y_m=-0.905,
        approach_standoff_m=1.00,
        zone_handoff_radius_m=1.15,
        target_handoff_radius_m=0.32,
        visual_zone_radius_m=1.55,
    )
    target_xy = (1.788, 0.095)
    assert within_basket_approach_zone((1.788, 0.20), target_xy, zone)[0] is True
    assert within_basket_approach_zone((0.90, -0.40), target_xy, zone)[0] is True
    assert within_basket_approach_zone((0.00, 0.00), target_xy, zone)[0] is False

    gate = HandoffGate(HandoffConfig(map_radius_m=1.55, full_max_depth_m=0.90))
    obs = _make_basket_obs(near_depth_m=0.82, bearing_deg=8.0, confidence=0.92)
    for fid in (1, 2, 3):
        gate.observe(fid, obs, now=10.0 + fid * 0.1)
    assert gate.ready(1.30, math.pi / 2.0, 10.4) is False
    assert (
        gate.ready(1.30, math.pi / 2.0, 10.4, allow_any_approach_heading=True, custom_map_radius_m=1.55)
        is True
    )


def test_pure_in_place_turn_never_outputs_linear_velocity_even_on_slam_jump():
    cfg = FaceBasketConfig(
        yaw_tolerance_deg=8.0,
        overshoot_stop_deg=25.0,
        max_yaw_rate_rps=0.25,
        min_yaw_rate_rps=0.16,
        slowdown_angle_deg=28.0,
        max_odom_drift_m=0.35,
    )
    anchor_odom = (0.0, 0.0)
    basket = (0.0, 1.0)

    # 哪怕 map 坐标出现跳变、Sport 里程计小幅晃动，也严禁输出非零 vx / vy
    cmd_far = compute_turn_step(anchor_odom, (0.05, -0.02), (0.30, -0.25), 0.0, basket, locked_sign=1, config=cfg)
    assert not cmd_far.done and not cmd_far.abort
    assert cmd_far.vx_mps == 0.0
    assert cmd_far.vy_mps == 0.0
    assert cmd_far.wz_rps == pytest.approx(0.25, abs=1e-4)

    # 过零停止不来回振荡
    cmd_over = compute_turn_step(anchor_odom, (0.02, 0.01), (0.0, 0.0), math.radians(100.0), basket, locked_sign=1, config=cfg)
    assert cmd_over.done and not cmd_over.abort
    assert cmd_over.wz_rps == 0.0
    assert cmd_over.reason == "aligned_overshoot_stop"

    # Sport 里程计真实位移超过 0.35 m 才安全中止
    cmd_abort = compute_turn_step(anchor_odom, (0.40, 0.0), (0.0, 0.0), 0.0, basket, locked_sign=1, config=cfg)
    assert cmd_abort.abort and not cmd_abort.done
    assert cmd_abort.wz_rps == 0.0


def test_close_basket_handoff_and_front_depth_obstacle_guard():
    cfg = FaceBasketConfig(close_basket_handoff_depth_m=0.42, front_obstacle_stop_depth_m=0.35)

    # 即使只看到单侧黄篮边缘，只要 safety_depth_m <= 0.42 m 必须立刻触发贴篮交棒
    close_edge = _make_basket_obs(
        near_depth_m=0.40, safety_depth_m=0.36, bearing_deg=25.0, clipped=True, bbox_xyxy=(420, 120, 640, 400)
    )
    assert visual_observation_centered(close_edge, cfg) is False
    assert basket_close_for_docking(close_edge, cfg) is True

    far_basket = _make_basket_obs(near_depth_m=0.75, safety_depth_m=0.72, bearing_deg=5.0, clipped=False)
    assert visual_observation_centered(far_basket, cfg) is True
    assert basket_close_for_docking(far_basket, cfg) is False

    # 前视深度图中央出现 0.28 m 矮障碍物 -> 被准确检出触发急停
    depth_blocked = np.full((480, 640), 1.50, dtype=np.float32)
    depth_blocked[200:320, 260:380] = 0.28
    d_min = front_obstacle_depth_m(depth_blocked)
    assert d_min is not None and d_min < cfg.front_obstacle_stop_depth_m

    # 前方空旷（1.5 m），仅边缘有近物（不在中央 ROI 内）-> 不误报
    depth_clear = np.full((480, 640), 1.50, dtype=np.float32)
    depth_clear[0:40, 0:40] = 0.20
    d_clear = front_obstacle_depth_m(depth_clear)
    assert d_clear is not None and d_clear >= 1.45


def test_should_skip_prealign_turn_threshold():
    assert should_skip_turn(15.0, 40.0) is True
    assert should_skip_turn(-39.5, 40.0) is True
    assert should_skip_turn(55.0, 40.0) is False
    assert should_skip_turn(-120.0, 40.0) is False
    assert should_skip_turn(5.0, 0.0) is False


def test_anti_creep_reverse_trim_is_strictly_non_positive():
    cfg = FaceBasketConfig()
    # 静止或微动 -> 0.0
    assert compute_anti_creep_reverse_trim(0.0, 0.0, cfg) == 0.0
    assert compute_anti_creep_reverse_trim(0.005, 0.01, cfg) == 0.0
    # 已经在轻微后退 -> 立刻归 0.0，绝不倒跑
    assert compute_anti_creep_reverse_trim(-0.02, 0.05, cfg) == 0.0
    # 检测到正向溜车 (+0.06 m/s, 溜出 4 cm) -> 柔和负向阻尼且不超限幅
    trim = compute_anti_creep_reverse_trim(0.06, 0.04, cfg)
    assert -cfg.max_anti_creep_mps <= trim < 0.0
    # 哪怕里程计往后跳了 -0.30 m，也绝不允许输出正值 vx > 0
    assert compute_anti_creep_reverse_trim(-0.005, -0.30, cfg) == 0.0
    cmd = compute_turn_step(
        (0.0, 0.0), (0.05, 0.0), (0.0, 0.0), 0.0, (0.0, 1.0), 1, cfg,
        measured_vx_mps=0.06, current_odom_yaw_rad=0.0,
    )
    assert -cfg.max_anti_creep_mps <= cmd.vx_mps < 0.0
    assert cmd.vy_mps == 0.0


def test_visual_centering_turns_right_for_positive_bearing_with_anti_creep():
    cfg = FaceBasketConfig()
    # 模拟本次实测场景：黄篮在画面右侧边缘 (+26°)，需右转 (wz < 0) 且带防前溜 (vx <= 0)
    cmd_right = compute_visual_centering_step(
        bearing_deg=26.0,
        is_fragment=True,
        fills_lateral_view=False,
        drift_m=0.05,
        measured_vx_mps=0.05,
        forward_creep_m=0.03,
        config=cfg,
    )
    assert not cmd_right.done and not cmd_right.abort
    assert cmd_right.wz_rps == pytest.approx(-cfg.visual_center_max_yaw_rate_rps, abs=1e-4)
    assert -cfg.max_anti_creep_mps <= cmd_right.vx_mps < 0.0
    assert cmd_right.vy_mps == 0.0

    # 完整黄篮居中在 +5.0° (<=8.0°) -> 完成居中
    cmd_done = compute_visual_centering_step(
        bearing_deg=5.0,
        is_fragment=False,
        fills_lateral_view=False,
        drift_m=0.06,
        measured_vx_mps=0.0,
        forward_creep_m=0.0,
        config=cfg,
    )
    assert cmd_done.done and not cmd_done.abort
    assert cmd_done.wz_rps == 0.0
    assert cmd_done.reason == "visual_centered"

    # 即便 |bearing|<=8°，若仍是单侧裁切碎片则继续转正直到完整入框
    cmd_frag = compute_visual_centering_step(
        bearing_deg=6.0,
        is_fragment=True,
        fills_lateral_view=False,
        drift_m=0.06,
        measured_vx_mps=0.0,
        forward_creep_m=0.0,
        config=cfg,
    )
    assert not cmd_frag.done and cmd_frag.wz_rps < 0.0


def test_sector_basket_search_sweeps_leg1_leg2_then_aborts():
    cfg = FaceBasketConfig()
    search = SectorBasketSearch(anchor_yaw_rad=0.0, first_sign=-1, limit_deg=42.0, yaw_rate_rps=0.20)

    # 第一段向右扫 (-1)
    c1 = search.step(math.radians(-15.0), drift_m=0.02, measured_vx_mps=0.04, forward_creep_m=0.02, config=cfg)
    assert not c1.done and not c1.abort
    assert c1.wz_rps == pytest.approx(-0.20)
    assert c1.vx_mps <= 0.0

    # 扫满 -43° -> 自动切第二段反向向左扫 (+1)
    c2 = search.step(math.radians(-43.0), drift_m=0.03, measured_vx_mps=0.0, forward_creep_m=0.0, config=cfg)
    assert not c2.done and not c2.abort
    assert c2.wz_rps == pytest.approx(+0.20)

    # 反向也扫满 +43° 仍未见黄篮 -> 安全中止
    c3 = search.step(math.radians(43.0), drift_m=0.04, measured_vx_mps=0.0, forward_creep_m=0.0, config=cfg)
    assert c3.abort and not c3.done
    assert c3.wz_rps == 0.0
