#!/usr/bin/env python3
"""Go2 (v19 RL 运控) 统一四阶段返篮控制器（基于场地与相机物理约束的一体化闭环状态机）。

核心设计原则（告别碎片化阈值补丁）：
1. 物理光学边界驱动：前置 D435i 下俯 40.34° / 高 0.399m / 前偏 0.179m，
   黄篮高 0.23m 完整入画的视觉黄金区是距篮心 R_capture = 0.80m（<=0.90m）。
2. 开阔进近扇区约束：黄篮 (1.849, -0.216) 南侧紧贴桌腿与机箱，北/东北/西北
   方位角 [+25°, +155°] 为开阔瓷砖通道，自由就近投影到视觉捕获弧 P_arc。
3. 全程共用单条 20Hz RGB-D 后台流：零重复建连，直行途中只要通过“距离 + 方位 + 3D反投影 + 连续2帧”
   四重真篮校验即无缝切入 20Hz 连续视觉伺服；遇真障碍（静障或未知动态障）返回退出码 20 交 Nav2 绕行至捕获弧。
4. 有界视觉捕获（消灭盲区原地死转 12 圈）：若未见黄篮，先按地图距离判断是否在盲区外并带双传感器防撞
   安全前移拉进视野，再执行有界窄扇扫 (+22°, -44°, +66°)。
5. 静止双帧终段验收收口：连续伺服预留 5.5cm RL 刹停滑行余量，停稳后采 2 帧静止新鲜帧复核，
   内置防镂空跳深护栏与唯一终段微补，稳定停在距篮近沿 ~0.18~0.22m 后交由外层缓趴投篮。
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import os
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from basket_approach_zone import project_basket_center_from_rgbd  # noqa: E402
from camera_mount import CameraMount  # noqa: E402
from face_basket_in_place import (  # noqa: E402
    compute_target_yaw_to_basket,
    load_basket_zone_from_yaml,
)
from go2_look_move_dock import (  # noqa: E402
    TargetMeasurement,
    aggregate_static_measurements,
    compute_final_blind_advance_m,
)
from go2_piper_chassis_control import (  # noqa: E402
    clamp,
    compute_projected_forward_m,
    normalize_angle_rad,
)
from rl_chassis_actions import (  # noqa: E402
    DEFAULT_MISSION_YAML,
    DEFAULT_RL_STATE_PATH,
    RlServoProfile,
    _create_rl_motion_node,
    basket_observation_to_measurement,
    check_straight_line_clearance,
    compute_continuous_basket_servo_cmd,
    compute_front_roi_min_depth_m,
    evaluate_dock_near_drop_guard,
)


@dataclass(frozen=True, slots=True)
class BasketReturnConfig:
    """返篮全链路物理参数（全部由场地与传感器几何导出）。"""

    basket_center_xy: tuple[float, float] = (1.849, -0.216)
    # 视觉黄金捕获弧：R=0.80m 保证 40.34° 下俯相机完整拍到 23cm 高黄篮；+25°~+155° 避开南侧桌腿/机箱
    capture_radius_m: float = 0.80
    capture_inner_radius_m: float = 0.90
    arc_min_angle_deg: float = 25.0
    arc_max_angle_deg: float = 155.0
    basket_core_keepout_m: float = 0.52
    min_map_clearance_m: float = 0.34
    max_direct_drive_m: float = 3.80
    min_drive_exec_m: float = 0.12

    # 前置 D435i 外参（用于平地砖剔除与 3D 篮心反投影校验）
    camera_forward_offset_m: float = 0.179
    camera_lateral_offset_m: float = -0.009
    camera_height_m: float = 0.399
    camera_pitch_down_deg: float = 40.34
    min_obstacle_height_m: float = 0.06

    # 阶段 1 直行无缝切视觉伺服的四重真篮校验门禁（防地面 yellow_cube 误触发）
    visual_handoff_max_map_dist_m: float = 1.22
    visual_handoff_max_yaw_err_deg: float = 32.0
    visual_handoff_max_bearing_deg: float = 22.0
    visual_handoff_max_depth_m: float = 1.05
    visual_handoff_max_proj_err_m: float = 0.55
    visual_handoff_consecutive_frames: int = 2
    drive_roi_stop_depth_m: float = 0.40
    drive_lidar_stop_m: float = 0.42
    drive_basket_safety_stop_m: float = 0.22

    # 阶段 2 有界视觉捕获（盲区主动拉近 + 有界窄扇扫）
    blind_nudge_trigger_dist_m: float = 0.88
    blind_nudge_target_dist_m: float = 0.78
    blind_nudge_max_step_m: float = 0.28
    blind_nudge_min_step_m: float = 0.14
    blind_nudge_max_attempts: int = 2
    blind_nudge_min_lidar_m: float = 0.50
    blind_nudge_min_roi_m: float = 0.45
    # 绝对角度依次覆盖 +22°, -22°, +44°, -44°，叠加相机 ±28° HFOV 对称覆盖 [-72°, +72°]
    narrow_scan_steps_deg: tuple[float, ...] = (22.0, -44.0, 66.0, -88.0)
    fragment_center_step_deg: float = 18.0
    max_fragment_adjusts: int = 2

    # 阶段 3 连续视觉伺服 & 阶段 4 静止双帧终段收口
    stop_depth_m: float = 0.30
    final_advance_m: float = 0.10
    servo_lead_margin_m: float = 0.055
    stop_bearing_deg: float = 7.0
    servo_max_bearing_deg: float = 22.0
    servo_loss_timeout_s: float = 0.65
    safety_stop_depth_m: float = 0.20
    final_advance_safety_depth_m: float = 0.18
    jump_guard_arm_near_m: float = 0.50
    jump_guard_delta_m: float = 0.14
    target_band_min_m: float = 0.23
    target_band_max_m: float = 0.35
    already_docked_min_m: float = 0.16
    too_close_reverse_target_m: float = 0.22
    max_servo_runs: int = 2
    max_reacquires: int = 2
    max_finalize_rounds: int = 8
    max_runtime_s: float = 85.0
    sample_warmup_s: float = 0.35


@dataclass(frozen=True, slots=True)
class CaptureArcPlan:
    mode: str  # DIRECT_ACQUIRE | APPROACH_ARC | NEED_NAV2_DETOUR
    arc_xy: tuple[float, float]
    arc_angle_deg: float
    turn_deg: float
    drive_m: float
    min_clearance_m: float
    reason: str


@dataclass(frozen=True, slots=True)
class FinalizeAction:
    kind: str  # DONE | FINAL_ADVANCE | CREEP_AND_DONE | TURN | REVERSE | STEP_FORWARD | RESCAN_SERVO | REACQUIRE
    value: float = 0.0
    reason: str = ""


def segment_point_min_distance_m(
    p0: tuple[float, float],
    p1: tuple[float, float],
    q: tuple[float, float],
) -> float:
    """计算二维线段 p0->p1 到点 q 的最短欧氏距离，用于防斜穿黄篮核心禁区。"""
    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    qx, qy = float(q[0]), float(q[1])
    vx, vy = x1 - x0, y1 - y0
    seg_len2 = vx * vx + vy * vy
    if seg_len2 <= 1.0e-12:
        return math.hypot(qx - x0, qy - y0)
    t = clamp(((qx - x0) * vx + (qy - y0) * vy) / seg_len2, 0.0, 1.0)
    cx, cy = x0 + t * vx, y0 + t * vy
    return math.hypot(qx - cx, qy - cy)


def _candidate_arc_angles_deg(preferred_deg: float, min_deg: float, max_deg: float, step_deg: float = 10.0) -> list[float]:
    pref = clamp(float(preferred_deg), float(min_deg), float(max_deg))
    angles: list[float] = [round(pref, 2)]
    max_span = max(pref - min_deg, max_deg - pref)
    k = 1
    while k * step_deg <= max_span + step_deg:
        for sign in (1.0, -1.0):
            cand = pref + sign * k * step_deg
            if min_deg - 1e-6 <= cand <= max_deg + 1e-6:
                c_round = round(clamp(cand, min_deg, max_deg), 2)
                if all(abs(c_round - prev) >= 1.0 for prev in angles):
                    angles.append(c_round)
        k += 1
    # 始终把正北 90° 与两端点纳入候选兜底
    for anchor in (90.0, min_deg, max_deg):
        a_round = round(clamp(anchor, min_deg, max_deg), 2)
        if all(abs(a_round - prev) >= 1.0 for prev in angles):
            angles.append(a_round)
    return angles


def select_capture_arc_plan(
    robot_pose: tuple[float, float, float],
    occ_map: Any,
    cfg: BasketReturnConfig = BasketReturnConfig(),
) -> CaptureArcPlan:
    """从场地任意位置规划进入黄篮开阔视觉捕获弧的几何方案（纯函数）。

    - 已处于允许扇区 [+25°, +155°] 且距篮心 <= 0.90m：直接进入视觉捕获 (DIRECT_ACQUIRE)；
    - 否则在捕获弧 R=0.80m 上优先选直线净空达标且不擦黄篮核心禁区的最近弧点 (APPROACH_ARC)；
    - 若全弧均被静态障碍阻挡：返回最近合法弧点与 NEED_NAV2_DETOUR 供外层按需拉起 Nav2 绕行。
    """
    rx, ry, ryaw = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
    bx, by = float(cfg.basket_center_xy[0]), float(cfg.basket_center_xy[1])
    dx, dy = rx - bx, ry - by
    dist_center = math.hypot(dx, dy)
    cur_angle_deg = math.degrees(math.atan2(dy, dx)) if dist_center > 1.0e-4 else 90.0
    in_open_sector = float(cfg.arc_min_angle_deg) <= cur_angle_deg <= float(cfg.arc_max_angle_deg)

    if in_open_sector and dist_center <= float(cfg.capture_inner_radius_m):
        face_yaw = math.atan2(by - ry, bx - rx)
        turn_deg = math.degrees(normalize_angle_rad(face_yaw - ryaw))
        return CaptureArcPlan(
            mode="DIRECT_ACQUIRE",
            arc_xy=(round(rx, 3), round(ry, 3)),
            arc_angle_deg=round(cur_angle_deg, 1),
            turn_deg=round(turn_deg, 2),
            drive_m=0.0,
            min_clearance_m=1.0,
            reason=f"已位于开阔扇区({cur_angle_deg:+.1f}°)且距篮心 {dist_center:.2f}m <= {cfg.capture_inner_radius_m:.2f}m，直入视觉捕获",
        )

    candidates = _candidate_arc_angles_deg(cur_angle_deg, cfg.arc_min_angle_deg, cfg.arc_max_angle_deg, step_deg=10.0)
    best_direct: CaptureArcPlan | None = None
    best_detour: CaptureArcPlan | None = None
    best_detour_dist = float("inf")

    for ang_deg in candidates:
        rad = math.radians(ang_deg)
        ax = bx + float(cfg.capture_radius_m) * math.cos(rad)
        ay = by + float(cfg.capture_radius_m) * math.sin(rad)
        point_clr = float(occ_map.clearance_at(ax, ay)) if occ_map is not None else 1.0
        if point_clr < float(cfg.min_map_clearance_m):
            continue
        drive_m = math.hypot(ax - rx, ay - ry)
        aim_yaw = math.atan2(ay - ry, ax - rx) if drive_m > 0.05 else math.atan2(by - ry, bx - rx)
        turn_deg = math.degrees(normalize_angle_rad(aim_yaw - ryaw))

        if drive_m < best_detour_dist:
            best_detour_dist = drive_m
            best_detour = CaptureArcPlan(
                mode="NEED_NAV2_DETOUR",
                arc_xy=(round(ax, 3), round(ay, 3)),
                arc_angle_deg=round(ang_deg, 1),
                turn_deg=round(turn_deg, 2),
                drive_m=round(drive_m, 3),
                min_clearance_m=round(point_clr, 3),
                reason=f"直达捕获弧存在静态障碍或超距，交由 Nav2 绕行至合法弧点 ({ax:.2f},{ay:.2f})",
            )

        if drive_m > float(cfg.max_direct_drive_m):
            continue
        # 防斜向直行擦撞黄篮本体（尤其当起点贴近南侧死角需绕到弧端时）
        seg_basket_d = segment_point_min_distance_m((rx, ry), (ax, ay), (bx, by))
        if seg_basket_d < float(cfg.basket_core_keepout_m):
            continue
        if occ_map is not None:
            clear_ok, min_clr = check_straight_line_clearance(
                occ_map, (rx, ry), (ax, ay), min_clearance_m=cfg.min_map_clearance_m
            )
        else:
            clear_ok, min_clr = True, 1.0
        if not clear_ok:
            continue

        cand_plan = CaptureArcPlan(
            mode="APPROACH_ARC",
            arc_xy=(round(ax, 3), round(ay, 3)),
            arc_angle_deg=round(ang_deg, 1),
            turn_deg=round(turn_deg, 2),
            drive_m=round(drive_m, 3),
            min_clearance_m=round(min_clr, 3),
            reason=f"直通捕获弧({ang_deg:+.1f}°, R={cfg.capture_radius_m:.2f}m)，直行 {drive_m:.2f}m (最小净空 {min_clr:.2f}m)",
        )
        if best_direct is None or cand_plan.drive_m < best_direct.drive_m - 0.05:
            best_direct = cand_plan
            # 若首选投影方向本身就可直达，无需舍近求远
            if abs(ang_deg - clamp(cur_angle_deg, cfg.arc_min_angle_deg, cfg.arc_max_angle_deg)) <= 1.5:
                break

    if best_direct is not None:
        return best_direct
    if best_detour is not None:
        return best_detour
    # 极端兜底：静态地图缺失或全部被涂黑时回退正北弧点交给 Nav2 处理
    fallback_xy = (round(bx, 3), round(by + float(cfg.capture_radius_m), 3))
    return CaptureArcPlan(
        mode="NEED_NAV2_DETOUR",
        arc_xy=fallback_xy,
        arc_angle_deg=90.0,
        turn_deg=0.0,
        drive_m=round(math.hypot(fallback_xy[0] - rx, fallback_xy[1] - ry), 3),
        min_clearance_m=0.0,
        reason="捕获弧无满足静态净空阈值的直线点，交由 Nav2 全局规划",
    )


def is_valid_basket_for_handoff(
    robot_map_pose: tuple[float, float, float] | None,
    meas: TargetMeasurement | None,
    cfg: BasketReturnConfig = BasketReturnConfig(),
) -> tuple[bool, str]:
    """直行阶段无缝切入连续视觉伺服的四重真篮校验（彻底杜绝地面 yellow_cube 误触发）。"""
    if meas is None:
        return False, "无视觉观测"
    if meas.is_fragment:
        return False, "仅单侧贴边碎片"
    if not (0.18 <= float(meas.near_depth_m) <= float(cfg.visual_handoff_max_depth_m)):
        return False, f"近沿深度 {meas.near_depth_m:.2f}m 超出交接区"
    if abs(float(meas.bearing_deg)) > float(cfg.visual_handoff_max_bearing_deg):
        return False, f"视觉偏角 {meas.bearing_deg:+.1f}° 过大"
    if robot_map_pose is None:
        return False, "缺少 map 位姿交叉验证"

    rx, ry, ryaw = float(robot_map_pose[0]), float(robot_map_pose[1]), float(robot_map_pose[2])
    bx, by = float(cfg.basket_center_xy[0]), float(cfg.basket_center_xy[1])
    dist_map = math.hypot(bx - rx, by - ry)
    if dist_map > float(cfg.visual_handoff_max_map_dist_m):
        return False, f"距篮心 {dist_map:.2f}m > {cfg.visual_handoff_max_map_dist_m:.2f}m（防误识场内黄色物体）"

    yaw_to_basket = math.atan2(by - ry, bx - rx)
    yaw_err_deg = abs(math.degrees(normalize_angle_rad(yaw_to_basket - ryaw)))
    if yaw_err_deg > float(cfg.visual_handoff_max_yaw_err_deg):
        return False, f"车头与地图篮心夹角 {yaw_err_deg:.1f}° > {cfg.visual_handoff_max_yaw_err_deg:.1f}°"

    try:
        proj_x, proj_y = project_basket_center_from_rgbd(
            robot_map_pose,
            float(meas.near_depth_m),
            float(meas.bearing_deg),
            camera_offset_x_m=float(cfg.camera_forward_offset_m),
            basket_half_depth_m=0.20,
        )
    except Exception:
        return False, "3D 反投影异常"
    proj_err = math.hypot(proj_x - bx, proj_y - by)
    if proj_err > float(cfg.visual_handoff_max_proj_err_m):
        return False, f"3D 反投影偏离真实篮心 {proj_err:.2f}m > {cfg.visual_handoff_max_proj_err_m:.2f}m"
    return True, f"真篮确认 (near={meas.near_depth_m:.2f}m, brg={meas.bearing_deg:+.1f}°, 投影差={proj_err:.2f}m)"


def evaluate_drive_guard(
    *,
    robot_map_pose: tuple[float, float, float] | None,
    lidar_min_m: float | None,
    roi_min_m: float | None,
    meas: TargetMeasurement | None,
    handoff_streak: int,
    cfg: BasketReturnConfig = BasketReturnConfig(),
) -> tuple[str, str]:
    """阶段 1 几何直行期间实时三保险护栏。

    返回 (action, reason)：'' | 'SAFETY_FINALIZE' | 'VISUAL_HANDOFF' | 'NEED_NAV2_DETOUR'。
    """
    dist_map = 9.9
    yaw_err_deg = 180.0
    if robot_map_pose is not None:
        rx, ry, ryaw = float(robot_map_pose[0]), float(robot_map_pose[1]), float(robot_map_pose[2])
        bx, by = float(cfg.basket_center_xy[0]), float(cfg.basket_center_xy[1])
        dist_map = math.hypot(bx - rx, by - ry)
        yaw_err_deg = abs(math.degrees(normalize_angle_rad(math.atan2(by - ry, bx - rx) - ryaw)))

    if meas is not None and not meas.is_fragment:
        valid_basket, valid_why = is_valid_basket_for_handoff(robot_map_pose, meas, cfg)
        if valid_basket and float(meas.safety_depth_m) <= float(cfg.drive_basket_safety_stop_m):
            return "SAFETY_FINALIZE", f"直行中已贴近真黄篮安全底线 ({meas.safety_depth_m:.2f}m)，立即刹停收口"
        if valid_basket and int(handoff_streak) >= int(cfg.visual_handoff_consecutive_frames):
            return "VISUAL_HANDOFF", f"连续 {handoff_streak} 帧{valid_why}，无缝切入连续视觉伺服"

    near_basket_facing = (dist_map <= 1.25) and (yaw_err_deg <= 42.0)
    if roi_min_m is not None and float(roi_min_m) <= float(cfg.drive_roi_stop_depth_m):
        if near_basket_facing:
            return "VISUAL_HANDOFF", f"近篮区离地前障 {roi_min_m:.2f}m <= {cfg.drive_roi_stop_depth_m:.2f}m，提前停稳转视觉捕获"
        return "NEED_NAV2_DETOUR", f"直行中途检测到离地前障 {roi_min_m:.2f}m（非黄篮区），停稳交 Nav2 绕障"

    if lidar_min_m is not None and float(lidar_min_m) <= float(cfg.drive_lidar_stop_m):
        if near_basket_facing:
            return "VISUAL_HANDOFF", f"近篮区激光前距 {lidar_min_m:.2f}m <= {cfg.drive_lidar_stop_m:.2f}m，提前停稳转视觉捕获"
        return "NEED_NAV2_DETOUR", f"直行中途激光检测到未知前障 {lidar_min_m:.2f}m，停稳交 Nav2 绕障"

    return "", ""


def plan_stationary_finalize_action(
    meas: TargetMeasurement | None,
    cfg: BasketReturnConfig = BasketReturnConfig(),
    *,
    prev_near_m: float | None = None,
    prev_fwd_m: float = 0.0,
    reverse_used: bool = False,
    servo_runs_used: int = 0,
    servo_jump_stopped: bool = False,
) -> FinalizeAction:
    """阶段 4 静止新鲜帧验收与终段收口决策（纯函数，全工况穷尽无空隙）。"""
    if meas is None:
        if servo_jump_stopped and not reverse_used:
            return FinalizeAction("REVERSE", 0.08, "跳深刹停后近距盲区未检出，轻退 0.08m 复核")
        return FinalizeAction("REACQUIRE", 0.0, "静止新鲜帧未见黄篮，切回有界视觉捕获")

    # 1) 优先过近壁掉深跳测远壁分级护栏（防镂空黄篮穿透误推）
    guard_kind, creep_m = evaluate_dock_near_drop_guard(
        prev_near_m, prev_fwd_m, meas.near_depth_m, meas.bearing_deg
    )
    if guard_kind == "STOP_CONVERGED":
        return FinalizeAction(
            "DONE",
            0.0,
            f"近壁掉深护栏命中 (prev={prev_near_m:.3f}m, fwd={prev_fwd_m:.3f}m, cur={meas.near_depth_m:.3f}m)，已到位防撞篮",
        )
    if guard_kind == "CREEP_AND_CONVERGE":
        return FinalizeAction(
            "CREEP_AND_DONE",
            creep_m,
            f"中近距掉深护栏命中，限幅微补 +{creep_m:.3f}m 后直接停靠",
        )

    # 2) 单侧贴边碎片 -> 朝碎片方向微转居中
    if meas.is_fragment:
        turn_deg = -float(cfg.fragment_center_step_deg) if float(meas.bearing_deg) > 0.0 else float(cfg.fragment_center_step_deg)
        return FinalizeAction("TURN", turn_deg, f"静止帧为单侧贴边碎片 (brg={meas.bearing_deg:+.1f}°)，微转 {turn_deg:+.1f}° 居中")

    near_d = float(meas.near_depth_m)
    safe_d = float(meas.safety_depth_m)
    brg = float(meas.bearing_deg)

    # 3) 过近 (<0.16m) -> 若尚未微退则轻退至 0.22m，避免压歪黄篮
    if min(near_d, safe_d) < float(cfg.already_docked_min_m):
        if not reverse_used:
            rev_m = clamp(float(cfg.too_close_reverse_target_m) - min(near_d, safe_d), 0.05, 0.12)
            return FinalizeAction("REVERSE", round(rev_m, 4), f"实测近沿 {min(near_d, safe_d):.3f}m 过近，温和后退 {rev_m:.3f}m")
        return FinalizeAction("DONE", 0.0, f"近沿 {min(near_d, safe_d):.3f}m 已贴近篮沿且已复核，不再盲推")

    # 4) 偏角超差 (>7°) -> 先原地对齐（距离极近放宽至 9° 避免近距扭摆擦篮）
    bearing_tol = float(cfg.stop_bearing_deg) if near_d >= float(cfg.target_band_min_m) else max(float(cfg.stop_bearing_deg), 9.0)
    if abs(brg) > bearing_tol:
        turn_deg = clamp(-brg, -35.0, 35.0)
        return FinalizeAction("TURN", round(turn_deg, 2), f"静止偏角 {brg:+.1f}° > {bearing_tol:.1f}°，原地微转 {turn_deg:+.1f}° 对正")

    # 5) 已经落入最终投篮近沿带 [0.16, 0.23)（或刚微退恢复至 <=0.26m）且角度合格 -> 直接验收成功，绝不再往前推！
    docked_upper = 0.26 if reverse_used else float(cfg.target_band_min_m)
    if near_d < docked_upper:
        return FinalizeAction("DONE", 0.0, f"静止复核已达最终投篮带 (near={near_d:.3f}m, brg={brg:+.1f}°)，免盲推直接验收")

    # 6) 落在标准靶心带 [0.23, 0.35] 且角度 <= 7° -> 执行唯一一次终段精确微补
    if near_d <= float(cfg.target_band_max_m):
        final_step = compute_final_blind_advance_m(
            near_d,
            float(cfg.stop_depth_m),
            float(cfg.final_advance_m),
            lock_rebound_comp_m=0.0,
        )
        final_step = min(0.14, max(0.0, float(final_step)))
        if final_step <= 0.008:
            return FinalizeAction("DONE", 0.0, f"静止复核到位 (near={near_d:.3f}m, brg={brg:+.1f}°)")
        return FinalizeAction(
            "FINAL_ADVANCE",
            round(final_step, 4),
            f"静止复核进入靶心带 (near={near_d:.3f}m, brg={brg:+.1f}°)，执行唯一终段微补 +{final_step:.3f}m",
        )

    # 7) 偏远 (>0.35m)：>0.42m 且尚有伺服配额则走 20Hz 连续视觉伺服，否则短步闭环前移至 0.30m
    if near_d > 0.42 and int(servo_runs_used) < int(cfg.max_servo_runs):
        return FinalizeAction("RESCAN_SERVO", near_d, f"静止复核仍偏远 (near={near_d:.3f}m > 0.42m)，切入连续视觉伺服逼近")
    step_m = clamp(near_d - float(cfg.stop_depth_m), 0.04, 0.28)
    return FinalizeAction("STEP_FORWARD", round(step_m, 4), f"静止复核差一小段 (near={near_d:.3f}m)，短步精确补进 +{step_m:.3f}m")


class BasketRgbdStream:
    """全程复用的单路 20Hz 前视 RGB-D 后台流（同步产出黄篮观测与剔平地砖离地障碍深度）。"""

    def __init__(
        self,
        cam_source: Any,
        detector: Any,
        dashboard: Any,
        cfg: BasketReturnConfig,
    ) -> None:
        self._cam = cam_source
        self._detector = detector
        self._dashboard = dashboard
        self._cfg = cfg
        self._mount = CameraMount(
            forward_offset_m=cfg.camera_forward_offset_m,
            lateral_offset_m=cfg.camera_lateral_offset_m,
            height_m=cfg.camera_height_m,
            pitch_down_deg=cfg.camera_pitch_down_deg,
        )
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self._thread: threading.Thread | None = None
        self.seq = 0
        self.last_ts = 0.0
        self.last_meas: TargetMeasurement | None = None
        self.last_roi_min_m: float | None = None
        self.error: str | None = None

    def start(self) -> None:
        self._cam.start()
        self._thread = threading.Thread(target=self._loop, name="basket_return_rgbd", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self.stopping.is_set():
            try:
                frame = self._cam.read()
            except Exception as exc:
                if self.stopping.is_set():
                    break
                with self.lock:
                    self.error = f"{type(exc).__name__}: {exc}"
                time.sleep(0.05)
                continue
            rx_ts = time.monotonic()
            try:
                roi_d = compute_front_roi_min_depth_m(
                    frame.aligned_depth_m,
                    intrinsics=frame.intrinsics,
                    camera_mount=self._mount,
                    min_obstacle_height_m=self._cfg.min_obstacle_height_m,
                )
                obs = self._detector.detect(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
            except Exception as exc:
                with self.lock:
                    self.error = f"detect {type(exc).__name__}: {exc}"
                time.sleep(0.03)
                continue
            try:
                self._dashboard.publish({
                    "kind": "basket",
                    "width": int(frame.color_bgr.shape[1]),
                    "height": int(frame.color_bgr.shape[0]),
                    "state": "rl_dock",
                    "detections": ([{
                        "class_name": "yellow_basket",
                        "bbox_xyxy": list(obs.bbox_xyxy),
                        "confidence": float(obs.confidence),
                        "distance_m": float(obs.near_depth_m),
                        "bearing_deg": float(obs.bearing_deg),
                        "accepted": not bool(getattr(obs, "narrow_side_fragment", False)),
                    }] if obs else []),
                })
            except Exception:
                pass
            meas = basket_observation_to_measurement(obs) if obs is not None else None
            with self.lock:
                self.seq += 1
                self.last_ts = rx_ts
                self.last_meas = meas
                self.last_roi_min_m = roi_d
                self.error = None

    def latest(self, max_age_s: float = 0.85) -> tuple[int, TargetMeasurement | None, float | None]:
        now = time.monotonic()
        with self.lock:
            seq = self.seq
            fresh = (self.last_ts > 0.0) and ((now - self.last_ts) <= float(max_age_s))
            meas = self.last_meas if fresh else None
            roi_d = self.last_roi_min_m if fresh else None
        return seq, meas, roi_d

    def wait_warmup(self, timeout_s: float = 1.5) -> bool:
        deadline = time.monotonic() + max(0.2, float(timeout_s))
        while time.monotonic() < deadline and not self.stopping.is_set():
            with self.lock:
                if self.seq > 0:
                    return True
            time.sleep(0.02)
        return False

    def collect_fresh_samples(
        self,
        count: int = 2,
        *,
        warmup_s: float | None = None,
        timeout_s: float = 2.6,
    ) -> list[TargetMeasurement]:
        w = self._cfg.sample_warmup_s if warmup_s is None else float(warmup_s)
        after_ts = time.monotonic() + max(0.0, w)
        samples: list[TargetMeasurement] = []
        seen_frames = 0
        last_seq = -1
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline and not self.stopping.is_set():
            with self.lock:
                seq = self.seq
                ts = self.last_ts
                meas = self.last_meas
            if seq != last_seq and ts > after_ts:
                last_seq = seq
                seen_frames += 1
                if meas is not None:
                    samples.append(meas)
                if len(samples) >= count or (seen_frames >= count + 6 and not samples):
                    break
            time.sleep(0.02)
        return samples

    def stop(self) -> None:
        self.stopping.set()
        try:
            self._cam.stop()
        except Exception:
            pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def _extract_actual_m(msg: str, fallback: float) -> float:
    m = re.search(r"actual=([0-9.]+)", str(msg))
    return float(m.group(1)) if m else float(fallback)


class BasketReturnController:
    """统一四阶段返篮状态机（单相机流、全护栏、可离线闭环仿真）。"""

    def __init__(
        self,
        node: Any,
        cfg: BasketReturnConfig,
        *,
        occ_map: Any = None,
        cam_source: Any = None,
        basket_detector: Any = None,
        dashboard_pub: Any = None,
        host: str = "192.168.123.117",
        port: int = 5601,
        cam_timeout_s: float = 2.0,
    ) -> None:
        self.node = node
        self.cfg = cfg
        self.occ_map = occ_map
        if basket_detector is None:
            from basket_rgbd_detector import YellowBasketDetector

            detector = YellowBasketDetector()
        else:
            detector = basket_detector
        if dashboard_pub is None:
            from dashboard_telemetry import DashboardPublisher

            dashboard = DashboardPublisher()
        else:
            dashboard = dashboard_pub
        if cam_source is None:
            from network_rgbd_source import TcpRgbdSource

            cam = TcpRgbdSource(
                host=str(host),
                port=int(port),
                timeout_s=float(cam_timeout_s),
                allow_relay=True,
            )
        else:
            cam = cam_source
        self.stream = BasketRgbdStream(cam, detector, dashboard, cfg)
        self._started_ts = 0.0
        self._servo_runs = 0
        self._reacquires = 0
        self._nudge_attempts = 0
        self._reverse_used = False
        self._servo_jump_stopped = False
        self._prev_near_m: float | None = None
        self._prev_fwd_m: float = 0.0
        self.phase_history: list[str] = []

    def _node_ok(self) -> bool:
        fn = getattr(self.node, "is_ok", None)
        return bool(fn()) if callable(fn) else True

    def _node_spin(self, timeout_sec: float = 0.04) -> None:
        fn = getattr(self.node, "spin_once", None)
        if callable(fn):
            fn(timeout_sec=timeout_sec)
        else:
            time.sleep(min(0.02, max(0.0, float(timeout_sec))))

    def _runtime_exceeded(self) -> bool:
        return (time.monotonic() - self._started_ts) > float(self.cfg.max_runtime_s)

    def _measure_forward_from(self, p0: tuple[float, float, float] | None) -> float:
        if p0 is None:
            return 0.0
        p1 = self.node.lookup_xyyaw("odom")
        if p1 is None:
            return 0.0
        return max(0.0, float(compute_projected_forward_m((p0[0], p0[1]), (p1[0], p1[1]), p0[2])))

    def _live_safety_abort(self, threshold_m: float) -> str:
        _, m_live, _ = self.stream.latest(max_age_s=0.8)
        if m_live is not None and float(m_live.safety_depth_m) <= float(threshold_m):
            return f"live_safety_depth={m_live.safety_depth_m:.3f}m<={threshold_m:.2f}m"
        return ""

    def _turn_toward_point(self, target_xy: tuple[float, float], tol_deg: float = 8.0, label: str = "对准") -> tuple[bool, int]:
        for turn_round in range(1, 3):
            if self._runtime_exceeded():
                return False, 5
            cur_p = self.node.wait_xyyaw("map", timeout_s=3.0)
            if cur_p is None:
                return False, 20
            dx = float(target_xy[0]) - cur_p[0]
            dy = float(target_xy[1]) - cur_p[1]
            if math.hypot(dx, dy) < 0.08:
                return True, 0
            err_deg = math.degrees(normalize_angle_rad(math.atan2(dy, dx) - cur_p[2]))
            if abs(err_deg) <= float(tol_deg):
                return True, 0
            ok_t, msg_t = self.node.execute_turn_deg(clamp(err_deg, -135.0, 135.0))
            print(f"[返篮-{label} {turn_round}] 偏角={err_deg:+.1f}° -> {msg_t}", flush=True)
            if not ok_t:
                return False, 4
        return True, 0

    def _phase_approach_arc(self) -> tuple[str, int]:
        """阶段 1：几何牵引进入视觉黄金捕获弧 R=0.80m，途中看到真黄篮即无缝提前切入连续伺服。"""
        self.phase_history.append("APPROACH_ARC")
        pose = self.node.wait_xyyaw("map", timeout_s=5.0)
        if pose is None:
            print("[返篮-阶段1] map->base 定位不可用，回退 Nav2 (code=20)", flush=True)
            return "EXIT", 20

        plan = select_capture_arc_plan(pose, self.occ_map, self.cfg)
        print(
            f"[返篮-阶段1 几何规划] 位姿=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):+.1f}°) "
            f"黄篮=({self.cfg.basket_center_xy[0]:.2f},{self.cfg.basket_center_xy[1]:.2f}) -> "
            f"{plan.mode} 捕获弧=({plan.arc_xy[0]:.2f},{plan.arc_xy[1]:.2f},{plan.arc_angle_deg:+.1f}°) "
            f"转向={plan.turn_deg:+.1f}° 直行={plan.drive_m:.2f}m ({plan.reason})",
            flush=True,
        )
        if plan.mode == "NEED_NAV2_DETOUR":
            return "EXIT", 20
        if plan.mode == "DIRECT_ACQUIRE":
            return "ACQUIRE_VISUAL", 0

        if plan.drive_m > float(self.cfg.min_drive_exec_m):
            ok_t, rc_t = self._turn_toward_point(plan.arc_xy, tol_deg=8.0, label="朝捕获弧转向")
            if not ok_t:
                return "EXIT", rc_t

            abort_action = [""]
            abort_reason = [""]
            last_checked_seq = [-1]
            handoff_streak = [0]

            def _drive_guard_cb() -> str:
                seq, m_cur, roi_d = self.stream.latest(max_age_s=0.85)
                cur_p = self.node.lookup_xyyaw("map")
                lidar_d = self.node.front_lidar_min_m(max_age_s=0.8)
                if seq != last_checked_seq[0]:
                    last_checked_seq[0] = seq
                    valid_b, _ = is_valid_basket_for_handoff(cur_p, m_cur, self.cfg)
                    handoff_streak[0] = (handoff_streak[0] + 1) if valid_b else 0
                act, why = evaluate_drive_guard(
                    robot_map_pose=cur_p,
                    lidar_min_m=lidar_d,
                    roi_min_m=roi_d,
                    meas=m_cur,
                    handoff_streak=handoff_streak[0],
                    cfg=self.cfg,
                )
                if act:
                    abort_action[0] = act
                    abort_reason[0] = why
                    return why
                return ""

            ok_f, msg_f = self.node.execute_forward_m(
                float(plan.drive_m),
                timeout_s=max(15.0, float(plan.drive_m) / 0.14 + 6.0),
                abort_fn=_drive_guard_cb,
            )
            print(f"[返篮-阶段1 直行] ok={ok_f} ({msg_f})", flush=True)
            if not ok_f:
                return "EXIT", 4
            if abort_action[0] == "NEED_NAV2_DETOUR":
                print(f"[返篮-阶段1 避障切出] {abort_reason[0]} (code=20)", flush=True)
                return "EXIT", 20
            if abort_action[0] == "SAFETY_FINALIZE":
                print(f"[返篮-阶段1 安全刹停] {abort_reason[0]}", flush=True)
                return "STATIONARY_FINALIZE", 0
            if abort_action[0] == "VISUAL_HANDOFF":
                print(f"[返篮-阶段1 视觉接管] {abort_reason[0]}", flush=True)
                _, m_now, _ = self.stream.latest(max_age_s=0.8)
                if m_now is not None and not m_now.is_fragment and abs(m_now.bearing_deg) <= self.cfg.servo_max_bearing_deg:
                    if m_now.near_depth_m <= float(self.cfg.stop_depth_m) + 0.08:
                        return "STATIONARY_FINALIZE", 0
                    return "VISUAL_SERVO", 0

        return "ACQUIRE_VISUAL", 0

    def _phase_acquire_visual(self) -> tuple[str, int, TargetMeasurement | None]:
        """阶段 2：有界视觉捕获（地图初对准 + 盲区防撞拉近 + 有界窄扇扫，绝不原地死转 12 圈）。"""
        self.phase_history.append("ACQUIRE_VISUAL")
        # 1) 地图初对准：若车头未朝向篮心，先原地精准转正
        pose = self.node.wait_xyyaw("map", timeout_s=3.0)
        if pose is not None:
            tgt_yaw = compute_target_yaw_to_basket((pose[0], pose[1]), self.cfg.basket_center_xy)
            err_deg = math.degrees(normalize_angle_rad(tgt_yaw - pose[2]))
            if abs(err_deg) > 10.0:
                ok_t, rc_t = self._turn_toward_point(self.cfg.basket_center_xy, tol_deg=10.0, label="朝篮心对准")
                if not ok_t:
                    return "EXIT", (4 if rc_t == 20 else rc_t), None

        fragment_adjusts = 0
        scan_idx = 0

        while not self._runtime_exceeded() and self._node_ok():
            samples = self.stream.collect_fresh_samples(count=2, timeout_s=2.6)
            meas = aggregate_static_measurements(samples)

            if meas is not None and not meas.is_fragment:
                print(
                    f"[返篮-阶段2 捕获成功] 完整黄篮 near={meas.near_depth_m:.3f}m "
                    f"safety={meas.safety_depth_m:.3f}m 偏角={meas.bearing_deg:+.1f}°",
                    flush=True,
                )
                if meas.near_depth_m <= float(self.cfg.stop_depth_m) + 0.08:
                    return "STATIONARY_FINALIZE", 0, meas
                return "VISUAL_SERVO", 0, meas

            if meas is not None and meas.is_fragment and fragment_adjusts < int(self.cfg.max_fragment_adjusts):
                fragment_adjusts += 1
                step_deg = -float(self.cfg.fragment_center_step_deg) if meas.bearing_deg > 0.0 else float(self.cfg.fragment_center_step_deg)
                print(
                    f"[返篮-阶段2 碎片居中 {fragment_adjusts}/{self.cfg.max_fragment_adjusts}] "
                    f"贴边碎片 偏角={meas.bearing_deg:+.1f}° -> 微转 {step_deg:+.1f}°",
                    flush=True,
                )
                ok_t, msg_t = self.node.execute_turn_deg(step_deg)
                print(f"[返篮-阶段2 转向] ok={ok_t} ({msg_t})", flush=True)
                if not ok_t:
                    return "EXIT", 6, None
                continue

            # 未检出完整黄篮：优先检查是否仍在 40.34° 相机上沿盲区外（dist_map > 0.88m），带防撞主动拉近
            cur_p = self.node.lookup_xyyaw("map")
            if cur_p is not None and self._nudge_attempts < int(self.cfg.blind_nudge_max_attempts):
                dist_map = math.hypot(
                    self.cfg.basket_center_xy[0] - cur_p[0],
                    self.cfg.basket_center_xy[1] - cur_p[1],
                )
                if dist_map > float(self.cfg.blind_nudge_trigger_dist_m):
                    yaw_err = math.degrees(
                        normalize_angle_rad(
                            compute_target_yaw_to_basket((cur_p[0], cur_p[1]), self.cfg.basket_center_xy) - cur_p[2]
                        )
                    )
                    if abs(yaw_err) > 15.0:
                        ok_a, msg_a = self.node.execute_turn_deg(clamp(yaw_err, -90.0, 90.0))
                        print(f"[返篮-阶段2 盲区拉近前对准] {msg_a}", flush=True)
                        if not ok_a:
                            return "EXIT", 6, None
                    lidar_d = self.node.front_lidar_min_m(max_age_s=0.8)
                    _, _, roi_d = self.stream.latest(max_age_s=0.8)
                    lidar_clear = (lidar_d is None) or (float(lidar_d) >= float(self.cfg.blind_nudge_min_lidar_m))
                    roi_clear = (roi_d is None) or (float(roi_d) >= float(self.cfg.blind_nudge_min_roi_m))
                    if lidar_clear and roi_clear:
                        self._nudge_attempts += 1
                        step_m = clamp(
                            dist_map - float(self.cfg.blind_nudge_target_dist_m),
                            float(self.cfg.blind_nudge_min_step_m),
                            float(self.cfg.blind_nudge_max_step_m),
                        )
                        print(
                            f"[返篮-阶段2 盲区安全拉近 {self._nudge_attempts}/{self.cfg.blind_nudge_max_attempts}] "
                            f"距篮心 {dist_map:.2f}m > {self.cfg.blind_nudge_trigger_dist_m:.2f}m（相机上沿盲区），前移 +{step_m:.2f}m 拉入视野",
                            flush=True,
                        )

                        def _nudge_abort() -> str:
                            _, m_n, r_n = self.stream.latest(max_age_s=0.8)
                            l_n = self.node.front_lidar_min_m(max_age_s=0.8)
                            if m_n is not None and not m_n.is_fragment:
                                return f"已看到完整黄篮(near={m_n.near_depth_m:.2f}m)"
                            if m_n is not None and float(m_n.safety_depth_m) <= float(self.cfg.drive_basket_safety_stop_m):
                                return f"安全深度={m_n.safety_depth_m:.2f}m"
                            if r_n is not None and float(r_n) <= 0.38:
                                return f"离地近障={r_n:.2f}m"
                            if l_n is not None and float(l_n) <= 0.42:
                                return f"激光近障={l_n:.2f}m"
                            return ""

                        ok_n, msg_n = self.node.execute_forward_m(step_m, timeout_s=10.0, abort_fn=_nudge_abort)
                        print(f"[返篮-阶段2 拉近结果] ok={ok_n} ({msg_n})", flush=True)
                        if not ok_n:
                            return "EXIT", 6, None
                        scan_idx = 0
                        continue
                    print(
                        f"[返篮-阶段2 放弃拉近] 前方已有近距实体 (lidar={lidar_d}, roi={roi_d})，改走窄扇扫",
                        flush=True,
                    )

            # 距离已在视野内或不宜前移 -> 执行有界窄扇扫 (+22°, -44°, +66°)
            if scan_idx < len(self.cfg.narrow_scan_steps_deg):
                delta_deg = float(self.cfg.narrow_scan_steps_deg[scan_idx])
                scan_idx += 1
                print(
                    f"[返篮-阶段2 有界窄扇扫 {scan_idx}/{len(self.cfg.narrow_scan_steps_deg)}] "
                    f"未见黄篮，转 {delta_deg:+.1f}° 搜寻",
                    flush=True,
                )
                ok_s, msg_s = self.node.execute_turn_deg(delta_deg)
                print(f"[返篮-阶段2 扇扫结果] ok={ok_s} ({msg_s})", flush=True)
                if not ok_s:
                    return "EXIT", 6, None
                continue

            print(
                f"RL RETURN ERROR: 已完成盲区拉近({self._nudge_attempts}次)与有界窄扇扫({scan_idx}步)仍未检出黄篮，"
                f"当前 map 位姿={cur_p}，请核查定位或黄篮位置。",
                file=sys.stderr,
                flush=True,
            )
            return "EXIT", 7, None

        return "EXIT", 5, None

    def _phase_visual_servo(self, initial_meas: TargetMeasurement | None) -> tuple[str, int]:
        """阶段 3：20Hz 连续视觉伺服平滑逼近，预留刹停惯性余量并内嵌四重物理护栏。"""
        self.phase_history.append("VISUAL_SERVO")
        self._servo_runs += 1
        meas0 = initial_meas
        if meas0 is None:
            _, meas0, _ = self.stream.latest(max_age_s=0.8)
        if meas0 is None or meas0.is_fragment:
            return "ACQUIRE_VISUAL", 0

        # 若初始偏角偏大，先一次原地对正，确保连续伺服从正对状态顺滑开跑
        if abs(float(meas0.bearing_deg)) > float(self.cfg.servo_max_bearing_deg):
            turn_deg = clamp(-float(meas0.bearing_deg), -40.0, 40.0)
            print(f"[返篮-阶段3 伺服前对正] 偏角={meas0.bearing_deg:+.1f}° -> 先原地转 {turn_deg:+.1f}°", flush=True)
            ok_t, msg_t = self.node.execute_turn_deg(turn_deg)
            if not ok_t:
                return "EXIT", 6
            samples = self.stream.collect_fresh_samples(count=2, timeout_s=2.2)
            meas0 = aggregate_static_measurements(samples)
            if meas0 is None or meas0.is_fragment:
                return "ACQUIRE_VISUAL", 0

        print(
            f"[返篮-阶段3 连续视觉伺服 #{self._servo_runs}] 启动平滑逼近 "
            f"(初始 near={meas0.near_depth_m:.3f}m, 偏角={meas0.bearing_deg:+.1f}°)",
            flush=True,
        )
        p0 = self.node.lookup_xyyaw("odom")
        min_seen_near = float(meas0.near_depth_m)
        last_good = meas0
        last_seen_t = time.monotonic()
        last_log_t = 0.0
        self._servo_jump_stopped = False
        max_travel_m = max(0.25, float(meas0.near_depth_m) - float(self.cfg.stop_depth_m) + 0.12)
        servo_deadline = time.monotonic() + min(22.0, max(8.0, float(meas0.near_depth_m) / 0.10 + 5.0))

        while time.monotonic() < servo_deadline and not self._runtime_exceeded() and self._node_ok():
            if not self.node._check_rl_active_or_abort():
                return "EXIT", 6
            _, m_cur, _ = self.stream.latest(max_age_s=0.7)
            now_m = time.monotonic()
            if m_cur is not None and not m_cur.is_fragment:
                last_seen_t = now_m
                # 护栏 1：近壁镂空防跳深（逼近 <=0.50m 后深度突然反向跳大 >=0.14m，立即刹停防撞篮）
                if min_seen_near <= float(self.cfg.jump_guard_arm_near_m) and float(m_cur.near_depth_m) >= (
                    min_seen_near + float(self.cfg.jump_guard_delta_m)
                ):
                    self.node.publish_vel(0.0, 0.0, 0.0)
                    self.node.stop_and_settle()
                    self._servo_jump_stopped = True
                    self._prev_near_m = float(meas0.near_depth_m)
                    self._prev_fwd_m = max(self._measure_forward_from(p0), max(0.0, float(meas0.near_depth_m) - min_seen_near))
                    print(
                        f"[返篮-阶段3 防跳深护栏] 最小近沿={min_seen_near:.3f}m 突跳至 {m_cur.near_depth_m:.3f}m -> 立即刹停进静止验收",
                        flush=True,
                    )
                    return "STATIONARY_FINALIZE", 0

                if float(m_cur.near_depth_m) < min_seen_near:
                    min_seen_near = float(m_cur.near_depth_m)
                last_good = m_cur

                st_cmd, vx, wz, why = compute_continuous_basket_servo_cmd(
                    m_cur.near_depth_m,
                    m_cur.safety_depth_m,
                    m_cur.bearing_deg,
                    stop_depth_m=float(self.cfg.stop_depth_m),
                    lead_margin_m=float(self.cfg.servo_lead_margin_m),
                    target_bearing_deg=max(float(self.cfg.stop_bearing_deg), 8.5),
                )
                if st_cmd in ("REACHED", "SAFETY_STOP", "NEED_TURN"):
                    self.node.publish_vel(0.0, 0.0, 0.0)
                    self.node.stop_and_settle()
                    self._prev_near_m = float(meas0.near_depth_m)
                    self._prev_fwd_m = max(self._measure_forward_from(p0), max(0.0, float(meas0.near_depth_m) - float(m_cur.near_depth_m)))
                    print(f"[返篮-阶段3 伺服停稳] ({st_cmd}) {why}", flush=True)
                    return "STATIONARY_FINALIZE", 0

                self.node.publish_vel(vx, 0.0, wz)
                if (now_m - last_log_t) >= 0.8:
                    last_log_t = now_m
                    print(
                        f"[返篮-阶段3 伺服中] near={m_cur.near_depth_m:.3f}m 偏角={m_cur.bearing_deg:+.1f}° "
                        f"速度=(vx={vx:.2f}m/s, wz={wz:+.2f}rad/s)",
                        flush=True,
                    )
            else:
                self.node.publish_vel(0.0, 0.0, 0.0)
                if (now_m - last_seen_t) > float(self.cfg.servo_loss_timeout_s):
                    self.node.stop_and_settle()
                    self._prev_near_m = float(meas0.near_depth_m)
                    self._prev_fwd_m = self._measure_forward_from(p0)
                    print(
                        f"[返篮-阶段3 目标暂失] 连续 {self.cfg.servo_loss_timeout_s:.2f}s 未见完整黄篮，停稳复核",
                        flush=True,
                    )
                    if min_seen_near <= 0.36:
                        return "STATIONARY_FINALIZE", 0
                    if self._reacquires < int(self.cfg.max_reacquires):
                        self._reacquires += 1
                        return "ACQUIRE_VISUAL", 0
                    return "STATIONARY_FINALIZE", 0

            # 护栏 4：里程计位移硬封顶（就算视觉卡死也绝不可能撞穿黄篮）
            prog_m = self._measure_forward_from(p0)
            if prog_m >= max_travel_m:
                self.node.publish_vel(0.0, 0.0, 0.0)
                self.node.stop_and_settle()
                self._prev_near_m = float(meas0.near_depth_m)
                self._prev_fwd_m = prog_m
                print(f"[返篮-阶段3 位移封顶] 已达安全前移上限 {prog_m:.2f}m，停稳交静止验收", flush=True)
                return "STATIONARY_FINALIZE", 0

            self._node_spin(timeout_sec=0.04)

        self.node.publish_vel(0.0, 0.0, 0.0)
        self.node.stop_and_settle()
        self._prev_near_m = float(meas0.near_depth_m)
        self._prev_fwd_m = max(self._measure_forward_from(p0), max(0.0, float(meas0.near_depth_m) - float(last_good.near_depth_m)))
        return "STATIONARY_FINALIZE", 0

    def _phase_stationary_finalize(self) -> tuple[str, int, TargetMeasurement | None]:
        """阶段 4：静止双帧验收 + 微调 + 唯一一次终段精确微补。"""
        self.phase_history.append("STATIONARY_FINALIZE")
        for round_idx in range(1, int(self.cfg.max_finalize_rounds) + 1):
            if self._runtime_exceeded():
                print("RL RETURN ERROR: 静止终段验收超时", file=sys.stderr, flush=True)
                return "EXIT", 5, None
            if not self._node_ok():
                return "EXIT", 6, None

            samples = self.stream.collect_fresh_samples(count=2, timeout_s=2.6)
            meas = aggregate_static_measurements(samples)
            action = plan_stationary_finalize_action(
                meas,
                self.cfg,
                prev_near_m=self._prev_near_m,
                prev_fwd_m=self._prev_fwd_m,
                reverse_used=self._reverse_used,
                servo_runs_used=self._servo_runs,
                servo_jump_stopped=self._servo_jump_stopped,
            )
            print(
                f"[返篮-阶段4 静止验收 {round_idx}/{self.cfg.max_finalize_rounds}] "
                + (
                    f"近沿={meas.near_depth_m:.3f}m 安全={meas.safety_depth_m:.3f}m 偏角={meas.bearing_deg:+.1f}° 贴边={meas.is_fragment}"
                    if meas
                    else "未检出黄篮"
                )
                + f" -> {action.kind}({action.value:+.3f}) ({action.reason})",
                flush=True,
            )

            if action.kind == "DONE":
                print("RL DOCK CONVERGED OK", flush=True)
                return "EXIT", 0, meas

            if action.kind in ("FINAL_ADVANCE", "CREEP_AND_DONE"):
                if action.value > 0.005:
                    print(f"[返篮-阶段4 终段微补] +{action.value:.3f}m", flush=True)
                    ok_f, msg_f = self.node.execute_forward_m(
                        action.value,
                        timeout_s=12.0,
                        abort_fn=lambda: self._live_safety_abort(self.cfg.final_advance_safety_depth_m),
                    )
                    print(f"[返篮-阶段4 终段结果] ok={ok_f} ({msg_f})", flush=True)
                    if not ok_f:
                        return "EXIT", 6, None
                print("RL DOCK CONVERGED OK", flush=True)
                return "EXIT", 0, meas

            if action.kind == "TURN":
                self._prev_near_m = None
                self._prev_fwd_m = 0.0
                self._servo_jump_stopped = False
                ok_t, msg_t = self.node.execute_turn_deg(action.value)
                print(f"[返篮-阶段4 微转] ok={ok_t} ({msg_t})", flush=True)
                if not ok_t:
                    return "EXIT", 6, None
                continue

            if action.kind == "REVERSE":
                self._reverse_used = True
                self._prev_near_m = None
                self._prev_fwd_m = 0.0
                self._servo_jump_stopped = False
                ok_r, msg_r = self.node.execute_reverse_m(action.value)
                print(f"[返篮-阶段4 轻退] ok={ok_r} ({msg_r})", flush=True)
                if not ok_r:
                    return "EXIT", 6, None
                continue

            if action.kind == "STEP_FORWARD":
                assert meas is not None
                prev_n = float(meas.near_depth_m)
                ok_s, msg_s = self.node.execute_forward_m(
                    action.value,
                    timeout_s=12.0,
                    abort_fn=lambda: self._live_safety_abort(self.cfg.final_advance_safety_depth_m),
                )
                print(f"[返篮-阶段4 短步补进] ok={ok_s} ({msg_s})", flush=True)
                if not ok_s:
                    return "EXIT", 6, None
                self._prev_near_m = prev_n
                self._prev_fwd_m = _extract_actual_m(msg_s, action.value)
                self._servo_jump_stopped = False
                continue

            if action.kind == "RESCAN_SERVO":
                return "VISUAL_SERVO", 0, meas

            if action.kind == "REACQUIRE":
                if self._reacquires < int(self.cfg.max_reacquires):
                    self._reacquires += 1
                    self._prev_near_m = None
                    self._prev_fwd_m = 0.0
                    self._servo_jump_stopped = False
                    return "ACQUIRE_VISUAL", 0, None
                print("RL RETURN ERROR: 静止验收连续丢失黄篮且已达重捕上限", file=sys.stderr, flush=True)
                return "EXIT", 7, None

        print("RL RETURN ERROR: 静止验收未能在限定轮次内收敛", file=sys.stderr, flush=True)
        return "EXIT", 7, None

    def run(self, start_phase: str = "auto") -> int:
        """运行完整四阶段返篮状态机。start_phase='auto' 走全流程；'acquire' 用于 Nav2 绕障后直接接管。"""
        self._started_ts = time.monotonic()
        self.stream.start()
        try:
            self.node.stop_and_settle()
            self.stream.wait_warmup(timeout_s=1.5)

            phase = "APPROACH_ARC" if start_phase == "auto" else "ACQUIRE_VISUAL"
            carried_meas: TargetMeasurement | None = None

            while not self._runtime_exceeded() and self._node_ok():
                if phase == "APPROACH_ARC":
                    next_phase, rc = self._phase_approach_arc()
                    if next_phase == "EXIT":
                        return rc
                    phase = next_phase
                    carried_meas = None
                elif phase == "ACQUIRE_VISUAL":
                    next_phase, rc, carried_meas = self._phase_acquire_visual()
                    if next_phase == "EXIT":
                        return rc
                    phase = next_phase
                elif phase == "VISUAL_SERVO":
                    next_phase, rc = self._phase_visual_servo(carried_meas)
                    if next_phase == "EXIT":
                        return rc
                    phase = next_phase
                    carried_meas = None
                elif phase == "STATIONARY_FINALIZE":
                    next_phase, rc, carried_meas = self._phase_stationary_finalize()
                    if next_phase == "EXIT":
                        return rc
                    phase = next_phase
                else:
                    return 6

            print("RL RETURN ERROR: 返篮总运行时间超限", file=sys.stderr, flush=True)
            return 5
        finally:
            try:
                self.node.stop_and_settle(timeout_s=1.0)
            except Exception:
                pass
            self.stream.stop()


def load_return_config_from_yaml(
    config_path: Path,
    *,
    stop_depth_m: float = 0.30,
    final_advance_m: float = 0.10,
    stop_bearing_deg: float = 7.0,
    max_runtime_s: float = 85.0,
) -> BasketReturnConfig:
    zone = load_basket_zone_from_yaml(config_path)
    return BasketReturnConfig(
        basket_center_xy=(float(zone.center_x_m), float(zone.center_y_m)),
        stop_depth_m=float(stop_depth_m),
        final_advance_m=float(final_advance_m),
        stop_bearing_deg=float(stop_bearing_deg),
        max_runtime_s=float(max_runtime_s),
    )


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Go2 (v19 RL) 统一四阶段返篮控制器")
    p.add_argument("--start-phase", choices=("auto", "acquire"), default="auto")
    p.add_argument("--execute", action="store_true")
    p.add_argument("--confirm", default="")
    p.add_argument("--state-file", type=Path, default=DEFAULT_RL_STATE_PATH)
    p.add_argument("--config", type=Path, default=DEFAULT_MISSION_YAML)
    p.add_argument("--map-yaml", type=Path, default=None)
    p.add_argument("--host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.117"))
    p.add_argument("--port", type=int, default=5601)
    p.add_argument("--timeout", type=float, default=2.0)
    p.add_argument("--stop-depth", type=float, default=0.30)
    p.add_argument("--final-advance-m", type=float, default=0.10)
    p.add_argument("--stop-bearing", type=float, default=7.0)
    p.add_argument("--max-runtime", type=float, default=85.0)
    return p.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_return_config_from_yaml(
        args.config,
        stop_depth_m=args.stop_depth,
        final_advance_m=args.final_advance_m,
        stop_bearing_deg=args.stop_bearing,
        max_runtime_s=args.max_runtime,
    )
    if not args.execute:
        print(
            f"BASKET RETURN DRY-RUN: phase={args.start_phase} basket={cfg.basket_center_xy} "
            f"capture_arc=(R={cfg.capture_radius_m:.2f}m, {cfg.arc_min_angle_deg:.0f}..{cfg.arc_max_angle_deg:.0f}deg) "
            f"stop={cfg.stop_depth_m:.2f}m+{cfg.final_advance_m:.2f}m",
            flush=True,
        )
        return 0
    if args.confirm != "AUTONOMOUS_BASKET_DOCK":
        print("Refusing live RL basket return: --confirm AUTONOMOUS_BASKET_DOCK is required.", file=sys.stderr, flush=True)
        return 2

    occ_map = None
    if args.start_phase == "auto":
        from open_trash.spatial_trash_memory import DEFAULT_MAP_YAML, OccupancyMapClearance

        map_yaml = Path(args.map_yaml) if args.map_yaml else DEFAULT_MAP_YAML
        if map_yaml.is_file():
            try:
                occ_map = OccupancyMapClearance(map_yaml)
            except Exception as exc:
                print(f"[返篮] 加载静态净空图失败 ({exc})，将保守回退 Nav2 (code=20)", flush=True)
                return 20
        else:
            print(f"[返篮] 静态地图不存在 ({map_yaml})，回退 Nav2 (code=20)", flush=True)
            return 20

    import rclpy

    rclpy.init()
    node = _create_rl_motion_node(RlServoProfile(), args.state_file)
    try:
        if not node.wait_ready(6.0):
            print("ERROR: RL bridge not RL_ACTIVE or odom->base TF unavailable", file=sys.stderr, flush=True)
            return 3
        ctrl = BasketReturnController(
            node,
            cfg,
            occ_map=occ_map,
            host=str(args.host),
            port=int(args.port),
            cam_timeout_s=float(args.timeout),
        )
        return ctrl.run(start_phase=args.start_phase)
    except KeyboardInterrupt:
        node.stop_and_settle(timeout_s=0.6)
        return 130
    finally:
        for _ in range(8):
            node.publish_vel(0.0, 0.0, 0.0)
            time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
