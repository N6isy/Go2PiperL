#!/usr/bin/env python3
"""RL 运控后端 (v19) 统一短距底盘与视觉精停控制器（仅发 /cmd_vel，零 SportMode 依赖）。

提供 5 种模式，完全对齐原厂接口与退出码约定：
1. back-off    : odom 闭环温和直退（离篮沿/安全脱困）；
2. scan360     : 步进原地偏航 + 静止采样前视开放词汇检测流；
3. approach    : 复用 go2_look_move_object 规划逻辑的地面物体视觉精靠近 + 终段前推；
4. face-basket : 基于 map->base TF 朝向篮心的原地预对准（Nav2 发车前）；
5. dock-basket : 复用 YellowBasketDetector 与 go2_look_move_dock 规划逻辑的黄篮视觉精停。
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from face_basket_in_place import (  # noqa: E402
    compute_target_yaw_to_basket,
    load_basket_zone_from_yaml,
    yaw_from_quaternion,
)
from go2_look_move_dock import (  # noqa: E402
    LookMoveConfig,
    TargetMeasurement,
    aggregate_static_measurements,
    compute_final_blind_advance_m,
    plan_next_look_move_action,
)
from go2_look_move_object import (  # noqa: E402
    ObjectApproachConfig,
    ObjectMeasurement,
    aggregate_object_measurements,
    atomic_write_json,
    compute_object_final_advance_m,
    plan_next_object_action,
    read_detector_state,
)
from go2_piper_chassis_control import (  # noqa: E402
    clamp,
    compute_projected_forward_m,
    normalize_angle_rad,
)
from patrol_waypoint_runner import (  # noqa: E402
    PatrolSiteConfig,
    distance_to_polygon_m,
    is_target_allowed_in_map,
    load_patrol_site_config,
)

DEFAULT_RL_STATE_PATH = Path("/tmp/go2_rl_bridge_state.json")
DEFAULT_MISSION_YAML = SCRIPT_DIR / "config" / "real_mission.local.yaml"


@dataclass(frozen=True, slots=True)
class RlServoProfile:
    """Gate 1B 实测标定参数（高于 v19 有效迈步门槛并补偿归零过冲）。"""
    forward_speed_mps: float = 0.24
    forward_short_speed_mps: float = 0.21
    forward_stop_lead_m: float = 0.055
    reverse_speed_mps: float = 0.22
    reverse_stop_lead_m: float = 0.025
    turn_speed_rps: float = 0.36
    turn_small_speed_rps: float = 0.28
    turn_stop_lead_deg: float = 3.0
    heading_hold_kp: float = 1.2
    heading_hold_max_wz: float = 0.22


def read_rl_bridge_state(path: Path | None = None) -> dict[str, Any] | None:
    p = path or Path(os.environ.get("GO2_RL_BRIDGE_STATE_FILE", str(DEFAULT_RL_STATE_PATH)))
    if not p.is_file():
        return None
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except Exception:
        return None


def is_rl_active_fresh(
    state: dict[str, Any] | None,
    now_wall: float,
    *,
    max_age_s: float = 0.60,
) -> bool:
    if not isinstance(state, dict) or not state.get("tel_fresh", False):
        return False
    try:
        wall_ts = float(state["wall_ts"])
        fsm = int(state["fsm"])
    except Exception:
        return False
    if not math.isfinite(wall_ts):
        return False
    return (0.0 <= float(now_wall) - wall_ts <= float(max_age_s)) and fsm == 2


def is_rl_stationary(
    state: dict[str, Any] | None,
    now_wall: float,
    *,
    max_age_s: float = 0.55,
    max_linear_mps: float = 0.06,
    max_yaw_rps: float = 0.10,
) -> bool:
    if not isinstance(state, dict) or not state.get("tel_fresh", False):
        return False
    try:
        wall_ts = float(state["wall_ts"])
        vx = float(state.get("odom_vx", 0.0))
        vy = float(state.get("odom_vy", 0.0))
        wz = float(state.get("yaw_rate_rps", 0.0))
    except Exception:
        return False
    if not all(math.isfinite(v) for v in (wall_ts, vx, vy, wz)):
        return False
    if not (0.0 <= float(now_wall) - wall_ts <= float(max_age_s)):
        return False
    return math.hypot(vx, vy) <= float(max_linear_mps) and abs(wz) <= float(max_yaw_rps)


def compute_rl_forward_step(
    progressed_m: float,
    target_m: float,
    yaw_err_rad: float,
    profile: RlServoProfile = RlServoProfile(),
) -> tuple[bool, float, float]:
    """前向闭环单步速度：低于实测提前量即归零刹停，小步距按比例留余量。"""
    target_m = max(0.0, float(target_m))
    if target_m <= 0.015:
        return True, 0.0, 0.0
    stop_dist = (
        max(0.015, target_m * 0.45)
        if target_m <= (profile.forward_stop_lead_m + 0.025)
        else (target_m - profile.forward_stop_lead_m)
    )
    rem = stop_dist - float(progressed_m)
    if rem <= 0.0:
        return True, 0.0, 0.0
    vx = profile.forward_short_speed_mps if rem < 0.08 else profile.forward_speed_mps
    wz = clamp(-profile.heading_hold_kp * normalize_angle_rad(yaw_err_rad),
               -profile.heading_hold_max_wz, profile.heading_hold_max_wz)
    return False, float(vx), float(wz)


def compute_rl_reverse_step(
    progressed_m: float,
    target_m: float,
    yaw_err_rad: float,
    profile: RlServoProfile = RlServoProfile(),
) -> tuple[bool, float, float]:
    """后退闭环单步速度：补偿 2.5cm 停稳过冲并保持航向。"""
    target_m = max(0.0, float(target_m))
    if target_m <= 0.015:
        return True, 0.0, 0.0
    stop_dist = (
        max(0.015, target_m * 0.55)
        if target_m <= (profile.reverse_stop_lead_m + 0.02)
        else (target_m - profile.reverse_stop_lead_m)
    )
    if float(progressed_m) >= stop_dist:
        return True, 0.0, 0.0
    wz = clamp(-1.0 * normalize_angle_rad(yaw_err_rad), -0.20, 0.20)
    return False, -float(profile.reverse_speed_mps), float(wz)


def compute_rl_turn_step(
    remaining_yaw_rad: float,
    profile: RlServoProfile = RlServoProfile(),
) -> tuple[bool, float]:
    """原地转向闭环单步角速度（+左/-右，提前 3° 归零消过冲）。"""
    err = normalize_angle_rad(float(remaining_yaw_rad))
    err_deg = abs(math.degrees(err))
    if err_deg <= float(profile.turn_stop_lead_deg):
        return True, 0.0
    rate = profile.turn_speed_rps if err_deg > 12.0 else profile.turn_small_speed_rps
    return False, float(rate if err > 0.0 else -rate)


def extract_object_measurements(
    state: dict[str, Any] | None,
    allowed_classes: set[str],
    *,
    fallback_classes: set[str] | None = None,
) -> list[ObjectMeasurement]:
    """兼容解析 front_yoloe_detector.py 输出的 targets 与 open_detections 两种结构。

    优先匹配 targets 中的主类别（如 open_target）；若锁瞬时未命中导致 targets 为空，
    允许按 fallback_classes（如真实类别名 yellow cube）从 targets / open_detections 安全回退。
    """
    if not isinstance(state, dict) or not state.get("camera_ok"):
        return []

    def _collect_from_targets(class_set: set[str]) -> list[ObjectMeasurement]:
        res: list[ObjectMeasurement] = []
        for item in (state.get("targets") or []):
            if not isinstance(item, dict):
                continue
            cls = str(item.get("class_name") or item.get("label") or "").strip()
            src_cls = str(item.get("source_label") or "").strip()
            if class_set and (cls not in class_set) and (src_cls not in class_set):
                continue
            try:
                bx_raw = item.get("body_x_m", item.get("body_x"))
                by_raw = item.get("body_y_m", item.get("body_y"))
                if bx_raw is None or by_raw is None:
                    continue
                bx = float(bx_raw)
                by = float(by_raw)
                # 统一符号约定：+by 目标在左侧 -> bearing_deg < 0；-by 目标在右侧 -> bearing_deg > 0
                brg = float(item.get("bearing_deg", math.degrees(math.atan2(-by, max(bx, 0.05)))))
                conf = float(item.get("confidence", 0.5))
                depth = float(item.get("depth_m", math.hypot(bx, by)))
                if all(math.isfinite(v) for v in (bx, by, brg, conf, depth)):
                    eff_cls = cls if (not class_set or cls in class_set) else src_cls
                    res.append(ObjectMeasurement(eff_cls, bx, by, brg, conf, depth))
            except Exception:
                continue
        return res

    def _collect_from_open(class_set: set[str]) -> list[ObjectMeasurement]:
        res: list[ObjectMeasurement] = []
        for item in (state.get("open_detections") or []):
            if not isinstance(item, dict):
                continue
            cls = str(item.get("label") or "").strip()
            if class_set and cls not in class_set:
                continue
            xyz = item.get("body_xyz")
            if not isinstance(xyz, (list, tuple)) or len(xyz) < 2:
                continue
            try:
                bx, by = float(xyz[0]), float(xyz[1])
                # 统一符号约定：+by 目标在左侧 -> bearing_deg < 0（左转 +yaw）；-by 目标在右侧 -> bearing_deg > 0（右转 -yaw）
                brg = math.degrees(math.atan2(-by, max(bx, 0.05)))
                conf = float(item.get("confidence", 0.5))
                depth = float(item.get("depth_m", math.hypot(bx, by)))
                if all(math.isfinite(v) for v in (bx, by, brg, conf, depth)):
                    res.append(ObjectMeasurement(cls, bx, by, brg, conf, depth))
            except Exception:
                continue
        return res

    out = _collect_from_targets(allowed_classes)
    if out:
        return out
    out = _collect_from_open(allowed_classes)
    if out:
        return out
    fb = {c.strip() for c in (fallback_classes or set()) if c and c.strip()}
    if fb:
        out = _collect_from_targets(fb)
        if out:
            return out
        out = _collect_from_open(fb)
    return out



def evaluate_dock_near_drop_guard(
    prev_near_m: float | None,
    actual_fwd_m: float,
    measured_near_m: float,
    bearing_deg: float,
) -> tuple[str, float]:
    """分级近壁掉深跳测远壁护栏（纯函数）：
    - 仅当偏角 <= 15° 且前推 >= 0.08m 后发生深度反向突增 (> expected + 0.09m) 时触发；
    - expected <= 0.25m：已抵近最终停靠区，直接 STOP_CONVERGED 不再盲推；
    - 0.25m < expected <= 0.34m：距离尚略远，返回 CREEP_AND_CONVERGE 限幅微补 (<= 0.08m) 至 ~0.22m；
    - 其余情况返回 PASS 交由常规规划器纠偏/推进。
    """
    if (
        prev_near_m is None
        or actual_fwd_m < 0.08
        or not all(math.isfinite(v) for v in (prev_near_m, actual_fwd_m, measured_near_m, bearing_deg))
    ):
        return "PASS", 0.0
    if abs(float(bearing_deg)) > 15.0:
        return "PASS", 0.0
    expected_near = float(prev_near_m) - float(actual_fwd_m)
    if expected_near > 0.34 or float(measured_near_m) <= expected_near + 0.09:
        return "PASS", 0.0
    if expected_near <= 0.25:
        return "STOP_CONVERGED", 0.0
    creep_m = min(0.08, max(0.0, expected_near - 0.22))
    return "CREEP_AND_CONVERGE", round(creep_m, 4)


def check_straight_line_clearance(
    occ_map: Any,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    *,
    min_clearance_m: float = 0.34,
    step_m: float = 0.05,
) -> tuple[bool, float]:
    """沿起点到终点的直线每 step_m 采样静态占用栅格净空，全部 >= min_clearance_m 才放行直行快车道。"""
    if occ_map is None:
        return False, 0.0
    sx, sy = float(start_xy[0]), float(start_xy[1])
    gx, gy = float(goal_xy[0]), float(goal_xy[1])
    dist = math.hypot(gx - sx, gy - sy)
    steps = max(2, int(math.ceil(dist / max(0.02, float(step_m)))))
    min_seen = float("inf")
    for i in range(steps + 1):
        alpha = i / float(steps)
        px = sx + alpha * (gx - sx)
        py = sy + alpha * (gy - sy)
        clr = float(occ_map.clearance_at(px, py))
        if clr < min_seen:
            min_seen = clr
        if clr < float(min_clearance_m):
            return False, round(min_seen, 4)
    return True, round(min_seen, 4)


def plan_direct_basket_approach(
    robot_pose: tuple[float, float, float],
    basket_center_xy: tuple[float, float],
    occ_map: Any,
    *,
    staging_standoff_m: float = 0.85,
    direct_dock_radius_m: float = 1.05,
    min_clearance_m: float = 0.34,
    max_direct_distance_m: float = 3.80,
) -> dict[str, Any]:
    """规划一步转正 + 直线返篮前置点方案（纯函数）。

    返回 dict:
      - feasible: bool（False 时调用方自动无缝回退 Nav2 绕障）
      - mode: 'DIRECT_DOCK' | 'TURN_AND_DRIVE' | 'FALLBACK_NAV2'
      - turn_deg: 相对当前车头需转向角 (+左/-右)
      - drive_m: 直线前进距离 (>0)
      - staging_xy: (x, y)
      - min_clearance_m: 路径最小净空
      - reason: 人类可读说明
    """
    rx, ry, ryaw = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
    bx, by = float(basket_center_xy[0]), float(basket_center_xy[1])
    dist_center = math.hypot(bx - rx, by - ry)
    target_yaw = math.atan2(by - ry, bx - rx)
    turn_deg = math.degrees(normalize_angle_rad(target_yaw - ryaw))

    if dist_center <= float(direct_dock_radius_m):
        return {
            "feasible": True,
            "mode": "DIRECT_DOCK",
            "turn_deg": round(turn_deg, 2),
            "drive_m": 0.0,
            "staging_xy": (rx, ry),
            "min_clearance_m": 1.0,
            "reason": f"already within {dist_center:.2f}m <= {direct_dock_radius_m:.2f}m of basket",
        }

    drive_m = max(0.0, dist_center - float(staging_standoff_m))
    if drive_m > float(max_direct_distance_m):
        return {
            "feasible": False,
            "mode": "FALLBACK_NAV2",
            "turn_deg": round(turn_deg, 2),
            "drive_m": round(drive_m, 3),
            "staging_xy": (bx, by),
            "min_clearance_m": 0.0,
            "reason": f"distance {drive_m:.2f}m > max_direct_distance {max_direct_distance_m:.2f}m",
        }

    ux = (rx - bx) / dist_center
    uy = (ry - by) / dist_center
    sx = bx + float(staging_standoff_m) * ux
    sy = by + float(staging_standoff_m) * uy
    clear_ok, min_clr = check_straight_line_clearance(
        occ_map, (rx, ry), (sx, sy), min_clearance_m=min_clearance_m
    )
    if not clear_ok:
        return {
            "feasible": False,
            "mode": "FALLBACK_NAV2",
            "turn_deg": round(turn_deg, 2),
            "drive_m": round(drive_m, 3),
            "staging_xy": (round(sx, 3), round(sy, 3)),
            "min_clearance_m": min_clr,
            "reason": f"straight line blocked (min_clearance={min_clr:.2f}m < {min_clearance_m:.2f}m)",
        }
    return {
        "feasible": True,
        "mode": "TURN_AND_DRIVE",
        "turn_deg": round(turn_deg, 2),
        "drive_m": round(drive_m, 3),
        "staging_xy": (round(sx, 3), round(sy, 3)),
        "min_clearance_m": min_clr,
        "reason": f"clear straight path ({drive_m:.2f}m, min_clr={min_clr:.2f}m)",
    }


def transform_body_point_after_motion(
    body_x_m: float,
    body_y_m: float,
    *,
    delta_forward_m: float = 0.0,
    delta_yaw_deg: float = 0.0,
) -> tuple[float, float]:
    """根据机器人实际执行的前进/转向位移，将旧机体坐标点同步变换到新机身坐标系（+x前/+y左/+yaw左转）。"""
    dx = float(body_x_m) - float(delta_forward_m)
    dy = float(body_y_m)
    th = math.radians(float(delta_yaw_deg))
    c, s = math.cos(th), math.sin(th)
    nx = dx * c + dy * s
    ny = -dx * s + dy * c
    return float(nx), float(ny)


def compute_updated_bearing_after_motion(
    hint_bx: float | None,
    hint_by: float | None,
) -> float | None:
    """根据运动后同步的新锚点坐标重新计算目标预测偏角（bearing>0 目标在右侧，bearing<0 目标在左侧）。

    彻底替代转向前的过时 last_bearing，避免已转正对准后偶发 1 帧丢检仍按旧偏角猛甩 +18°/+36° 把正前方物体甩出画幅。
    """
    if hint_bx is None or hint_by is None:
        return None
    if not (math.isfinite(float(hint_bx)) and math.isfinite(float(hint_by))):
        return None
    return float(math.degrees(math.atan2(-float(hint_by), max(float(hint_bx), 0.15))))


def select_close_range_verified_label(
    semantic_samples: list[tuple[str, float]],
    *,
    initial_label: str = "",
    semantic_classes: set[str] | None = None,
) -> tuple[str, str, str]:
    """在 0.55~0.80m 清晰锚点带对静止多帧语义检出做近距细看定类决策（纯函数）。

    返回 (decision, verified_label, reason)：
      - 'CONFIRMED'       : 近距明确检出正样本语义（如将远距误判的 yellow cube 纠偏为 banana，或将 unknown object 定性为 bowl）；
      - 'KEEP_INITIAL'    : 原目标本就是正样本语义，近距偶发未出语义但 3D 位置仍在正中 -> 保守沿用原类别不误杀；
      - 'REJECT_NON_TRASH': 原目标是纯深度发现的 unknown object，走近至 0.60m 静止细看仍无任何正样本语义 -> 判为非目标杂物拒抓。
    """
    init_lbl = str(initial_label or "").strip()
    is_unknown_init = (not init_lbl) or (init_lbl.lower() in ("unknown object", "unknown_object", "open_target"))
    allowed = {str(c).strip() for c in (semantic_classes or set()) if str(c).strip() and str(c).strip().lower() not in ("unknown object", "unknown_object")}

    votes: dict[str, list[float]] = {}
    for lbl, conf in semantic_samples:
        cl = str(lbl or "").strip()
        if not cl or cl.lower() in ("unknown object", "unknown_object", "open_target"):
            continue
        if allowed and cl not in allowed:
            continue
        votes.setdefault(cl, []).append(float(conf))

    if votes:
        # 综合命中帧数与置信度加权选出最可信类别（多帧一致优先，票数相同比最高置信度）
        best_lbl = max(
            votes.keys(),
            key=lambda k: (len(votes[k]), sum(votes[k]), max(votes[k])),
        )
        confs = votes[best_lbl]
        max_c = max(confs)
        if init_lbl and best_lbl != init_lbl and not is_unknown_init:
            return (
                "CONFIRMED",
                best_lbl,
                f"近距纠偏成功: {init_lbl} -> {best_lbl} (命中{len(confs)}帧, 最高置信度={max_c*100:.0f}%)",
            )
        return (
            "CONFIRMED",
            best_lbl,
            f"近距细看确认: {best_lbl} (命中{len(confs)}帧, 最高置信度={max_c*100:.0f}%)",
        )

    if is_unknown_init:
        return (
            "REJECT_NON_TRASH",
            "",
            "深度发现的未知物体走近至 0.60m 静止细看仍无任何正样本垃圾语义，判为非目标杂物拒绝抓取",
        )
    return (
        "KEEP_INITIAL",
        init_lbl,
        f"近距偶发未刷新语义，锚点仍在正中，保守沿用已确认类别 {init_lbl}",
    )


def sync_approach_lock_file(
    lock_file: Path | None,
    *,
    delta_forward_m: float = 0.0,
    delta_yaw_deg: float = 0.0,
) -> tuple[float, float] | None:
    """在靠近阶段每次转向/前进后同步更新 approach_lock.json 锚点，彻底避免转正后被旧锚点半径误滤成 NONE。"""
    if lock_file is None or not Path(lock_file).is_file():
        return None
    try:
        doc = json.loads(Path(lock_file).read_text(encoding="utf-8"))
        if not isinstance(doc, dict) or not doc.get("active"):
            return None
        xyz = doc.get("anchor_body_xyz")
        if not isinstance(xyz, list) or len(xyz) < 2:
            return None
        nx, ny = transform_body_point_after_motion(
            float(xyz[0]),
            float(xyz[1]),
            delta_forward_m=delta_forward_m,
            delta_yaw_deg=delta_yaw_deg,
        )
        nz = float(xyz[2]) if len(xyz) >= 3 else 0.04
        doc["anchor_body_xyz"] = [round(nx, 4), round(ny, 4), round(nz, 4)]
        doc["updated_at"] = time.time()
        atomic_write_json(Path(lock_file), doc)
        return nx, ny
    except Exception:
        return None


def compute_front_roi_min_depth_m(
    depth_m: np.ndarray | None,
    *,
    intrinsics: Any = None,
    camera_mount: Any = None,
    min_obstacle_height_m: float = 0.06,
) -> float | None:
    """计算前视 RGB-D 前向防撞区离地实体障碍近端深度（10% 分位数）。

    当提供 intrinsics 与 camera_mount 时，精确剔除脚下平地砖（只保留 body_z >= min_obstacle_height_m 的凸起障碍/黄篮壁），
    彻底解决 40° 下俯相机把脚前 0.45m 平地砖误判为低矮障碍的问题。
    """
    if depth_m is None or not hasattr(depth_m, "shape") or len(depth_m.shape) < 2:
        return None
    h, w = int(depth_m.shape[0]), int(depth_m.shape[1])
    if h < 16 or w < 16:
        return None
    y0, y1 = int(h * 0.30), int(h * 0.88)
    x0, x1 = int(w * 0.24), int(w * 0.76)
    roi = depth_m[y0:y1, x0:x1]
    valid_mask = np.isfinite(roi) & (roi >= 0.15) & (roi <= 3.50)

    if intrinsics is not None and camera_mount is not None:
        fy = float(getattr(intrinsics, "fy", 0.0) or 0.0)
        cy = float(getattr(intrinsics, "cy", h * 0.5))
        if fy > 1.0:
            ys = np.arange(y0, y1, dtype=np.float32)[:, None]
            y_down = (ys - cy) / fy * roi
            pitch_rad = math.radians(float(getattr(camera_mount, "pitch_down_deg", 40.34)))
            cam_h = float(getattr(camera_mount, "height_m", 0.399))
            body_z = cam_h - (roi * math.sin(pitch_rad) + y_down * math.cos(pitch_rad))
            valid_mask = valid_mask & (body_z >= float(min_obstacle_height_m))

    valid = roi[valid_mask]
    if valid.size < 40:
        return None
    return float(np.percentile(valid, 10))


def compute_continuous_basket_servo_cmd(
    near_depth_m: float,
    safety_depth_m: float,
    bearing_deg: float,
    *,
    stop_depth_m: float = 0.30,
    lead_margin_m: float = 0.055,
    target_bearing_deg: float = 8.5,
    max_vx_mps: float = 0.24,
    min_vx_mps: float = 0.11,
    max_wz_rps: float = 0.36,
) -> tuple[str, float, float, str]:
    """篮前连续视觉伺服单帧控制律：边平滑前进边实时纠偏航向，预留刹停惯性余量后交静止帧精确收口。

    返回 (status, vx, wz, reason)，status 为 'MOVE' | 'REACHED' | 'SAFETY_STOP' | 'NEED_TURN'。
    """
    if float(safety_depth_m) <= 0.20:
        return "SAFETY_STOP", 0.0, 0.0, f"实时安全深度 {safety_depth_m:.3f}m <= 0.20m，立即停稳防撞篮"
    if abs(float(bearing_deg)) > 26.0:
        return "NEED_TURN", 0.0, 0.0, f"偏角 {bearing_deg:+.1f}° 超出连续跟踪范围，切原地对准"
    rem = float(near_depth_m) - float(stop_depth_m)
    eff_lead = max(0.030, float(lead_margin_m))
    if rem <= eff_lead and abs(float(bearing_deg)) <= float(target_bearing_deg):
        return "REACHED", 0.0, 0.0, f"连续视觉巡航到位 (near={near_depth_m:.3f}m, 偏角={bearing_deg:+.1f}°)，停稳做静止终段复核"
    # 航向比例纠偏（Go2 +yaw 左转，bearing_deg>0 表示目标在右侧需右转 -> wz<0；死区 ±2.0° 防微晃）
    brg = float(bearing_deg)
    if abs(brg) <= 2.0:
        wz = 0.0
    else:
        wz = clamp(-1.25 * math.radians(brg), -float(max_wz_rps), float(max_wz_rps))
    # 距离越近速度越柔，偏角较大时适当压低前速让车头顺畅回正
    if rem <= eff_lead:
        vx = 0.0
    else:
        raw_vx = clamp(0.55 * rem + 0.06, float(min_vx_mps), float(max_vx_mps))
        yaw_scale = max(0.35, 1.0 - abs(brg) / 30.0)
        vx = clamp(raw_vx * yaw_scale, float(min_vx_mps) * 0.75, float(max_vx_mps))
    return "MOVE", float(vx), float(wz), f"连续靠近 rem={rem:.2f}m brg={brg:+.1f}°"


def should_abort_direct_return_drive(
    *,
    dist_basket_map_m: float,
    lidar_min_m: float | None,
    basket_near_depth_m: float | None,
    front_roi_depth_m: float | None,
    basket_handoff_depth_m: float = 0.78,
    roi_hard_stop_depth_m: float = 0.48,
    map_early_stop_m: float = 1.05,
    lidar_obstacle_m: float = 0.42,
) -> tuple[str, str]:
    """判定直线返篮前推期间是否提前刹车。返回 (action, reason)：'' | 'DOCK_HANDOFF' | 'FALLBACK_NAV2'。"""
    if basket_near_depth_m is not None and float(basket_near_depth_m) <= float(basket_handoff_depth_m):
        return "DOCK_HANDOFF", f"前视识别到黄篮近沿 {basket_near_depth_m:.2f}m <= {basket_handoff_depth_m:.2f}m，提前切入视觉精停"
    if front_roi_depth_m is not None and float(front_roi_depth_m) <= float(roi_hard_stop_depth_m):
        if float(dist_basket_map_m) <= 1.35:
            return "DOCK_HANDOFF", f"前视近端深度 {front_roi_depth_m:.2f}m <= {roi_hard_stop_depth_m:.2f}m，篮前急停转视觉精停"
        return "FALLBACK_NAV2", f"前视深度检测到低矮前障 {front_roi_depth_m:.2f}m <= {roi_hard_stop_depth_m:.2f}m，转 Nav2 绕障"
    if lidar_min_m is not None and float(lidar_min_m) <= float(lidar_obstacle_m):
        if float(dist_basket_map_m) <= 1.15:
            return "DOCK_HANDOFF", f"近篮区激光距 {lidar_min_m:.2f}m <= {lidar_obstacle_m:.2f}m，提前转视觉精停"
        return "FALLBACK_NAV2", f"前向激光检测到障碍 {lidar_min_m:.2f}m <= {lidar_obstacle_m:.2f}m，转 Nav2 绕障"
    if float(dist_basket_map_m) <= float(map_early_stop_m):
        return "DOCK_HANDOFF", f"已抵达篮前安全外圈 ({dist_basket_map_m:.2f}m <= {map_early_stop_m:.2f}m)，转视觉精停"
    return "", ""


def basket_observation_to_measurement(obs: Any) -> TargetMeasurement:
    """将 BasketObservation 精确转换为 TargetMeasurement（近距已居中时不再被贴边误判成碎片）。"""
    x1, y1, x2, y2 = (int(v) for v in obs.bbox_xyxy)
    mask = getattr(obs, "mask", None)
    width = int(mask.shape[1]) if mask is not None and hasattr(mask, "shape") and len(mask.shape) >= 2 else 640
    fills_lateral = bool(getattr(obs, "clipped", False)) and (x1 <= 2) and (x2 >= width - 2)
    near_d = float(obs.near_depth_m)
    brg = float(obs.bearing_deg)
    raw_frag = bool(getattr(obs, "narrow_side_fragment", False))
    # 离大篮子 <=0.48m 时贴边是正常几何视野，只要偏角 <=8.5° 就不再当作偏侧碎片反复左右扭摆
    eff_frag = False if (near_d <= 0.48 and abs(brg) <= 8.5) else raw_frag
    return TargetMeasurement(
        near_depth_m=near_d,
        safety_depth_m=float(getattr(obs, "safety_depth_m", near_d)),
        bearing_deg=brg,
        confidence=float(obs.confidence),
        is_fragment=eff_frag,
        fills_lateral=fills_lateral,
        bbox_xyxy=(x1, y1, x2, y2),
    )

def should_abort_object_approach_motion(
    direction: str,
    robot_map_pose: tuple[float, float, float] | None,
    site_cfg: PatrolSiteConfig | None,
    *,
    front_lidar_m: float | None = None,
    rear_lidar_m: float | None = None,
    min_lidar_m: float = 0.35,
    basket_guard_m: float = 0.58,
) -> str:
    """物体靠近阶段前进/后退实时防撞护栏（激光 + 地图黄篮保护），返回空串表示放行。"""
    is_fwd = str(direction).lower() == "forward"
    if is_fwd and front_lidar_m is not None and float(front_lidar_m) <= float(min_lidar_m):
        return f"前向激光防撞({front_lidar_m:.2f}m<={min_lidar_m:.2f}m)"
    if (not is_fwd) and rear_lidar_m is not None and float(rear_lidar_m) <= float(min_lidar_m):
        return f"后向激光防撞({rear_lidar_m:.2f}m<={min_lidar_m:.2f}m)"
    if robot_map_pose is not None and site_cfg is not None:
        rx, ry, ryaw = float(robot_map_pose[0]), float(robot_map_pose[1]), float(robot_map_pose[2])
        bx, by = site_cfg.basket_center_xy
        dist_b = math.hypot(bx - rx, by - ry)
        if dist_b <= float(basket_guard_m):
            move_yaw = ryaw if is_fwd else normalize_angle_rad(ryaw + math.pi)
            ang_b = math.atan2(by - ry, bx - rx)
            if math.cos(normalize_angle_rad(ang_b - move_yaw)) > 0.0:
                return f"逼近黄篮禁区({dist_b:.2f}m<={basket_guard_m:.2f}m)"
    return ""


def evaluate_approach_blocked_progress(
    action_kind: str,
    actual_m: float,
    early_stopped: bool,
    meas: ObjectMeasurement | None,
    blocked_streak: int,
) -> tuple[str, int, str]:
    """靠近物体阶段遇防撞护栏提前刹停时的防死循环决策（纯函数）。

    返回 (decision, new_blocked_streak, reason)：
      - 'ACCEPT_AS_DONE': 后退受阻但物体已对正且在可抓距离 [0.36, 0.56]m 内，直接收口趴下抓；
      - 'ABORT_BLOCKED' : 连续 2 轮被防撞护栏卡死零进展，立即跳过不空转 8 轮；
      - 'CONTINUE'      : 正常推进。
    """
    if early_stopped and float(actual_m) < 0.03:
        if (
            str(action_kind) == "REVERSE"
            and meas is not None
            and 0.36 <= float(meas.body_x_m) <= 0.56
            and abs(float(meas.bearing_deg)) <= 8.5
        ):
            return (
                "ACCEPT_AS_DONE",
                0,
                f"后退遇后障受限但目标已在可抓区间 (前={meas.body_x_m:.2f}m, 偏角={meas.bearing_deg:+.1f}°)，直接就位抓取",
            )
        new_streak = int(blocked_streak) + 1
        if new_streak >= 2:
            return (
                "ABORT_BLOCKED",
                new_streak,
                f"连续 {new_streak} 轮 {action_kind} 被防撞护栏阻挡且位移 <3cm，提前退出避免空转",
            )
        return "CONTINUE", new_streak, "单次防撞提前停，允许下轮重估"
    return "CONTINUE", 0, ""


def _create_rl_motion_node(profile: RlServoProfile, state_file: Path):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    class RlChassisNode(Node):
        def __init__(self) -> None:
            super().__init__("go2_rl_chassis_actions")
            self.profile = profile
            self.state_file = state_file
            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self._last_scan: tuple[float, float] | None = None
            self._last_rear_scan: tuple[float, float] | None = None
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

        def _on_scan(self, msg: LaserScan) -> None:
            min_front = float("inf")
            min_rear = float("inf")
            for i, r in enumerate(msg.ranges):
                if not math.isfinite(r) or r < max(0.12, msg.range_min) or r > msg.range_max:
                    continue
                ang = normalize_angle_rad(msg.angle_min + i * msg.angle_increment)
                if abs(ang) <= math.radians(28.0) and r < min_front:
                    min_front = float(r)
                elif abs(ang) >= math.radians(152.0) and r < min_rear:
                    min_rear = float(r)
            now_m = time.monotonic()
            if math.isfinite(min_front):
                self._last_scan = (now_m, min_front)
            if math.isfinite(min_rear):
                self._last_rear_scan = (now_m, min_rear)

        def front_lidar_min_m(self, max_age_s: float = 0.8) -> float | None:
            if self._last_scan is None:
                return None
            ts, d = self._last_scan
            if (time.monotonic() - ts) > float(max_age_s):
                return None
            return d

        def rear_lidar_min_m(self, max_age_s: float = 0.8) -> float | None:
            if self._last_rear_scan is None:
                return None
            ts, d = self._last_rear_scan
            if (time.monotonic() - ts) > float(max_age_s):
                return None
            return d

        def is_ok(self) -> bool:
            return bool(rclpy.ok())

        def spin_once(self, timeout_sec: float = 0.02) -> None:
            rclpy.spin_once(self, timeout_sec=max(0.0, float(timeout_sec)))

        def spin_for(self, sec: float) -> None:
            end = time.monotonic() + max(0.0, float(sec))
            while time.monotonic() < end and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.02)

        def publish_vel(self, vx: float, vy: float, wz: float) -> None:
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.angular.z = float(wz)
            self.cmd_pub.publish(msg)

        def stop_and_settle(self, timeout_s: float = 1.6, hold_s: float = 0.25) -> bool:
            deadline = time.monotonic() + max(0.5, float(timeout_s))
            steady_since = 0.0
            while time.monotonic() < deadline and rclpy.ok():
                self.publish_vel(0.0, 0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.02)
                st = read_rl_bridge_state(self.state_file)
                now_m = time.monotonic()
                if is_rl_stationary(st, time.time()):
                    if steady_since == 0.0:
                        steady_since = now_m
                    if now_m - steady_since >= hold_s:
                        return True
                else:
                    steady_since = 0.0
            return False

        def lookup_xyyaw(self, parent: str) -> tuple[float, float, float] | None:
            for child in ("base", "base_link"):
                try:
                    tr = self.tf_buffer.lookup_transform(parent, child, Time())
                    t = tr.transform.translation
                    q = tr.transform.rotation
                    return (float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w))
                except Exception:
                    continue
            return None

        def wait_xyyaw(self, parent: str, timeout_s: float = 5.0) -> tuple[float, float, float] | None:
            pose = self.lookup_xyyaw(parent)
            if pose is not None:
                return pose
            deadline = time.monotonic() + max(0.0, float(timeout_s))
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                pose = self.lookup_xyyaw(parent)
                if pose is not None:
                    return pose
            return None

        def wait_ready(self, timeout_s: float = 5.0) -> bool:
            deadline = time.monotonic() + float(timeout_s)
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                st = read_rl_bridge_state(self.state_file)
                if is_rl_active_fresh(st, time.time()) and self.lookup_xyyaw("odom") is not None:
                    return True
            return False

        def _check_rl_active_or_abort(self) -> bool:
            st = read_rl_bridge_state(self.state_file)
            if not is_rl_active_fresh(st, time.time()):
                self.publish_vel(0.0, 0.0, 0.0)
                return False
            return True

        def execute_forward_m(
            self,
            distance_m: float,
            *,
            timeout_s: float = 15.0,
            abort_fn=None,
        ) -> tuple[bool, str]:
            p0 = self.lookup_xyyaw("odom")
            if p0 is None:
                return False, "odom->base TF unavailable"
            x0, y0, yaw0 = p0
            deadline = time.monotonic() + max(3.0, float(timeout_s))
            early_stop_reason = ""
            while time.monotonic() < deadline and rclpy.ok():
                if not self._check_rl_active_or_abort():
                    return False, "RL bridge not RL_ACTIVE during forward"
                if callable(abort_fn):
                    reason = abort_fn()
                    if reason:
                        early_stop_reason = str(reason)
                        self.publish_vel(0.0, 0.0, 0.0)
                        break
                p = self.lookup_xyyaw("odom")
                if p is None:
                    self.publish_vel(0.0, 0.0, 0.0)
                    return False, "odom->base TF lost"
                prog = compute_projected_forward_m((x0, y0), (p[0], p[1]), yaw0)
                reached, vx, wz = compute_rl_forward_step(prog, distance_m, p[2] - yaw0, self.profile)
                if reached:
                    break
                self.publish_vel(vx, 0.0, wz)
                rclpy.spin_once(self, timeout_sec=0.02)
            self.stop_and_settle()
            p1 = self.lookup_xyyaw("odom") or p0
            actual = compute_projected_forward_m((x0, y0), (p1[0], p1[1]), yaw0)
            suffix = f" [early_stop={early_stop_reason}]" if early_stop_reason else ""
            return True, f"rl_forward actual={actual:.3f}/{distance_m:.3f}m{suffix}"

        def execute_reverse_m(self, distance_m: float, *, timeout_s: float = 15.0, abort_fn=None) -> tuple[bool, str]:
            p0 = self.lookup_xyyaw("odom")
            if p0 is None:
                return False, "odom->base TF unavailable"
            x0, y0, yaw0 = p0
            deadline = time.monotonic() + max(3.0, float(timeout_s))
            early_stop_reason = ""
            while time.monotonic() < deadline and rclpy.ok():
                if not self._check_rl_active_or_abort():
                    return False, "RL bridge not RL_ACTIVE during reverse"
                if callable(abort_fn):
                    reason = abort_fn()
                    if reason:
                        early_stop_reason = str(reason)
                        self.publish_vel(0.0, 0.0, 0.0)
                        break
                p = self.lookup_xyyaw("odom")
                if p is None:
                    self.publish_vel(0.0, 0.0, 0.0)
                    return False, "odom->base TF lost"
                prog = -compute_projected_forward_m((x0, y0), (p[0], p[1]), yaw0)
                reached, vx, wz = compute_rl_reverse_step(prog, distance_m, p[2] - yaw0, self.profile)
                if reached:
                    break
                self.publish_vel(vx, 0.0, wz)
                rclpy.spin_once(self, timeout_sec=0.02)
            self.stop_and_settle()
            p1 = self.lookup_xyyaw("odom") or p0
            actual = -compute_projected_forward_m((x0, y0), (p1[0], p1[1]), yaw0)
            suffix = f" [early_stop={early_stop_reason}]" if early_stop_reason else ""
            return True, f"rl_reverse actual={actual:.3f}/{distance_m:.3f}m{suffix}"

        def execute_turn_deg(self, delta_deg: float, *, timeout_s: float = 14.0) -> tuple[bool, str]:
            p0 = self.lookup_xyyaw("odom")
            if p0 is None:
                return False, "odom->base TF unavailable"
            yaw0 = p0[2]
            target_rad = math.radians(float(delta_deg))
            accum = 0.0
            prev_yaw = yaw0
            deadline = time.monotonic() + max(4.0, float(timeout_s))
            while time.monotonic() < deadline and rclpy.ok():
                if not self._check_rl_active_or_abort():
                    return False, "RL bridge not RL_ACTIVE during turn"
                p = self.lookup_xyyaw("odom")
                if p is None:
                    self.publish_vel(0.0, 0.0, 0.0)
                    return False, "odom->base TF lost"
                step = normalize_angle_rad(p[2] - prev_yaw)
                accum += step
                prev_yaw = p[2]
                rem = target_rad - accum
                reached, wz = compute_rl_turn_step(rem, self.profile)
                if reached:
                    break
                self.publish_vel(0.0, 0.0, wz)
                rclpy.spin_once(self, timeout_sec=0.02)
            self.stop_and_settle()
            p1 = self.lookup_xyyaw("odom") or p0
            actual_deg = math.degrees(accum + normalize_angle_rad(p1[2] - prev_yaw))
            return True, f"rl_turn actual={actual_deg:+.1f}/{delta_deg:+.1f}deg"

        def sample_static_object(
            self,
            detector_state_file: Path,
            allowed_classes: set[str],
            *,
            fallback_classes: set[str] | None = None,
            site_cfg: PatrolSiteConfig | None = None,
            excluded_map_xy: list[tuple[float, float]] | None = None,
            exclude_radius_m: float = 0.28,
            duration_s: float = 1.4,
            min_frames: int = 2,
        ) -> ObjectMeasurement | None:
            self.spin_for(0.20)
            base_state = read_detector_state(detector_state_file, max_age_s=5.0)
            # 允许消费刚写出的最新一帧（若其时间戳距今 <= 0.35s），避免低帧率下傻等下一帧超时
            if base_state and (time.time() - float(base_state.get("wall_s", 0.0))) <= 0.35:
                last_seq = max(0, int(base_state.get("seq", 0)) - 1)
            else:
                last_seq = int(base_state.get("seq", 0)) if base_state else 0
            per_class: dict[str, list[ObjectMeasurement]] = {}
            deadline = time.monotonic() + float(duration_s)
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.03)
                st = read_detector_state(detector_state_file, max_age_s=2.5)
                if st is None:
                    continue
                seq = int(st.get("seq", 0))
                if seq <= last_seq:
                    continue
                last_seq = seq
                mpose = self.lookup_xyyaw("map") if site_cfg is not None else None
                is_locked_approach = "open_target" in allowed_classes
                for m in extract_object_measurements(st, allowed_classes, fallback_classes=fallback_classes):
                    if site_cfg is not None and mpose is not None:
                        ox = mpose[0] + math.cos(mpose[2]) * m.body_x_m - math.sin(mpose[2]) * m.body_y_m
                        oy = mpose[1] + math.sin(mpose[2]) * m.body_x_m + math.cos(mpose[2]) * m.body_y_m
                        if excluded_map_xy and any(math.hypot(ox - ex, oy - ey) <= float(exclude_radius_m) for ex, ey in excluded_map_xy):
                            continue
                        if is_locked_approach and m.class_name in allowed_classes:
                            bx_c, by_c = site_cfg.basket_center_xy
                            if math.hypot(ox - bx_c, oy - by_c) <= 0.35:
                                continue
                            if len(site_cfg.boundary_polygon) >= 3:
                                out_d = distance_to_polygon_m(ox, oy, site_cfg.boundary_polygon)
                                if out_d > float(site_cfg.outside_margin_m) + 0.15:
                                    continue
                        else:
                            ok_map, _reason, _xy = is_target_allowed_in_map(mpose, m.body_x_m, m.body_y_m, site_cfg)
                            if not ok_map:
                                continue
                    per_class.setdefault(m.class_name, []).append(m)
                ready = [c for c, arr in per_class.items() if len(arr) >= min_frames]
                if ready:
                    best_c = min(ready, key=lambda c: float(np.median([x.body_x_m for x in per_class[c]])))
                    return aggregate_object_measurements(per_class[best_c])
            cands = [arr for arr in per_class.values() if len(arr) >= min_frames]
            if not cands:
                return None
            best = min(cands, key=lambda arr: float(np.median([x.body_x_m for x in arr])))
            return aggregate_object_measurements(best)

    return RlChassisNode()


def _run_face_point(node, target_x: float, target_y: float, skip_deg: float, tol_deg: float, label: str = "POINT") -> int:
    for round_idx in range(1, 3):
        pose = node.wait_xyyaw("map", timeout_s=5.0)
        if pose is None:
            print(f"RL FACE-{label} FAILED: map->base TF unavailable", file=sys.stderr, flush=True)
            return 8
        dx = float(target_x) - pose[0]
        dy = float(target_y) - pose[1]
        if math.hypot(dx, dy) < 0.15:
            print(f"RL FACE-{label} SKIP: already near target", flush=True)
            return 0
        target_yaw = math.atan2(dy, dx)
        err_deg = math.degrees(normalize_angle_rad(target_yaw - pose[2]))
        print(
            f"[RL FACE-{label} round={round_idx}] pose=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):+.1f}deg) "
            f"target=({target_x:.2f},{target_y:.2f}) err={err_deg:+.1f}deg",
            flush=True,
        )
        if round_idx == 1 and abs(err_deg) <= float(skip_deg):
            print(f"RL FACE-{label} SKIP: within {skip_deg:.1f}deg", flush=True)
            return 0
        if abs(err_deg) <= float(tol_deg):
            print(f"RL FACE-{label} OK", flush=True)
            return 0
        ok, msg = node.execute_turn_deg(clamp(err_deg, -135.0, 135.0))
        print(f"[RL FACE-{label}] {msg}", flush=True)
        if not ok:
            return 4
    pose = node.wait_xyyaw("map", timeout_s=5.0)
    if pose is not None:
        err_deg = math.degrees(normalize_angle_rad(math.atan2(float(target_y) - pose[1], float(target_x) - pose[0]) - pose[2]))
        if abs(err_deg) <= max(float(tol_deg) + 8.0, 30.0):
            print(f"RL FACE-{label} OK (final err={err_deg:+.1f}deg)", flush=True)
            return 0
    return 4


def _run_face_basket(node, args: argparse.Namespace) -> int:
    zone = load_basket_zone_from_yaml(args.config)
    for round_idx in range(1, 3):
        pose = node.wait_xyyaw("map", timeout_s=5.0)
        if pose is None:
            print("RL FACE-BASKET FAILED: map->base TF unavailable", file=sys.stderr, flush=True)
            return 8
        target_yaw = compute_target_yaw_to_basket((pose[0], pose[1]), (zone.center_x_m, zone.center_y_m))
        err_deg = math.degrees(normalize_angle_rad(target_yaw - pose[2]))
        print(
            f"[RL FACE-BASKET round={round_idx}] pose=({pose[0]:.2f},{pose[1]:.2f},{math.degrees(pose[2]):+.1f}deg) "
            f"basket=({zone.center_x_m:.2f},{zone.center_y_m:.2f}) err={err_deg:+.1f}deg",
            flush=True,
        )
        if round_idx == 1 and abs(err_deg) <= float(args.skip_if_within_deg):
            print(f"RL FACE-BASKET SKIP: within {args.skip_if_within_deg:.1f}deg", flush=True)
            return 0
        if abs(err_deg) <= float(args.yaw_tolerance_deg):
            print("RL FACE-BASKET OK", flush=True)
            return 0
        ok, msg = node.execute_turn_deg(clamp(err_deg, -135.0, 135.0))
        print(f"[RL FACE-BASKET] {msg}", flush=True)
        if not ok:
            return 4
    pose = node.wait_xyyaw("map", timeout_s=5.0)
    if pose is not None:
        err_deg = math.degrees(normalize_angle_rad(compute_target_yaw_to_basket((pose[0], pose[1]), (zone.center_x_m, zone.center_y_m)) - pose[2]))
        if abs(err_deg) <= max(float(args.yaw_tolerance_deg) + 8.0, 30.0):
            print(f"RL FACE-BASKET OK (final err={err_deg:+.1f}deg)", flush=True)
            return 0
    return 4


def _run_dock_basket(
    node,
    args: argparse.Namespace,
    *,
    cam_source: Any = None,
    basket_detector: Any = None,
    dashboard_pub: Any = None,
    sample_warmup_s: float = 0.35,
) -> int:
    zone = load_basket_zone_from_yaml(args.config)
    stop_depth_m = float(args.stop_depth)
    cfg = LookMoveConfig(
        target_depth_min_m=max(0.24, stop_depth_m - 0.045),
        target_depth_max_m=stop_depth_m + 0.045,
        target_depth_aim_m=stop_depth_m,
        target_bearing_deg=float(args.stop_bearing),
        max_single_forward_m=0.35,
        max_rounds=12,
        max_runtime_s=float(args.max_runtime),
    )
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
            host=str(args.host),
            port=int(args.port),
            timeout_s=float(args.timeout),
            allow_relay=True,
        )
    else:
        cam = cam_source

    import threading

    class _LiveBasketStream:
        """后台持续排空 TCP 中继缓冲，保证静止采样只取运动结束后的新鲜帧。"""

        def __init__(self) -> None:
            self.lock = threading.Lock()
            self.stopping = threading.Event()
            self.thread: threading.Thread | None = None
            self.seq = 0
            self.last_ts = 0.0
            self.last_meas: TargetMeasurement | None = None
            self.error: str | None = None

        def start(self) -> None:
            cam.start()
            self.thread = threading.Thread(target=self._loop, name="rl_dock_rgbd", daemon=True)
            self.thread.start()

        def _loop(self) -> None:
            while not self.stopping.is_set():
                try:
                    frame = cam.read()
                except Exception as exc:
                    if self.stopping.is_set():
                        break
                    with self.lock:
                        self.error = f"{type(exc).__name__}: {exc}"
                    time.sleep(0.05)
                    continue
                rx_ts = time.monotonic()
                try:
                    obs = detector.detect(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
                except Exception as exc:
                    with self.lock:
                        self.error = f"detect {type(exc).__name__}: {exc}"
                    time.sleep(0.03)
                    continue
                try:
                    dashboard.publish({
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
                    self.error = None

        def stop(self) -> None:
            self.stopping.set()
            try:
                cam.stop()
            except Exception:
                pass
            if self.thread is not None:
                self.thread.join(timeout=2.0)

    stream = _LiveBasketStream()

    def collect_basket_samples(count: int = 2, timeout_s: float = 2.6) -> list[TargetMeasurement]:
        after_ts = time.monotonic() + max(0.0, float(sample_warmup_s))
        samples: list[TargetMeasurement] = []
        seen_frames = 0
        last_seq = -1
        deadline = time.monotonic() + float(timeout_s)
        while time.monotonic() < deadline and not stream.stopping.is_set():
            with stream.lock:
                seq = stream.seq
                ts = stream.last_ts
                meas = stream.last_meas
            if seq != last_seq and ts > after_ts:
                last_seq = seq
                seen_frames += 1
                if meas is not None:
                    samples.append(meas)
                if len(samples) >= count or (seen_frames >= count + 6 and not samples):
                    break
            time.sleep(0.02)
        return samples

    import re as _re

    def _live_basket_near_abort() -> str:
        with stream.lock:
            ts = stream.last_ts
            m_live = stream.last_meas
        if m_live is not None and (time.monotonic() - ts) <= 0.8 and m_live.safety_depth_m <= 0.19:
            return f"live_safety_depth={m_live.safety_depth_m:.3f}m<=0.19m"
        return ""

    def _node_ok() -> bool:
        fn = getattr(node, "is_ok", None)
        return bool(fn()) if callable(fn) else True

    def _node_spin(timeout_sec: float = 0.04) -> None:
        fn = getattr(node, "spin_once", None)
        if callable(fn):
            fn(timeout_sec=timeout_sec)
        else:
            time.sleep(min(0.02, max(0.0, float(timeout_sec))))

    def _measure_forward_from(p0: tuple[float, float, float] | None) -> float:
        if p0 is None:
            return 0.0
        p1 = node.lookup_xyyaw("odom")
        if p1 is None:
            return 0.0
        return max(0.0, float(compute_projected_forward_m((p0[0], p0[1]), (p1[0], p1[1]), p0[2])))

    def _run_continuous_visual_dock(initial_meas: TargetMeasurement) -> tuple[str, TargetMeasurement, float]:
        """20Hz 连续视觉伺服：边平滑前进边实时纠偏航向，预留刹停惯性余量后停稳交静止帧精确收口。"""
        print(
            f"[RL 篮前连续伺服] 启动连续视觉靠近 (初始 near={initial_meas.near_depth_m:.3f}m, 偏角={initial_meas.bearing_deg:+.1f}°)",
            flush=True,
        )
        p0 = node.lookup_xyyaw("odom")
        min_seen_near = float(initial_meas.near_depth_m)
        last_good_meas = initial_meas
        last_seen_t = time.monotonic()
        last_log_t = 0.0
        servo_deadline = time.monotonic() + min(22.0, max(8.0, float(initial_meas.near_depth_m) / 0.10 + 5.0))
        while time.monotonic() < servo_deadline and _node_ok():
            if not node._check_rl_active_or_abort():
                return "ABORTED", last_good_meas, _measure_forward_from(p0)
            with stream.lock:
                ts = stream.last_ts
                m_cur = stream.last_meas
            now_m = time.monotonic()
            if m_cur is not None and (now_m - ts) <= 0.7:
                last_seen_t = now_m
                # 防镂空近壁掉深跳测远壁：连续逼近 <=0.50m 后深度突然反向跳大 >=0.14m，立刻刹停防撞篮
                if min_seen_near <= 0.50 and float(m_cur.near_depth_m) >= (min_seen_near + 0.14):
                    node.publish_vel(0.0, 0.0, 0.0)
                    node.stop_and_settle()
                    print(
                        f"[RL 篮前连续伺服-防跳深] 最小近沿={min_seen_near:.3f}m 突跳至 {m_cur.near_depth_m:.3f}m -> 立即停稳防撞篮",
                        flush=True,
                    )
                    return "SAFETY_STOP", last_good_meas, _measure_forward_from(p0)
                if float(m_cur.near_depth_m) < min_seen_near:
                    min_seen_near = float(m_cur.near_depth_m)
                last_good_meas = m_cur
                st_cmd, vx, wz, why = compute_continuous_basket_servo_cmd(
                    m_cur.near_depth_m,
                    m_cur.safety_depth_m,
                    m_cur.bearing_deg,
                    stop_depth_m=stop_depth_m,
                    lead_margin_m=0.055,
                    target_bearing_deg=max(float(args.stop_bearing), 8.5),
                )
                if st_cmd in ("REACHED", "SAFETY_STOP"):
                    node.publish_vel(0.0, 0.0, 0.0)
                    node.stop_and_settle()
                    print(f"[RL 篮前连续伺服] {why}", flush=True)
                    return st_cmd, m_cur, _measure_forward_from(p0)
                if st_cmd == "NEED_TURN":
                    node.publish_vel(0.0, 0.0, 0.0)
                    node.stop_and_settle()
                    print(f"[RL 篮前连续伺服] {why}", flush=True)
                    return "HANDOFF_DISCRETE", m_cur, _measure_forward_from(p0)
                node.publish_vel(vx, 0.0, wz)
                if (now_m - last_log_t) >= 0.8:
                    last_log_t = now_m
                    print(
                        f"[RL 篮前连续伺服] near={m_cur.near_depth_m:.3f}m 偏角={m_cur.bearing_deg:+.1f}° "
                        f"指令=(vx={vx:.2f}m/s, wz={wz:+.2f}rad/s)",
                        flush=True,
                    )
            else:
                if (now_m - last_seen_t) > 0.85:
                    node.publish_vel(0.0, 0.0, 0.0)
                    node.stop_and_settle()
                    print("[RL 篮前连续伺服] 连续 0.85s 未见黄篮，安全停稳交回离散对准", flush=True)
                    return "HANDOFF_DISCRETE", last_good_meas, _measure_forward_from(p0)
                node.publish_vel(0.0, 0.0, 0.0)
            # 额外位移硬封顶：连续伺服总前移不超过初始距离 - stop_depth + 0.12m，绝不无限前冲
            if p0 is not None:
                prog_m = _measure_forward_from(p0)
                if prog_m >= max(0.25, float(initial_meas.near_depth_m) - stop_depth_m + 0.12):
                    node.publish_vel(0.0, 0.0, 0.0)
                    node.stop_and_settle()
                    print(f"[RL 篮前连续伺服] 已达安全位移上限 ({prog_m:.2f}m)，停稳复核", flush=True)
                    return "HANDOFF_DISCRETE", last_good_meas, prog_m
            _node_spin(timeout_sec=0.04)
        node.publish_vel(0.0, 0.0, 0.0)
        node.stop_and_settle()
        return "HANDOFF_DISCRETE", last_good_meas, _measure_forward_from(p0)

    stream.start()
    started = time.monotonic()
    map_turn_attempted = False
    continuous_servo_done = False
    search_steps = (35.0, -70.0, -55.0, -55.0, -55.0, -55.0, -55.0)
    search_idx = 0
    last_fwd_prev_near: float | None = None
    last_fwd_actual_m: float = 0.0
    try:
        node.stop_and_settle()
        for r_idx in range(1, cfg.max_rounds + 1):
            if (time.monotonic() - started) > cfg.max_runtime_s:
                print("RL DOCK ERROR: runtime budget exceeded", file=sys.stderr, flush=True)
                return 5
            samples = collect_basket_samples(count=2, timeout_s=2.6)
            meas = aggregate_static_measurements(samples)
            if meas is not None:
                guard_kind, creep_m = evaluate_dock_near_drop_guard(
                    last_fwd_prev_near, last_fwd_actual_m, meas.near_depth_m, meas.bearing_deg
                )
                if guard_kind == "STOP_CONVERGED":
                    print(
                        f"[RL 篮前精停-护栏] 近壁掉深跳测远壁: prev={last_fwd_prev_near:.3f}m "
                        f"fwd={last_fwd_actual_m:.3f}m measured={meas.near_depth_m:.3f}m brg={meas.bearing_deg:+.1f}° -> 立即停靠防撞篮",
                        flush=True,
                    )
                    print("RL DOCK CONVERGED OK", flush=True)
                    return 0
                if guard_kind == "CREEP_AND_CONVERGE":
                    print(
                        f"[RL 篮前精停-护栏] 中近距跳测远壁: prev={last_fwd_prev_near:.3f}m "
                        f"fwd={last_fwd_actual_m:.3f}m measured={meas.near_depth_m:.3f}m -> 限幅微补 +{creep_m:.3f}m 后停靠",
                        flush=True,
                    )
                    if creep_m > 0.01:
                        ok_c, msg_c = node.execute_forward_m(creep_m, timeout_s=10.0, abort_fn=_live_basket_near_abort)
                        print(f"[RL 篮前精停-微补] ok={ok_c} ({msg_c})", flush=True)
                        if not ok_c:
                            return 6
                    print("RL DOCK CONVERGED OK", flush=True)
                    return 0

                # 中远段（距篮 > stop_depth + 0.10m 且偏角 <= 22°）启用一次连续视觉伺服平滑巡航到位；
                # 刹停后强制走下一轮静止新鲜帧复核 DONE 与 final_step，彻底避免运动帧延迟叠加刹停惯性过冲。
                if (
                    not continuous_servo_done
                    and abs(meas.bearing_deg) <= 22.0
                    and meas.near_depth_m > (stop_depth_m + 0.10)
                ):
                    continuous_servo_done = True
                    search_idx = 0
                    c_status, c_meas, actual_servo_m = _run_continuous_visual_dock(meas)
                    if c_status == "ABORTED":
                        return 6
                    if c_status == "SAFETY_STOP":
                        print("RL DOCK CONVERGED OK", flush=True)
                        return 0
                    last_fwd_prev_near = meas.near_depth_m
                    last_fwd_actual_m = max(actual_servo_m, max(0.0, meas.near_depth_m - c_meas.near_depth_m))
                    continue

            action = plan_next_look_move_action(meas, cfg)
            print(
                f"[RL 篮前精停 {r_idx}/{cfg.max_rounds}] "
                + (
                    f"近沿={meas.near_depth_m:.3f}m 偏角={meas.bearing_deg:+.1f}° 贴边={meas.is_fragment}"
                    if meas
                    else "未检出黄篮"
                )
                + f" -> {action.kind}({action.value:+.3f}) ({action.reason})",
                flush=True,
            )
            if action.kind == "DONE":
                assert meas is not None
                final_step = compute_final_blind_advance_m(
                    meas.near_depth_m,
                    stop_depth_m,
                    float(args.final_advance_m),
                    lock_rebound_comp_m=0.0,
                )
                if final_step > 0.005:
                    print(f"[RL DOCK FINAL ADVANCE] +{final_step:.3f}m", flush=True)
                    ok_f, msg_f = node.execute_forward_m(final_step, timeout_s=14.0, abort_fn=_live_basket_near_abort)
                    print(f"[RL DOCK FINAL RESULT] ok={ok_f} ({msg_f})", flush=True)
                    if not ok_f:
                        return 6
                print("RL DOCK CONVERGED OK", flush=True)
                return 0
            if action.kind == "BLOCKED":
                print(f"RL DOCK BLOCKED: {action.reason}", file=sys.stderr, flush=True)
                return 6
            if action.kind == "TURN":
                search_idx = 0
                last_fwd_prev_near = None
                last_fwd_actual_m = 0.0
                ok, msg = node.execute_turn_deg(action.value)
            elif action.kind == "FORWARD":
                search_idx = 0
                prev_near = meas.near_depth_m if meas is not None else None
                ok, msg = node.execute_forward_m(action.value, abort_fn=_live_basket_near_abort)
                if ok and prev_near is not None:
                    m_act = _re.search(r"actual=([0-9.]+)", str(msg))
                    last_fwd_prev_near = prev_near
                    last_fwd_actual_m = float(m_act.group(1)) if m_act else float(action.value)
                else:
                    last_fwd_prev_near = None
                    last_fwd_actual_m = 0.0
            elif action.kind == "REVERSE":
                search_idx = 0
                last_fwd_prev_near = None
                last_fwd_actual_m = 0.0
                ok, msg = node.execute_reverse_m(action.value)
            elif action.kind == "SEARCH":
                last_fwd_prev_near = None
                last_fwd_actual_m = 0.0
                if not map_turn_attempted:
                    map_turn_attempted = True
                    pose = node.wait_xyyaw("map", timeout_s=5.0)
                    if pose is not None:
                        err_deg = math.degrees(
                            normalize_angle_rad(compute_target_yaw_to_basket((pose[0], pose[1]), (zone.center_x_m, zone.center_y_m)) - pose[2])
                        )
                        if abs(err_deg) > 10.0:
                            ok, msg = node.execute_turn_deg(clamp(err_deg, -110.0, 110.0))
                            print(f"[RL DOCK MAP-AIM] {msg}", flush=True)
                            if not ok:
                                return 6
                            continue
                step_deg = search_steps[min(search_idx, len(search_steps) - 1)]
                search_idx += 1
                ok, msg = node.execute_turn_deg(step_deg)
            else:
                return 6
            print(f"[RL DOCK EXEC] ok={ok} ({msg})", flush=True)
            if not ok:
                return 6
        print("RL DOCK ERROR: did not converge within max_rounds", file=sys.stderr, flush=True)
        return 7
    finally:
        node.stop_and_settle(timeout_s=1.0)
        try:
            stream.stop()
        except Exception:
            pass


def _run_direct_return_basket(node, args: argparse.Namespace) -> int:
    """统一四阶段返篮主入口（委托给 BasketReturnController，全程复用单路 RGB-D 闭环）。

    若直线路径存在静态障碍或途中遭遇未知动态障碍，返回专用退出码 20，由外层按需回退 Nav2 绕行至捕获弧。
    """
    from basket_return_controller import BasketReturnController, load_return_config_from_yaml
    from open_trash.spatial_trash_memory import DEFAULT_MAP_YAML, OccupancyMapClearance

    map_yaml = Path(args.map_yaml) if getattr(args, "map_yaml", None) else DEFAULT_MAP_YAML
    if not map_yaml.is_file():
        print(f"[RL 统一返篮] 静态地图不存在 ({map_yaml})，回退 Nav2 (code=20)", flush=True)
        return 20
    try:
        occ_map = OccupancyMapClearance(map_yaml)
    except Exception as exc:
        print(f"[RL 统一返篮] 加载地图净空图失败 ({exc})，回退 Nav2 (code=20)", flush=True)
        return 20

    cfg = load_return_config_from_yaml(
        Path(args.config),
        stop_depth_m=float(args.stop_depth),
        final_advance_m=float(args.final_advance_m),
        stop_bearing_deg=float(args.stop_bearing),
        max_runtime_s=float(args.max_runtime),
    )
    ctrl = BasketReturnController(
        node,
        cfg,
        occ_map=occ_map,
        host=str(args.host),
        port=int(args.port),
        cam_timeout_s=float(args.timeout),
    )
    return ctrl.run(start_phase="auto")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--mode",
        choices=("back-off", "scan360", "approach", "face-point", "face-basket", "dock-basket", "direct-return-basket"),
        required=True,
    )
    p.add_argument("--execute", action="store_true")
    p.add_argument("--confirm", default="")
    p.add_argument("--state-file", type=Path, default=DEFAULT_RL_STATE_PATH)
    # object / back-off / scan360 args
    p.add_argument("--distance-m", type=float, default=0.30)
    p.add_argument("--classes", default="plastic bottle")
    p.add_argument("--target-class", default="open_target")
    p.add_argument("--fallback-class", default="", help="当锁过滤未命中 target-class 时的安全回退类别名（仍受 map 黄篮/边界门禁约束）")
    p.add_argument("--initial-label", default="", help="巡检初始发现类别（含 unknown object，用于 0.60m 近距细看定类与纠偏）")
    p.add_argument("--semantic-classes", default="", help="允许的正样本语义词表 CSV（用于 0.60m 近距细看门禁）")
    p.add_argument("--detector-state-file", type=Path, default=None)
    p.add_argument("--lock-file", type=Path, default=None, help="approach_lock.json 路径，用于在每次转向/前进后同步更新锚点")
    p.add_argument("--result-file", type=Path, default=None)
    p.add_argument("--mission-yaml", type=Path, default=DEFAULT_MISSION_YAML)
    p.add_argument("--final-body-x", type=float, default=0.300)
    p.add_argument("--hint-body-x", type=float, default=None)
    p.add_argument("--hint-body-y", type=float, default=None)
    p.add_argument("--scan-step-deg", type=float, default=30.0)
    p.add_argument("--scan-max-steps", type=int, default=0)
    p.add_argument("--scan-dwell-s", type=float, default=1.2)
    p.add_argument("--scan-consecutive", type=int, default=2)
    p.add_argument("--exclude-file", type=Path, default=None, help="scan360 屏蔽已抓/已跳过 map 坐标 JSON 文件")
    p.add_argument("--exclude-radius-m", type=float, default=0.28)
    # face-basket / dock-basket / direct-return-basket args
    p.add_argument("--config", type=Path, default=DEFAULT_MISSION_YAML)
    p.add_argument("--map-yaml", type=Path, default=None)
    p.add_argument("--host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.117"))
    p.add_argument("--port", type=int, default=5601)
    p.add_argument("--timeout", type=float, default=2.0)
    p.add_argument("--target-x", type=float, default=0.0)
    p.add_argument("--target-y", type=float, default=0.0)
    p.add_argument("--skip-if-within-deg", type=float, default=40.0)
    p.add_argument("--yaw-tolerance-deg", type=float, default=22.0)
    p.add_argument("--stop-depth", type=float, default=0.30)
    p.add_argument("--final-advance-m", type=float, default=0.10)
    p.add_argument("--stop-bearing", type=float, default=7.0)
    p.add_argument("--max-runtime", type=float, default=75.0)
    return p.parse_args()


def _expected_confirm(mode: str) -> str:
    if mode == "face-basket":
        return "FACE_BASKET_TURN"
    if mode in ("dock-basket", "direct-return-basket"):
        return "AUTONOMOUS_BASKET_DOCK"
    return "GO2_OBJECT_LOOK_MOVE"


def main() -> int:
    args = parse_args()
    profile = RlServoProfile()
    if not args.execute:
        print(
            f"RL CHASSIS DRY-RUN: mode={args.mode} fwd={profile.forward_speed_mps:.2f}m/s "
            f"lead={profile.forward_stop_lead_m:.3f}m turn={profile.turn_speed_rps:.2f}rad/s",
            flush=True,
        )
        return 0

    need_confirm = _expected_confirm(args.mode)
    if args.confirm != need_confirm:
        print(f"Refusing live RL motion: --confirm {need_confirm} is required.", file=sys.stderr, flush=True)
        return 2

    if args.mode in ("scan360", "approach") and args.detector_state_file is None:
        print("ERROR: scan360/approach requires --detector-state-file", file=sys.stderr, flush=True)
        return 2

    import rclpy

    rclpy.init()
    node = _create_rl_motion_node(profile, args.state_file)
    try:
        if not node.wait_ready(6.0):
            print("ERROR: RL bridge not RL_ACTIVE or odom->base TF unavailable", file=sys.stderr, flush=True)
            return 3

        if args.mode == "back-off":
            def _rear_guard() -> str:
                rd = node.rear_lidar_min_m(max_age_s=0.8)
                if rd is not None and float(rd) <= 0.35:
                    return f"后向激光近障({rd:.2f}m<=0.35m)"
                return ""

            ok, msg = node.execute_reverse_m(float(args.distance_m), abort_fn=_rear_guard)
            print(f"RL BACK-OFF RESULT: ok={ok} ({msg})", flush=True)
            if args.result_file:
                atomic_write_json(args.result_file, {"ok": ok, "mode": "back-off", "detail": msg})
            return 0 if ok else 4

        if args.mode == "scan360":
            site_cfg = load_patrol_site_config(args.mission_yaml) if args.mission_yaml else None
            allowed = {c.strip() for c in str(args.classes).split(",") if c.strip()}
            excluded_xy: list[tuple[float, float]] = []
            if args.exclude_file is not None and Path(args.exclude_file).is_file():
                try:
                    edoc = json.loads(Path(args.exclude_file).read_text(encoding="utf-8"))
                    for pt in (edoc.get("excluded_map_xy") or []):
                        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                            excluded_xy.append((float(pt[0]), float(pt[1])))
                except Exception:
                    excluded_xy = []
            auto_steps = max(1, int(math.ceil(360.0 / max(15.0, float(args.scan_step_deg)))))
            steps = int(args.scan_max_steps) if int(args.scan_max_steps) > 0 else auto_steps
            for idx in range(steps):
                if idx > 0:
                    ok, tmsg = node.execute_turn_deg(float(args.scan_step_deg))
                    print(f"[RL SCAN360 step {idx}/{steps}] {tmsg}", flush=True)
                    if not ok:
                        return 4
                hit = node.sample_static_object(
                    args.detector_state_file,
                    allowed,
                    site_cfg=site_cfg,
                    excluded_map_xy=excluded_xy,
                    exclude_radius_m=float(args.exclude_radius_m),
                    duration_s=float(args.scan_dwell_s),
                    min_frames=int(args.scan_consecutive),
                )
                if hit is not None:
                    mp = node.lookup_xyyaw("map")
                    map_xy = None
                    if mp is not None:
                        ox = mp[0] + math.cos(mp[2]) * hit.body_x_m - math.sin(mp[2]) * hit.body_y_m
                        oy = mp[1] + math.sin(mp[2]) * hit.body_x_m + math.cos(mp[2]) * hit.body_y_m
                        map_xy = [round(float(ox), 4), round(float(oy), 4)]
                    doc = {
                        "ok": True,
                        "found": True,
                        "class_name": hit.class_name,
                        "body_x_m": hit.body_x_m,
                        "body_y_m": hit.body_y_m,
                        "bearing_deg": hit.bearing_deg,
                        "depth_m": hit.depth_m,
                        "map_xy": map_xy,
                    }
                    if args.result_file:
                        atomic_write_json(args.result_file, doc)
                    print(f"RL SCAN360 FOUND: {doc}", flush=True)
                    return 0
            return 4

        if args.mode == "approach":
            site_cfg = load_patrol_site_config(args.mission_yaml) if args.mission_yaml else None
            cfg = ObjectApproachConfig(final_body_x_m=float(args.final_body_x), lock_rebound_comp_m=0.0)
            allowed = {str(args.target_class).strip()}
            fb_classes = {c.strip() for c in str(args.fallback_class).split(",") if c.strip()}
            initial_label = str(args.initial_label or args.fallback_class or "").strip()
            semantic_classes = {
                c.strip()
                for c in str(args.semantic_classes or "").split(",")
                if c.strip() and c.strip().lower() not in ("unknown object", "unknown_object")
            }
            started = time.monotonic()
            last_bearing: float | None = None
            hint_bx: float | None = float(args.hint_body_x) if args.hint_body_x is not None else None
            hint_by: float | None = float(args.hint_body_y) if args.hint_body_y is not None else None
            miss_streak = 0
            near_backed = False
            blocked_streak = 0
            center_recheck_used = False

            def _sample_close_range_semantic(anchor_x: float, anchor_y: float, duration_s: float = 1.15) -> list[tuple[str, float]]:
                """在 0.55~0.80m 清晰正视锚点原地静止细看 1.15s，采集该 3D 位置附近的所有正样本语义检出。"""
                out_samples: list[tuple[str, float]] = []
                st0 = read_detector_state(args.detector_state_file, max_age_s=2.0)
                if st0 and (time.time() - float(st0.get("wall_s", 0.0))) <= 0.40:
                    last_seq_loc = max(0, int(st0.get("seq", 0)) - 1)
                else:
                    last_seq_loc = int(st0.get("seq", 0)) if st0 else 0
                end_t = time.monotonic() + float(duration_s)
                frames_seen = 0
                while time.monotonic() < end_t and node.is_ok():
                    node.spin_once(0.03)
                    st_c = read_detector_state(args.detector_state_file, max_age_s=2.0)
                    if st_c is None:
                        continue
                    seq_c = int(st_c.get("seq", 0))
                    if seq_c <= last_seq_loc:
                        continue
                    last_seq_loc = seq_c
                    frames_seen += 1
                    best_d_loc = 0.30
                    best_pair: tuple[str, float] | None = None
                    for od in (st_c.get("open_detections") or []):
                        olbl = str(od.get("label") or "").strip()
                        if not olbl or olbl.lower() in ("unknown object", "unknown_object"):
                            continue
                        if semantic_classes and olbl not in semantic_classes:
                            continue
                        xyz = od.get("body_xyz")
                        if not isinstance(xyz, (list, tuple)) or len(xyz) < 2:
                            continue
                        d_loc = math.hypot(float(xyz[0]) - float(anchor_x), float(xyz[1]) - float(anchor_y))
                        if d_loc <= best_d_loc:
                            best_d_loc = d_loc
                            best_pair = (olbl, float(od.get("confidence", 0.5)))
                    if best_pair is not None:
                        out_samples.append(best_pair)
                        if len(out_samples) >= 3:
                            break
                    elif frames_seen >= 4 and not out_samples:
                        # 连续 4 帧新鲜静止帧全无语义，继续等满窗口避免低帧率漏判
                        pass
                return out_samples

            def _approach_fwd_guard() -> str:
                return should_abort_object_approach_motion(
                    "forward",
                    node.lookup_xyyaw("map"),
                    site_cfg,
                    front_lidar_m=node.front_lidar_min_m(max_age_s=0.8),
                )

            def _approach_rev_guard() -> str:
                return should_abort_object_approach_motion(
                    "reverse",
                    node.lookup_xyyaw("map"),
                    site_cfg,
                    rear_lidar_m=node.rear_lidar_min_m(max_age_s=0.8),
                )

            for r_idx in range(1, cfg.max_rounds + 1):
                if (time.monotonic() - started) > cfg.max_runtime_s:
                    print("RL APPROACH ERROR: runtime exceeded", file=sys.stderr, flush=True)
                    return 5
                meas = node.sample_static_object(
                    args.detector_state_file,
                    allowed,
                    fallback_classes=fb_classes,
                    site_cfg=site_cfg,
                    duration_s=1.4,
                    min_frames=2,
                )
                # 防正前方偶发单帧抖动触发大甩头：刚对正目标 (|预测偏角|<=10°) 且首次未检出时，先原地静帧重核 1 次再决定是否扇扫
                if meas is None and miss_streak == 0 and not center_recheck_used:
                    pred_brg = compute_updated_bearing_after_motion(hint_bx, hint_by)
                    if pred_brg is not None and abs(pred_brg) <= 10.0:
                        center_recheck_used = True
                        print(
                            f"[RL 靠近-正中原地复核] 预测目标就在正前方 (偏角={pred_brg:+.1f}°)，"
                            "先原地补采 0.9s 避免盲目甩头丢目标...",
                            flush=True,
                        )
                        meas = node.sample_static_object(
                            args.detector_state_file,
                            allowed,
                            fallback_classes=fb_classes,
                            site_cfg=site_cfg,
                            duration_s=0.9,
                            min_frames=1,
                        )
                if meas is not None:
                    last_bearing = meas.bearing_deg
                    hint_bx = meas.body_x_m
                    hint_by = meas.body_y_m
                    miss_streak = 0
                    center_recheck_used = False
                action = plan_next_object_action(
                    meas,
                    cfg,
                    last_bearing_deg=last_bearing,
                    hint_body_x_m=hint_bx,
                    hint_body_y_m=hint_by,
                    miss_streak=miss_streak,
                    near_hint_backed_off=near_backed,
                )
                if meas is None:
                    if action.kind == "REVERSE":
                        near_backed = True
                    elif action.kind == "SEARCH":
                        miss_streak += 1
                act_cn = {"TURN": "原地转向", "SEARCH": "扇扫搜寻", "FORWARD": "直线前进", "REVERSE": "温和后退", "DONE": "已到位准备收口"}.get(action.kind, action.kind)
                print(
                    f"[RL 靠近 {r_idx}/{cfg.max_rounds}] "
                    + (
                        f"前={meas.body_x_m:.3f}m 左={meas.body_y_m:+.3f}m 偏角={meas.bearing_deg:+.1f}°"
                        if meas
                        else "未检出目标"
                    )
                    + f" -> {act_cn}({action.value:+.3f}) ({action.reason})",
                    flush=True,
                )
                if action.kind == "DONE":
                    assert meas is not None
                    # 0.55~0.80m 清晰正视锚点执行近距细看定类与纠偏（把远距错判或深度未知物精准定性；非垃圾杂物直接拒抓）
                    sem_samples = _sample_close_range_semantic(meas.body_x_m, meas.body_y_m, duration_s=1.15)
                    dec_cls, verified_lbl, why_cls = select_close_range_verified_label(
                        sem_samples,
                        initial_label=initial_label,
                        semantic_classes=semantic_classes,
                    )
                    # 若纯深度未知物在锚点外沿 (>0.66m) 尚未看清类别，先凑近至 ~0.58m 贴脸复看 1 次再决定是否拒抓
                    if dec_cls == "REJECT_NON_TRASH" and meas.body_x_m > 0.66:
                        step_closer = clamp(meas.body_x_m - 0.58, 0.05, 0.22)
                        print(
                            f"[近距细看凑近] 深度目标当前在 {meas.body_x_m:.2f}m 尚未出语义，"
                            f"温和前进 +{step_closer:.2f}m 至 ~0.58m 贴脸复看 1 次...",
                            flush=True,
                        )
                        ok_cl, msg_cl = node.execute_forward_m(step_closer, timeout_s=10.0, abort_fn=_approach_fwd_guard)
                        if ok_cl:
                            import re as _re_cl
                            m_cl = _re_cl.search(r"actual=([+-]?[0-9.]+)", str(msg_cl))
                            act_cl = float(m_cl.group(1)) if m_cl else step_closer
                            sync_approach_lock_file(args.lock_file, delta_forward_m=act_cl)
                            new_bx = max(0.35, meas.body_x_m - act_cl)
                            meas = ObjectMeasurement(
                                meas.class_name, new_bx, meas.body_y_m, meas.bearing_deg, meas.confidence, new_bx
                            )
                            sem_samples = _sample_close_range_semantic(meas.body_x_m, meas.body_y_m, duration_s=1.15)
                            dec_cls, verified_lbl, why_cls = select_close_range_verified_label(
                                sem_samples,
                                initial_label=initial_label,
                                semantic_classes=semantic_classes,
                            )

                    print(f"[近距细看定类] {why_cls}", flush=True)
                    if dec_cls == "REJECT_NON_TRASH":
                        rej_map_xy = None
                        mp_rej = node.lookup_xyyaw("map")
                        if mp_rej is not None:
                            rx_m = mp_rej[0] + math.cos(mp_rej[2]) * meas.body_x_m - math.sin(mp_rej[2]) * meas.body_y_m
                            ry_m = mp_rej[1] + math.sin(mp_rej[2]) * meas.body_x_m + math.cos(mp_rej[2]) * meas.body_y_m
                            rej_map_xy = [round(float(rx_m), 4), round(float(ry_m), 4)]
                        if args.result_file:
                            atomic_write_json(
                                args.result_file,
                                {
                                    "ok": False,
                                    "mode": "approach",
                                    "rejected_non_trash": True,
                                    "reason": why_cls,
                                    "anchor_body_x_m": meas.body_x_m,
                                    "anchor_body_y_m": meas.body_y_m,
                                    "rejected_map_xy": rej_map_xy,
                                },
                            )
                        return 6

                    final_adv = compute_object_final_advance_m(meas.body_x_m, cfg)
                    if final_adv > 0.005:
                        print(f"[RL 靠近-终段微进] +{final_adv:.3f}m", flush=True)
                        ok_f, msg_f = node.execute_forward_m(final_adv, timeout_s=15.0, abort_fn=_approach_fwd_guard)
                        print(f"[RL 靠近-终段结果] ok={ok_f} ({msg_f})", flush=True)
                        if not ok_f:
                            return 4
                    if args.result_file:
                        atomic_write_json(
                            args.result_file,
                            {
                                "ok": True,
                                "mode": "approach",
                                "anchor_body_x_m": meas.body_x_m,
                                "anchor_body_y_m": meas.body_y_m,
                                "final_advance_m": final_adv,
                                "initial_label": initial_label,
                                "verified_label": verified_lbl,
                                "close_verify_decision": dec_cls,
                            },
                        )
                    return 0
                import re as _re_app
                if action.kind == "TURN" or action.kind == "SEARCH":
                    ok, msg = node.execute_turn_deg(action.value)
                    if ok:
                        m_y = _re_app.search(r"actual=([+-]?[0-9.]+)", str(msg))
                        actual_yaw = float(m_y.group(1)) if m_y else float(action.value)
                        new_xy = sync_approach_lock_file(args.lock_file, delta_yaw_deg=actual_yaw)
                        if hint_bx is not None and hint_by is not None:
                            hint_bx, hint_by = transform_body_point_after_motion(hint_bx, hint_by, delta_yaw_deg=actual_yaw)
                            last_bearing = compute_updated_bearing_after_motion(hint_bx, hint_by)
                        elif last_bearing is not None:
                            last_bearing = float(last_bearing) + float(actual_yaw)
                        if new_xy is not None:
                            print(f"[RL 靠近-锚点同步] 转向 {actual_yaw:+.1f}° -> 新锚点(前={new_xy[0]:.2f}m, 左={new_xy[1]:+.2f}m)", flush=True)
                elif action.kind == "FORWARD":
                    ok, msg = node.execute_forward_m(action.value, abort_fn=_approach_fwd_guard)
                    if ok:
                        m_f = _re_app.search(r"actual=([+-]?[0-9.]+)", str(msg))
                        actual_fwd = float(m_f.group(1)) if m_f else float(action.value)
                        sync_approach_lock_file(args.lock_file, delta_forward_m=actual_fwd)
                        if hint_bx is not None and hint_by is not None:
                            hint_bx, hint_by = transform_body_point_after_motion(hint_bx, hint_by, delta_forward_m=actual_fwd)
                            last_bearing = compute_updated_bearing_after_motion(hint_bx, hint_by)
                        dec, blocked_streak, why_b = evaluate_approach_blocked_progress(
                            "FORWARD", actual_fwd, "[early_stop=" in str(msg), meas, blocked_streak
                        )
                        if dec == "ABORT_BLOCKED":
                            print(f"[RL 靠近-防空转退出] {why_b}", flush=True)
                            return 4
                elif action.kind == "REVERSE":
                    near_backed = True
                    ok, msg = node.execute_reverse_m(action.value, abort_fn=_approach_rev_guard)
                    if ok:
                        m_r = _re_app.search(r"actual=([+-]?[0-9.]+)", str(msg))
                        actual_rev = float(m_r.group(1)) if m_r else float(action.value)
                        sync_approach_lock_file(args.lock_file, delta_forward_m=-actual_rev)
                        if hint_bx is not None and hint_by is not None:
                            hint_bx, hint_by = transform_body_point_after_motion(hint_bx, hint_by, delta_forward_m=-actual_rev)
                            last_bearing = compute_updated_bearing_after_motion(hint_bx, hint_by)
                        dec, blocked_streak, why_b = evaluate_approach_blocked_progress(
                            "REVERSE", actual_rev, "[early_stop=" in str(msg), meas, blocked_streak
                        )
                        if dec == "ACCEPT_AS_DONE":
                            print(f"[RL 靠近-原地就位] {why_b}", flush=True)
                            if args.result_file and meas is not None:
                                sem_samples = _sample_close_range_semantic(meas.body_x_m, meas.body_y_m, duration_s=0.9)
                                dec_cls, verified_lbl, why_cls = select_close_range_verified_label(
                                    sem_samples,
                                    initial_label=initial_label,
                                    semantic_classes=semantic_classes,
                                )
                                print(f"[近距细看定类] {why_cls}", flush=True)
                                if dec_cls == "REJECT_NON_TRASH":
                                    atomic_write_json(
                                        args.result_file,
                                        {
                                            "ok": False,
                                            "mode": "approach",
                                            "rejected_non_trash": True,
                                            "reason": why_cls,
                                        },
                                    )
                                    return 6
                                atomic_write_json(
                                    args.result_file,
                                    {
                                        "ok": True,
                                        "mode": "approach",
                                        "anchor_body_x_m": meas.body_x_m,
                                        "anchor_body_y_m": meas.body_y_m,
                                        "final_advance_m": 0.0,
                                        "initial_label": initial_label,
                                        "verified_label": verified_lbl,
                                        "close_verify_decision": dec_cls,
                                    },
                                )
                            return 0
                        if dec == "ABORT_BLOCKED":
                            print(f"[RL 靠近-防空转退出] {why_b}", flush=True)
                            return 4
                else:
                    return 4
                print(f"[RL 靠近-执行] ok={ok} ({msg})", flush=True)
                if not ok:
                    return 4
            return 4

        if args.mode == "face-point":
            return _run_face_point(node, args.target_x, args.target_y, args.skip_if_within_deg, args.yaw_tolerance_deg)

        if args.mode == "face-basket":
            return _run_face_basket(node, args)

        if args.mode == "dock-basket":
            return _run_dock_basket(node, args)

        if args.mode == "direct-return-basket":
            return _run_direct_return_basket(node, args)

        return 2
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
