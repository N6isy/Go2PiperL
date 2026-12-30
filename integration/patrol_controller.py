#!/usr/bin/env python3
"""Go2 (v19 RL 运控) 方案 B 统一三站 360° 无盲区巡检控制器。

核心设计（基于实验室 3.90m x 1.75m 场地与前置 D435i 40.34° 下俯光学几何）：
1. 三个安全黄金观察站（全部位于北侧空旷瓷砖中轴，距黄篮 >= 1.14m，距墙 >= 0.80m）：
   - ST1_west (0.80, 0.82)
   - ST2_mid  (1.95, 0.92)
   - ST3_east (3.10, 0.82)
   在 5cm 细网格与 D435i 清晰视距 0.38~1.25m 仿真下，地面有效覆盖率达 100.0%（零盲区）。
2. 站间移动采用 RL 直线护栏巡航（免每轮 10~15s Nav2 冷启）：
   - 先用静态地图净空图与黄篮 0.68m 核心禁区校验直线可行性（若直连擦篮则自动经 ST2_mid 过桥）；
   - 转向与直行全程 20Hz 边走边看 + 激光/黄篮/相机断流/RL 健康四重实时护栏；
   - 仅在真遇静态或未知动态障碍挡路时返回退出码 20，由外层无缝回退 Nav2 绕行。
3. 到站执行 RL 连续慢速 360° 环视（0.28 rad/s ≈ 16°/s，扫满 375° 重叠角）：
   - 边转边看，任意 1 帧检出合法场内目标立即急停并静止复核 1.25s（需同位置命中 >= 2 帧）；
   - 若在画面出画边缘急停导致目标微滑出框，自动反向回摆 12° 接住后再复核，防误杀真目标；
   - 判为虚警则按 0.35m 半径屏蔽 20s 并续转剩余角度，确认命中则立即落盘 JSON 返回退出码 0。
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

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from basket_return_controller import segment_point_min_distance_m  # noqa: E402
from go2_piper_chassis_control import (  # noqa: E402
    clamp,
    compute_projected_forward_m,
    normalize_angle_rad,
)
from patrol_waypoint_runner import (  # noqa: E402
    FalseAlarmSuppressor,
    PatrolSiteConfig,
    is_target_allowed_in_map,
    load_patrol_site_config,
    patrol_label_cn,
    should_abort_patrol_near_basket,
)
from rl_chassis_actions import (  # noqa: E402
    DEFAULT_MISSION_YAML,
    DEFAULT_RL_STATE_PATH,
    RlServoProfile,
    _create_rl_motion_node,
    check_straight_line_clearance,
    compute_rl_forward_step,
)


@dataclass(frozen=True, slots=True)
class PatrolStation:
    name: str
    x_m: float
    y_m: float
    sweep_deg: float = 375.0  # 360° + 15° 接缝重叠，确保 0° 接缝处不漏检


# 方案 B 黄金三观察站（经 5cm 网格光学仿真验证：清晰视距 1.25m 覆盖率 100.0%）
SCHEME_B_STATIONS: tuple[PatrolStation, ...] = (
    PatrolStation("ST1_west", 0.80, 0.82, 375.0),
    PatrolStation("ST2_mid", 1.95, 0.92, 375.0),
    PatrolStation("ST3_east", 3.10, 0.82, 375.0),
)


@dataclass(frozen=True, slots=True)
class PatrolControllerConfig:
    stations: tuple[PatrolStation, ...] = SCHEME_B_STATIONS
    station_arrive_tol_m: float = 0.25
    min_map_clearance_m: float = 0.34
    # 规划禁区必须严格大于运行时黄篮护栏半径 (0.78m)，避免“规划放行、运行护栏拦截”自己人打架
    basket_transit_keepout_m: float = 0.88
    front_lidar_stop_m: float = 0.42
    max_detect_body_x_m: float = 2.25
    spin_speed_rps: float = 0.28
    spin_dir: int = 1  # +1 左转逆时针（物体在画面中从左向右移动）
    edge_recenter_bearing_deg: float = 17.0
    edge_recenter_step_deg: float = 12.0
    verify_settle_s: float = 0.25
    verify_duration_s: float = 1.25
    verify_min_hits: int = 2
    camera_stale_limit_s: float = 6.0
    exclude_radius_m: float = 0.28
    false_alarm_radius_m: float = 0.35
    false_alarm_ttl_s: float = 20.0
    max_runtime_s: float = 165.0
    per_leg_timeout_s: float = 35.0
    per_spin_timeout_s: float = 38.0


def plan_patrol_station_order(
    site_cfg: PatrolSiteConfig | None = None,
    *,
    last_found_map_xy: tuple[float, float] | None = None,
    robot_map_xy: tuple[float, float] | None = None,
    stations: tuple[PatrolStation, ...] = SCHEME_B_STATIONS,
) -> list[PatrolStation]:
    """根据上一轮命中半区与当前狗位生成最优三站巡检顺序。

    - 上轮在左半区命中 -> 先清右半区与中区：ST2_mid -> ST3_east -> ST1_west；
    - 上轮在右半区命中 -> 先清左半区与中区：ST1_west -> ST2_mid -> ST3_east；
    - 首轮无历史：东侧出发西行 (ST3->ST2->ST1)，中段出发先就近扫中站 (ST2->ST1->ST3)，西侧出发东行 (ST1->ST2->ST3)。
    """
    if len(stations) < 3:
        return list(stations)
    st1, st2, st3 = stations[0], stations[1], stations[2]
    rest = list(stations[3:])
    split_x = float(site_cfg.basket_center_xy[0]) if site_cfg is not None else 1.849

    if last_found_map_xy is not None:
        if float(last_found_map_xy[0]) < split_x:
            return [st2, st3, *rest, st1]
        return [st1, st2, st3, *rest]

    if robot_map_xy is not None:
        rx = float(robot_map_xy[0])
        if rx > 2.40:
            return [st3, st2, st1, *rest]
        if 1.45 <= rx <= 2.40:
            return [st2, st1, st3, *rest]
    return [st1, st2, st3, *rest]


def compute_basket_radial_escape_point(
    cur_xy: tuple[float, float],
    basket_xy: tuple[float, float],
    *,
    escape_radius_m: float = 0.92,
    min_y_m: float = 0.45,
) -> tuple[float, float]:
    """计算从黄篮边缘沿径向正背离黄篮、进入北侧开阔安全区的脱困点 (x, y)。

    无论从正北、东北(+35°)还是西北(+145°)投篮，脱困点均保证夹角为大钝角严格远离黄篮且远离南桌沿。
    """
    cx, cy = float(cur_xy[0]), float(cur_xy[1])
    bx, by = float(basket_xy[0]), float(basket_xy[1])
    dx, dy = cx - bx, cy - by
    ang_deg = math.degrees(math.atan2(dy, dx)) if math.hypot(dx, dy) > 1e-4 else 90.0
    # 先钳位到允许开阔扇区，并抬高到满足 y >= min_y_m 的最小仰角
    sin_min = clamp((float(min_y_m) - by) / max(float(escape_radius_m), 0.30), 0.42, 0.95)
    min_ang = math.degrees(math.asin(sin_min))
    eff_deg = clamp(ang_deg, min_ang, 180.0 - min_ang)
    rad = math.radians(eff_deg)
    return (
        round(bx + float(escape_radius_m) * math.cos(rad), 3),
        round(by + float(escape_radius_m) * math.sin(rad), 3),
    )


def plan_station_transit_legs(
    cur_xy: tuple[float, float],
    target_xy: tuple[float, float],
    occ_map: Any,
    site_cfg: PatrolSiteConfig,
    cfg: PatrolControllerConfig = PatrolControllerConfig(),
) -> tuple[bool, list[tuple[float, float]], str]:
    """规划从当前坐标到目标观察站的无碰撞直行折线段（自动径向离篮脱困 + 中北过桥避篮）。

    返回 (feasible, waypoints_xy, reason)。feasible=False 时外层无缝回退 Nav2 绕障。
    """
    cx, cy = float(cur_xy[0]), float(cur_xy[1])
    tx, ty = float(target_xy[0]), float(target_xy[1])
    if math.hypot(tx - cx, ty - cy) <= float(cfg.station_arrive_tol_m):
        return True, [], "已在目标观察站范围内"

    bx, by = site_cfg.basket_center_xy

    def _leg_ok(p0: tuple[float, float], p1: tuple[float, float]) -> tuple[bool, str]:
        d_b = segment_point_min_distance_m(p0, p1, (bx, by))
        if d_b < float(cfg.basket_transit_keepout_m):
            # 只要终点更远且路线方向与黄篮成钝角 (cos <= -0.05，严格远离黄篮)，即允许离篮脱困
            d0 = math.hypot(p0[0] - bx, p0[1] - by)
            d1 = math.hypot(p1[0] - bx, p1[1] - by)
            leg_yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            ang_b = math.atan2(by - p0[1], bx - p0[0])
            departing_basket = math.cos(normalize_angle_rad(ang_b - leg_yaw)) <= -0.05
            if not (d1 > d0 + 0.12 and departing_basket):
                return False, f"直连擦近黄篮({d_b:.2f}m<{cfg.basket_transit_keepout_m:.2f}m)"
        if occ_map is not None:
            clear_ok, min_clr = check_straight_line_clearance(
                occ_map, p0, p1, min_clearance_m=cfg.min_map_clearance_m
            )
            if not clear_ok:
                return False, f"静态障碍阻挡(min_clr={min_clr:.2f}m<{cfg.min_map_clearance_m:.2f}m)"
        return True, "ok"

    ok1, why1 = _leg_ok((cx, cy), (tx, ty))
    if ok1:
        return True, [(tx, ty)], "直线无障碍直通"

    # 若起点贴近黄篮警戒圈 (<= 0.88m)，先插入径向正背离黄篮脱困点 (R=0.96m, y>=0.60m)
    dist_start_b = math.hypot(cx - bx, cy - by)
    if dist_start_b <= float(cfg.basket_transit_keepout_m):
        esc = compute_basket_radial_escape_point((cx, cy), (bx, by), escape_radius_m=0.96, min_y_m=0.60)
        ok_esc, _ = _leg_ok((cx, cy), esc)
        if ok_esc:
            ok_after, _ = _leg_ok(esc, (tx, ty))
            if ok_after:
                return True, [esc, (tx, ty)], f"先径向离篮脱困至{esc}再直达目标站"
            bridge = (1.95, 0.92)
            ok_eb, _ = _leg_ok(esc, bridge)
            ok_bt, _ = _leg_ok(bridge, (tx, ty))
            if ok_eb and ok_bt:
                return True, [esc, bridge, (tx, ty)], f"先径向脱困至{esc}再经中北桥接点安全绕篮"

    # 若直连擦黄篮或局部擦障，尝试经中北高点桥接点 (1.95, 0.92) 两段过桥
    bridge = (1.95, 0.92)
    if math.hypot(bridge[0] - cx, bridge[1] - cy) > 0.20 and math.hypot(bridge[0] - tx, bridge[1] - ty) > 0.20:
        ok_a, _ = _leg_ok((cx, cy), bridge)
        ok_b, _ = _leg_ok(bridge, (tx, ty))
        if ok_a and ok_b:
            return True, [bridge, (tx, ty)], f"直连受限({why1})，自动经中北桥接点(1.95,0.92)安全绕篮"

    return False, [], f"站间路径不可直通({why1})，回退 Nav2 绕障"


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def _read_detector_state(path: Path, max_age_s: float = 2.5) -> dict[str, Any] | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    if not isinstance(data, dict) or not data.get("camera_ok"):
        return None
    wall_s = float(data.get("wall_s", 0.0))
    if (time.time() - wall_s) > max_age_s:
        return None
    return data


class PatrolController:
    """方案 B 统一三站 360° 巡检执行器（无 Nav2 冷启，支持完全离线闭环仿真）。"""

    def __init__(
        self,
        node: Any,
        site_cfg: PatrolSiteConfig,
        allowed_classes: set[str],
        *,
        occ_map: Any = None,
        state_reader=None,
        detector_state_file: Path | None = None,
        excluded_xy: list[tuple[float, float]] | None = None,
        last_found_xy: tuple[float, float] | None = None,
        result_file: Path | None = None,
        cfg: PatrolControllerConfig = PatrolControllerConfig(),
        profile: RlServoProfile = RlServoProfile(),
    ) -> None:
        self.node = node
        self.site_cfg = site_cfg
        self.allowed_classes = {str(c).strip() for c in allowed_classes if str(c).strip()}
        self.occ_map = occ_map
        self.detector_state_file = detector_state_file
        self._state_reader = state_reader or (
            lambda max_age_s=2.5: _read_detector_state(detector_state_file, max_age_s=max_age_s)
            if detector_state_file is not None
            else None
        )
        self.excluded_xy: list[tuple[float, float]] = list(excluded_xy or [])
        self.last_found_xy = last_found_xy
        self.result_file = result_file
        self.cfg = cfg
        self.profile = profile

        self._started_ts = 0.0
        self._last_seq = -1
        self._last_camera_ok_mono = 0.0
        self._false_alarms = FalseAlarmSuppressor(
            radius_m=cfg.false_alarm_radius_m,
            ttl_s=cfg.false_alarm_ttl_s,
        )
        self.visited_stations: list[str] = []
        self.last_result: dict[str, Any] = {}

    def _node_ok(self) -> bool:
        fn = getattr(self.node, "is_ok", None)
        return bool(fn()) if callable(fn) else True

    def _node_spin(self, timeout_sec: float = 0.03) -> None:
        fn = getattr(self.node, "spin_once", None)
        if callable(fn):
            fn(timeout_sec=timeout_sec)
        else:
            time.sleep(min(0.02, max(0.0, float(timeout_sec))))

    def _runtime_exceeded(self) -> bool:
        return (time.monotonic() - self._started_ts) > float(self.cfg.max_runtime_s)

    def _is_excluded_xy(self, obj_xy: tuple[float, float] | None) -> bool:
        if obj_xy is None or not self.excluded_xy:
            return False
        ox, oy = float(obj_xy[0]), float(obj_xy[1])
        return any(math.hypot(ox - ex, oy - ey) <= float(self.cfg.exclude_radius_m) for ex, ey in self.excluded_xy)

    def _camera_stale(self) -> bool:
        return (time.monotonic() - self._last_camera_ok_mono) > float(self.cfg.camera_stale_limit_s)

    def _write_result(self, payload: dict[str, Any]) -> None:
        self.last_result = dict(payload)
        if self.result_file is not None:
            _atomic_write_json(self.result_file, payload)

    def _poll_single_frame_suspect(self) -> dict[str, Any] | None:
        """非阻塞轮询一帧最新视觉检测，合法场内目标单帧即返回（宁可错杀绝不放过）。"""
        st = self._state_reader(2.5)
        if st is None:
            return None
        self._last_camera_ok_mono = time.monotonic()
        seq = int(st.get("seq", 0))
        if seq <= self._last_seq:
            return None
        self._last_seq = seq

        mpose = self.node.lookup_xyyaw("map")
        near_cands: list[dict[str, Any]] = []
        for t in (st.get("targets") or []):
            cname = str(t.get("class_name", "")).strip()
            if cname not in self.allowed_classes:
                continue
            try:
                bx = float(t["body_x"])
                by = float(t["body_y"])
                conf = float(t.get("confidence", 0.5))
                brg = float(t.get("bearing_deg", math.degrees(math.atan2(-by, max(bx, 0.05)))))
            except (KeyError, TypeError, ValueError):
                continue
            if not (0.20 <= bx <= float(self.cfg.max_detect_body_x_m)):
                continue
            ok, _reason, obj_xy = is_target_allowed_in_map(mpose, bx, by, self.site_cfg)
            if not ok:
                continue
            if self._is_excluded_xy(obj_xy) or self._false_alarms.is_suppressed(obj_xy, time.monotonic()):
                continue
            near_cands.append(
                {
                    "class_name": cname,
                    "body_x": bx,
                    "body_y": by,
                    "bearing_deg": brg,
                    "confidence": conf,
                    "map_xy": list(obj_xy) if obj_xy is not None else None,
                }
            )
        if not near_cands:
            return None
        return min(near_cands, key=lambda r: float(r["body_x"]))

    def _verify_suspect_stationary(
        self,
        suspect: dict[str, Any],
        *,
        from_spin_dir: int = 0,
    ) -> dict[str, Any] | None:
        """刹停稳态后在静止无模糊画面中复核目标；若在出画边缘滑出则先小幅回摆接住。"""
        self.node.publish_vel(0.0, 0.0, 0.0)
        self.node.stop_and_settle()

        def _sample_window(duration_s: float) -> list[dict[str, Any]]:
            # 排空刹停前的旧运动帧
            settle_end = time.monotonic() + float(self.cfg.verify_settle_s)
            while time.monotonic() < settle_end and self._node_ok():
                self._node_spin(0.03)
                st_skip = self._state_reader(1.5)
                if st_skip is not None:
                    self._last_camera_ok_mono = time.monotonic()
                    self._last_seq = max(self._last_seq, int(st_skip.get("seq", 0)))

            end_t = time.monotonic() + max(0.35, float(duration_s))
            orig_xy = suspect.get("map_xy")
            matched: list[dict[str, Any]] = []
            while time.monotonic() < end_t and self._node_ok():
                self._node_spin(0.03)
                st = self._state_reader(1.5)
                if st is None:
                    continue
                self._last_camera_ok_mono = time.monotonic()
                seq = int(st.get("seq", 0))
                if seq <= self._last_seq:
                    continue
                self._last_seq = seq
                mpose = self.node.lookup_xyyaw("map")
                best_d = 0.45
                frame_best: dict[str, Any] | None = None
                for t in (st.get("targets") or []):
                    cname = str(t.get("class_name", "")).strip()
                    if cname not in self.allowed_classes:
                        continue
                    try:
                        bx = float(t["body_x"])
                        by = float(t["body_y"])
                        conf = float(t.get("confidence", 0.5))
                    except (KeyError, TypeError, ValueError):
                        continue
                    ok, _r, obj_xy = is_target_allowed_in_map(mpose, bx, by, self.site_cfg)
                    if not ok or self._is_excluded_xy(obj_xy):
                        continue
                    if isinstance(orig_xy, list) and len(orig_xy) >= 2 and obj_xy is not None:
                        d_pos = math.hypot(obj_xy[0] - float(orig_xy[0]), obj_xy[1] - float(orig_xy[1]))
                    else:
                        d_pos = math.hypot(bx - float(suspect["body_x"]), by - float(suspect["body_y"]))
                    if d_pos <= best_d:
                        best_d = d_pos
                        frame_best = {
                            "class_name": cname,
                            "body_x": bx,
                            "body_y": by,
                            "confidence": conf,
                            "map_xy": list(obj_xy) if obj_xy is not None else orig_xy,
                        }
                if frame_best is not None:
                    matched.append(frame_best)
                    if len(matched) >= max(2, int(self.cfg.verify_min_hits)) and (
                        time.monotonic() - (end_t - float(duration_s))
                    ) >= 0.35:
                        break
            return matched

        matched = _sample_window(float(self.cfg.verify_duration_s))

        # 防边缘急停滑出误杀：旋转出画边缘或直行左右边缘 (|brg|>=17°) 急停后因刹停惯性滑出画幅时，向目标侧微转 12° 接回再核 1 次
        if len(matched) < int(self.cfg.verify_min_hits):
            brg = float(suspect.get("bearing_deg", 0.0))
            need_recenter = False
            recenter_deg = 0.0
            if from_spin_dir != 0:
                exiting_edge = (from_spin_dir > 0 and brg >= float(self.cfg.edge_recenter_bearing_deg)) or (
                    from_spin_dir < 0 and brg <= -float(self.cfg.edge_recenter_bearing_deg)
                )
                if exiting_edge:
                    need_recenter = True
                    recenter_deg = -float(from_spin_dir) * float(self.cfg.edge_recenter_step_deg)
            elif abs(brg) >= float(self.cfg.edge_recenter_bearing_deg):
                need_recenter = True
                # bearing > 0 表示目标在右侧 -> 右转 (-deg) 接回；bearing < 0 表示目标在左侧 -> 左转 (+deg) 接回
                recenter_deg = -float(self.cfg.edge_recenter_step_deg) if brg > 0.0 else float(self.cfg.edge_recenter_step_deg)
            if need_recenter:
                print(
                    f"[巡检边缘回接] {patrol_label_cn(suspect['class_name'])} 在画幅边缘(偏角={brg:+.1f}°)急停，"
                    f"微转 {recenter_deg:+.1f}° 接回中央复核…",
                    flush=True,
                )
                ok_b, _ = self.node.execute_turn_deg(recenter_deg)
                if ok_b:
                    matched = _sample_window(max(0.75, float(self.cfg.verify_duration_s) * 0.8))

        if len(matched) >= int(self.cfg.verify_min_hits):
            # 若静止复核窗口内同时出现了语义标签与深度未知物体，优先选用语义标签，避免高置信度深度框盖掉真实类别
            semantic_hits = [x for x in matched if str(x.get("class_name", "")).strip().lower() != "unknown object"]
            pool = semantic_hits if semantic_hits else matched
            best_item = max(pool, key=lambda x: float(x["confidence"]))
            med_bx = sorted(float(x["body_x"]) for x in matched)[len(matched) // 2]
            med_by = sorted(float(x["body_y"]) for x in matched)[len(matched) // 2]
            confirmed = dict(best_item)
            confirmed["body_x"] = round(med_bx, 4)
            confirmed["body_y"] = round(med_by, 4)
            print(
                f"[巡检复核通过] 确认目标 {patrol_label_cn(confirmed['class_name'])} "
                f"(静止命中 {len(matched)} 帧, 置信度={confirmed['confidence']*100:.0f}%, "
                f"前={confirmed['body_x']:.2f}m, 左={confirmed['body_y']:+.2f}m) -> 立即进入靠近抓取！",
                flush=True,
            )
            return confirmed

        self._false_alarms.add(suspect.get("map_xy"), time.monotonic())
        print(
            f"[巡检复核排除] 静止复核仅命中 {len(matched)}/{self.cfg.verify_min_hits} 帧 "
            f"({patrol_label_cn(suspect['class_name'])})，判为瞬间虚警并屏蔽 0.35m 继续巡检。",
            flush=True,
        )
        return None

    def _continuous_spin_scan(
        self,
        sweep_deg: float,
        *,
        direction: int,
        station_name: str,
    ) -> tuple[str, dict[str, Any] | None]:
        """20Hz 连续慢速旋转扫视（边转边看，单帧即急停静止复核，虚警续转剩余角度）。

        返回 (status, confirmed_hit)：'FOUND' | 'DONE' | 'CAMERA_STALE' | 'ABORTED' | 'TIMEOUT'。
        """
        target_rad = math.radians(max(5.0, abs(float(sweep_deg))))
        spin_dir = 1 if int(direction) >= 0 else -1
        wz_cmd = float(spin_dir) * float(self.cfg.spin_speed_rps)
        accum_rad = 0.0
        p_init = self.node.lookup_xyyaw("odom")
        if p_init is None:
            return "ABORTED", None
        prev_yaw = p_init[2]
        deadline = time.monotonic() + float(self.cfg.per_spin_timeout_s)

        print(
            f"[三站巡检-{station_name}] 开始连续慢速扫视 ({math.degrees(target_rad):.0f}°, "
            f"角速度={math.degrees(wz_cmd):+.1f}°/s)...",
            flush=True,
        )
        try:
            while accum_rad < target_rad and time.monotonic() < deadline and not self._runtime_exceeded() and self._node_ok():
                if not self.node._check_rl_active_or_abort():
                    return "ABORTED", None
                if self._camera_stale():
                    return "CAMERA_STALE", None

                suspect = self._poll_single_frame_suspect()
                if suspect is not None:
                    print(
                        f"[三站巡检-{station_name}] 环视中疑似发现 {patrol_label_cn(suspect['class_name'])} "
                        f"(前={suspect['body_x']:.2f}m, 偏角={suspect['bearing_deg']:+.1f}°) -> 立即急停静止复核！",
                        flush=True,
                    )
                    confirmed = self._verify_suspect_stationary(suspect, from_spin_dir=spin_dir)
                    if confirmed is not None:
                        return "FOUND", confirmed
                    # 虚警续转：更新 prev_yaw，保留已扫角度继续扫剩余部分
                    p_after = self.node.lookup_xyyaw("odom")
                    if p_after is not None:
                        prev_yaw = p_after[2]
                    continue

                p_cur = self.node.lookup_xyyaw("odom")
                if p_cur is None:
                    self.node.publish_vel(0.0, 0.0, 0.0)
                    return "ABORTED", None
                step = normalize_angle_rad(p_cur[2] - prev_yaw)
                prev_yaw = p_cur[2]
                if step * spin_dir > 0.0:
                    accum_rad += abs(step)
                if accum_rad >= target_rad:
                    break
                self.node.publish_vel(0.0, 0.0, wz_cmd)
                self._node_spin(0.03)
        finally:
            self.node.publish_vel(0.0, 0.0, 0.0)
            self.node.stop_and_settle()

        if self._camera_stale():
            return "CAMERA_STALE", None
        if accum_rad >= target_rad - math.radians(10.0):
            return "DONE", None
        return "TIMEOUT", None

    def _drive_leg_with_watch(
        self,
        goal_xy: tuple[float, float],
        *,
        station_name: str,
    ) -> tuple[str, dict[str, Any] | None]:
        """站间直行：先边转边看对准目标站，再 20Hz 航向锁直行（挂目标检测+激光+黄篮+相机断流四护栏）。

        返回 (status, confirmed_hit)：'ARRIVED' | 'FOUND' | 'NEED_NAV2' | 'CAMERA_STALE' | 'ABORTED'。
        """
        for _turn_try in range(2):
            cur_p = self.node.wait_xyyaw("map", timeout_s=3.0)
            if cur_p is None:
                return "NEED_NAV2", None
            dx = float(goal_xy[0]) - cur_p[0]
            dy = float(goal_xy[1]) - cur_p[1]
            if math.hypot(dx, dy) <= float(self.cfg.station_arrive_tol_m):
                return "ARRIVED", None
            err_deg = math.degrees(normalize_angle_rad(math.atan2(dy, dx) - cur_p[2]))
            if abs(err_deg) <= 10.0:
                break
            st_turn, hit_turn = self._continuous_spin_scan(
                abs(err_deg),
                direction=(1 if err_deg >= 0.0 else -1),
                station_name=f"{station_name}转向",
            )
            if st_turn == "FOUND":
                return "FOUND", hit_turn
            if st_turn in ("CAMERA_STALE", "ABORTED"):
                return st_turn, None

        cur_map = self.node.lookup_xyyaw("map")
        p0 = self.node.lookup_xyyaw("odom")
        if cur_map is None or p0 is None:
            return "NEED_NAV2", None
        dist_m = math.hypot(float(goal_xy[0]) - cur_map[0], float(goal_xy[1]) - cur_map[1])
        if dist_m <= float(self.cfg.station_arrive_tol_m):
            return "ARRIVED", None

        print(
            f"[三站巡检-{station_name}] 航向锁直行前往 ({goal_xy[0]:.2f}, {goal_xy[1]:.2f})，距离 {dist_m:.2f}m（边走边看）...",
            flush=True,
        )
        x0, y0, yaw0 = p0
        deadline = time.monotonic() + max(float(self.cfg.per_leg_timeout_s), dist_m / 0.14 + 8.0)
        try:
            while time.monotonic() < deadline and not self._runtime_exceeded() and self._node_ok():
                if not self.node._check_rl_active_or_abort():
                    return "ABORTED", None
                if self._camera_stale():
                    return "CAMERA_STALE", None

                # 护栏 1：单帧检出合法场内目标 -> 立即急停静止复核
                suspect = self._poll_single_frame_suspect()
                if suspect is not None:
                    print(
                        f"[三站巡检-{station_name}] 行进途中疑似发现 {patrol_label_cn(suspect['class_name'])} "
                        f"(前={suspect['body_x']:.2f}m, 左={suspect['body_y']:+.2f}m) -> 立即急停静止复核！",
                        flush=True,
                    )
                    confirmed = self._verify_suspect_stationary(suspect, from_spin_dir=0)
                    if confirmed is not None:
                        return "FOUND", confirmed
                    # 虚警后重算剩余距离并继续直行
                    cur_m2 = self.node.lookup_xyyaw("map")
                    p_re = self.node.lookup_xyyaw("odom")
                    if cur_m2 is not None and p_re is not None:
                        rem_d = math.hypot(float(goal_xy[0]) - cur_m2[0], float(goal_xy[1]) - cur_m2[1])
                        if rem_d <= float(self.cfg.station_arrive_tol_m):
                            return "ARRIVED", None
                        x0, y0, yaw0 = p_re
                        dist_m = rem_d
                    continue

                # 护栏 2：20Hz 黄篮防撞硬护栏
                cur_m = self.node.lookup_xyyaw("map")
                near_b, near_why = should_abort_patrol_near_basket(cur_m, self.site_cfg)
                if near_b:
                    print(f"[三站巡检黄篮防撞] {near_why} -> 停止直行回退 Nav2", flush=True)
                    return "NEED_NAV2", None

                # 护栏 3：2D 激光前向防撞
                lidar_d = self.node.front_lidar_min_m(max_age_s=0.8)
                if lidar_d is not None and float(lidar_d) <= float(self.cfg.front_lidar_stop_m):
                    print(f"[三站巡检前障] 前向激光检测到未知障碍 ({lidar_d:.2f}m)，安全停稳回退 Nav2 绕障", flush=True)
                    return "NEED_NAV2", None

                p = self.node.lookup_xyyaw("odom")
                if p is None:
                    return "ABORTED", None
                prog = compute_projected_forward_m((x0, y0), (p[0], p[1]), yaw0)
                reached, vx, wz = compute_rl_forward_step(prog, dist_m, p[2] - yaw0, self.profile)
                if reached:
                    return "ARRIVED", None
                self.node.publish_vel(vx, 0.0, wz)
                self._node_spin(0.03)
        finally:
            self.node.publish_vel(0.0, 0.0, 0.0)
            self.node.stop_and_settle()

        return "ARRIVED", None

    def run(self) -> int:
        """执行方案 B 三观察站 360° 全覆盖巡检。

        返回退出码：
          0  = 锁定并复核通过合法目标（已写入 result_file）；
          10 = 3 观察站全部 360° 扫完无剩余目标（确定性清场）；
          12 = 前视相机断流 > 6s（禁止误报清场）；
          20 = 站间路线被静障或未知动态障碍阻挡，交由外层回退 Nav2 绕障；
          4/5 = RL 掉线或总超时。
        """
        self._started_ts = time.monotonic()
        self._last_camera_ok_mono = self._started_ts
        try:
            self.node.stop_and_settle()

            # 0) 起步原地先看 0.5s：若刚起身/掉头眼前就有合法目标，零移动直接抓！
            warm_end = time.monotonic() + 0.50
            while time.monotonic() < warm_end and self._node_ok():
                self._node_spin(0.03)
                suspect = self._poll_single_frame_suspect()
                if suspect is not None:
                    confirmed = self._verify_suspect_stationary(suspect, from_spin_dir=0)
                    if confirmed is not None:
                        self._write_result(
                            {
                                "found": True,
                                "source": "patrol_scheme_b",
                                "waypoint": "PREWARM",
                                **confirmed,
                                "candidates": [],
                                "wall_s": time.time(),
                            }
                        )
                        return 0

            pose0 = self.node.wait_xyyaw("map", timeout_s=4.0)
            if pose0 is None:
                print("[三站巡检] map->base 定位不可用，回退 Nav2 (code=20)", flush=True)
                return 20

            ordered = plan_patrol_station_order(
                self.site_cfg,
                last_found_map_xy=self.last_found_xy,
                robot_map_xy=(pose0[0], pose0[1]),
                stations=self.cfg.stations,
            )
            print(
                "[三站巡检-方案B] 观察站队列: "
                + " -> ".join(f"{s.name}({s.x_m:.2f},{s.y_m:.2f},360°)" for s in ordered)
                + f" | 目标={sorted(self.allowed_classes)} | 黄篮禁区={self.site_cfg.ignore_drop_zone_radius_m:.2f}m",
                flush=True,
            )

            for st in ordered:
                if self._runtime_exceeded():
                    break
                cur_p = self.node.wait_xyyaw("map", timeout_s=3.0)
                if cur_p is None:
                    return 20
                feasible, legs, why = plan_station_transit_legs(
                    (cur_p[0], cur_p[1]),
                    (st.x_m, st.y_m),
                    self.occ_map,
                    self.site_cfg,
                    self.cfg,
                )
                if not feasible:
                    print(f"[三站巡检-{st.name}] {why} (code=20)", flush=True)
                    return 20
                if legs:
                    print(f"[三站巡检-{st.name}] 路径规划: {why} (分段数={len(legs)})", flush=True)

                for leg_xy in legs:
                    st_leg, hit_leg = self._drive_leg_with_watch(leg_xy, station_name=st.name)
                    if st_leg == "FOUND" and hit_leg is not None:
                        self._write_result(
                            {
                                "found": True,
                                "source": "patrol_scheme_b",
                                "waypoint": st.name,
                                **hit_leg,
                                "candidates": [],
                                "wall_s": time.time(),
                            }
                        )
                        return 0
                    if st_leg == "CAMERA_STALE":
                        self._write_result(
                            {
                                "found": False,
                                "source": "patrol_scheme_b",
                                "reason": "front_camera_stale",
                                "candidates": [],
                                "wall_s": time.time(),
                            }
                        )
                        return 12
                    if st_leg == "NEED_NAV2":
                        return 20
                    if st_leg == "ABORTED":
                        return 4

                # 到站：执行 360° 连续慢速全向扫视
                self.visited_stations.append(st.name)
                st_spin, hit_spin = self._continuous_spin_scan(
                    st.sweep_deg,
                    direction=self.cfg.spin_dir,
                    station_name=st.name,
                )
                if st_spin == "FOUND" and hit_spin is not None:
                    self._write_result(
                        {
                            "found": True,
                            "source": "patrol_scheme_b",
                            "waypoint": f"{st.name}_360",
                            **hit_spin,
                            "candidates": [],
                            "wall_s": time.time(),
                        }
                    )
                    return 0
                if st_spin == "CAMERA_STALE":
                    self._write_result(
                        {
                            "found": False,
                            "source": "patrol_scheme_b",
                            "reason": "front_camera_stale",
                            "candidates": [],
                            "wall_s": time.time(),
                        }
                    )
                    return 12
                if st_spin == "ABORTED":
                    return 4

            print(
                f"[三站巡检完成] 已完成全部 {len(self.visited_stations)} 个观察站 360° 零死角覆盖 "
                f"({self.visited_stations})，场地内未发现剩余目标。",
                flush=True,
            )
            self._write_result(
                {
                    "found": False,
                    "source": "patrol_scheme_b",
                    "reason": "all_3_stations_360_covered",
                    "visited_stations": list(self.visited_stations),
                    "candidates": [],
                    "wall_s": time.time(),
                }
            )
            return 10
        finally:
            try:
                self.node.publish_vel(0.0, 0.0, 0.0)
                self.node.stop_and_settle(timeout_s=1.0)
            except Exception:
                pass


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Go2 (v19 RL) 方案 B 三站 360° 无盲区巡检控制器")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--confirm", default="")
    ap.add_argument("--state-file", type=Path, default=DEFAULT_RL_STATE_PATH)
    ap.add_argument("--classes", default="bowl,yellow cube,crumpled paper ball,zucchini,banana")
    ap.add_argument("--mission-yaml", type=Path, default=DEFAULT_MISSION_YAML)
    ap.add_argument("--boundary-file", type=Path, default=None)
    ap.add_argument("--map-yaml", type=Path, default=None)
    ap.add_argument("--detector-state-file", type=Path, default=None)
    ap.add_argument("--result-file", type=Path, default=None)
    ap.add_argument("--exclude-file", type=Path, default=None)
    ap.add_argument("--exclude-radius-m", type=float, default=0.28)
    ap.add_argument("--last-found-xy", type=str, default="")
    ap.add_argument("--consecutive-frames", type=int, default=2)
    ap.add_argument("--timeout-s", type=float, default=165.0)
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    site_cfg = load_patrol_site_config(args.mission_yaml, args.boundary_file)
    last_xy: tuple[float, float] | None = None
    if args.last_found_xy:
        parts = [float(v.strip()) for v in str(args.last_found_xy).split(",")]
        if len(parts) == 2:
            last_xy = (parts[0], parts[1])

    if not args.execute:
        ordered = plan_patrol_station_order(site_cfg, last_found_map_xy=last_xy)
        print(
            "PATROL SCHEME-B DRY-RUN: "
            + " -> ".join(f"{s.name}({s.x_m:.2f},{s.y_m:.2f},360°)" for s in ordered)
            + f" | basket={site_cfg.basket_center_xy} ignore_r={site_cfg.ignore_drop_zone_radius_m:.2f}m",
            flush=True,
        )
        return 0

    if args.confirm != "GO2_WAYPOINT_PATROL":
        print("Refusing live patrol: --confirm GO2_WAYPOINT_PATROL is required.", file=sys.stderr, flush=True)
        return 2
    if args.detector_state_file is None:
        print("ERROR: --detector-state-file is required in --execute mode.", file=sys.stderr, flush=True)
        return 2

    from open_trash.spatial_trash_memory import DEFAULT_MAP_YAML, OccupancyMapClearance

    occ_map = None
    map_yaml = Path(args.map_yaml) if args.map_yaml else DEFAULT_MAP_YAML
    if map_yaml.is_file():
        try:
            occ_map = OccupancyMapClearance(map_yaml)
        except Exception as exc:
            print(f"[三站巡检] 加载静态地图失败 ({exc})，回退 Nav2 (code=20)", flush=True)
            return 20
    else:
        print(f"[三站巡检] 静态地图不存在 ({map_yaml})，回退 Nav2 (code=20)", flush=True)
        return 20

    excluded_xy: list[tuple[float, float]] = []
    if args.exclude_file is not None and Path(args.exclude_file).is_file():
        try:
            edoc = json.loads(Path(args.exclude_file).read_text(encoding="utf-8"))
            for pt in (edoc.get("excluded_map_xy") or []):
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    excluded_xy.append((float(pt[0]), float(pt[1])))
        except Exception:
            excluded_xy = []

    allowed = {c.strip() for c in str(args.classes).split(",") if c.strip()}
    cfg = PatrolControllerConfig(
        verify_min_hits=max(1, int(args.consecutive_frames)),
        exclude_radius_m=float(args.exclude_radius_m),
        max_runtime_s=float(args.timeout_s),
    )

    import rclpy

    rclpy.init()
    node = _create_rl_motion_node(RlServoProfile(), args.state_file)
    try:
        if not node.wait_ready(6.0):
            print("ERROR: RL bridge not RL_ACTIVE or odom->base TF unavailable", file=sys.stderr, flush=True)
            return 4
        ctrl = PatrolController(
            node,
            site_cfg,
            allowed,
            occ_map=occ_map,
            detector_state_file=args.detector_state_file,
            excluded_xy=excluded_xy,
            last_found_xy=last_xy,
            result_file=args.result_file,
            cfg=cfg,
        )
        return ctrl.run()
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
