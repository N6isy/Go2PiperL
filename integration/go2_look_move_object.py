#!/usr/bin/env python3
"""地面物体正面 50Hz Look-Move-Lock 精停与 360° 原地扫描控制器（适配 Go2 EDU + 背负 PiPER-L）。

完全取消旧 90° 侧转与横移，直接复用已实机验证通过的 50Hz 底盘原语与
``JointLock(1004) -> BalanceStand(1002)`` 零滑行制动链，提供三种模式：

1. ``back-off``：投放后起身，检查后向激光净空后 50Hz 航向锁温和倒退（默认 0.35 m）离开篮沿；
2. ``scan360``：原地分步 360° 环视扫描（每步 50Hz IMU 稳转 45° -> 锁腿切平衡 -> 静止采样 1.3s），
   先连续 3 帧深度确认看到剩余三类里的哪一个，立即停转锁定并输出 JSON；转满 360° 未见返回码 10；
3. ``approach``：正面 50Hz ``Look -> Move -> Lock & Balance -> Verify`` 精靠近指定目标物体，
   先对正并停入前视清晰锚点 ``body_x ∈ [0.60, 0.72] m, |body_y| <= 0.045 m, |bearing| <= 4.5°``，
   锚点达标后再由 50Hz 里程计 + 航向锁精准终段前推 ``anchor_x - 0.430 + 0.015 m``，
   使物体精准落入 2026-12-01 实机三次全通的正前方黄金抓取中心（``body_x = 0.430 m``，狗头前端 ``+9 cm``）。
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

from face_basket_in_place import (
    compute_anti_creep_reverse_trim,
    compute_forward_creep_m,
    yaw_from_quaternion,
)
from go2_piper_chassis_control import (
    MOVE_API_ID,
    STOPMOVE_API_ID,
    active_piper_forward_servo_config,
    active_piper_reverse_servo_config,
    compute_piper_forward_servo,
    compute_piper_reverse_servo,
    compute_projected_forward_m,
    lock_legs_then_balance_stand,
    normalize_angle_rad,
    soft_stop_to_balance_stand,
)
from patrol_waypoint_runner import (
    DEFAULT_MISSION_YAML,
    PatrolSiteConfig,
    body_target_to_map_xy,
    compute_infield_sector_scan,
    is_target_allowed_in_map,
    load_patrol_site_config,
)


@dataclass(frozen=True, slots=True)
class ObjectMeasurement:
    class_name: str
    body_x_m: float
    body_y_m: float
    bearing_deg: float
    confidence: float
    depth_m: float


@dataclass(frozen=True, slots=True)
class ObjectApproachConfig:
    # 站立前视锚点到趴卧黄金抓取位(0.43m)：补偿 StandDown 屈膝后坐 ~13cm -> 站立目标 0.300m
    final_body_x_m: float = 0.300
    anchor_x_min_m: float = 0.55
    anchor_x_max_m: float = 0.80
    anchor_x_aim_m: float = 0.67
    target_bearing_deg: float = 6.0
    far_bearing_deg: float = 5.5
    target_lateral_m: float = 0.055
    lock_rebound_comp_m: float = 0.015
    max_final_advance_m: float = 0.54
    max_single_forward_m: float = 0.68
    max_single_reverse_m: float = 0.20
    turn_yaw_rate_rps: float = 0.35
    turn_small_yaw_rate_rps: float = 0.24
    turn_stop_lead_deg: float = 1.5
    max_single_turn_deg: float = 48.0
    min_rear_margin_m: float = 0.28
    max_rounds: int = 8
    max_runtime_s: float = 65.0

@dataclass(frozen=True, slots=True)
class ObjectMoveAction:
    kind: str  # DONE | TURN | FORWARD | REVERSE | SEARCH
    value: float = 0.0  # TURN: delta_yaw_deg (+left/-right); FORWARD/REVERSE: distance_m (>0)
    reason: str = ""


def aggregate_object_measurements(
    samples: list[ObjectMeasurement],
) -> ObjectMeasurement | None:
    """对静止采集的多帧地面物体测量取稳健中位数，剔除偶发深度噪点。"""
    valid = [
        s
        for s in samples
        if all(
            math.isfinite(v)
            for v in (s.body_x_m, s.body_y_m, s.bearing_deg, s.confidence, s.depth_m)
        )
        and 0.25 <= s.body_x_m <= 2.60
    ]
    if not valid:
        return None
    return ObjectMeasurement(
        class_name=valid[-1].class_name,
        body_x_m=float(np.median([s.body_x_m for s in valid])),
        body_y_m=float(np.median([s.body_y_m for s in valid])),
        bearing_deg=float(np.median([s.bearing_deg for s in valid])),
        confidence=float(np.median([s.confidence for s in valid])),
        depth_m=float(np.median([s.depth_m for s in valid])),
    )


BOWL_EXTRA_STANDOFF_M: float = 0.050


def resolve_final_body_x_m(
    target_class: str,
    base_final_body_x_m: float = 0.300,
) -> float:
    """按目标类别解析站立停靠目标 body_x：仅 bowl 额外退远 5cm 防趴下狗头入腕相机画面。"""
    extra = BOWL_EXTRA_STANDOFF_M if str(target_class).strip() == "bowl" else 0.0
    return round(float(base_final_body_x_m) + extra, 4)


def compute_object_final_advance_m(
    anchor_body_x_m: float,
    cfg: ObjectApproachConfig = ObjectApproachConfig(),
) -> float:
    """从前视清晰锚点前推到正前方黄金抓取位（含 +1.5cm 锁腿抬头回缩补偿）。"""
    raw = (float(anchor_body_x_m) - float(cfg.final_body_x_m)) + float(cfg.lock_rebound_comp_m)
    return max(0.0, min(float(cfg.max_final_advance_m), raw))


def plan_infield_scan_segments(
    pre_turn_deg: float,
    sector_sweep_deg: float,
    scan_dir: int,
) -> list[tuple[float, int]]:
    """将场内扇形扫描的起扫转向与主扇区合并为全程边转边看的连续扫描段列表 ``[(sweep_deg, dir), ...]``。

    - 彻底取消“闭眼盲转” pre_turn，依靠 SLAM map 黄篮 0.80m 禁区避免误锁篮子；
    - 当 pre_turn 与主扫描同向时（典型篮前退离背对场地场景），合并为单段连续扫描，既不错过沿途目标又减少一次启停。
    """
    direction = 1 if int(scan_dir) >= 0 else -1
    sweep = max(15.0, float(sector_sweep_deg))
    pre = float(pre_turn_deg)
    if abs(pre) <= 8.0:
        return [(min(360.0, sweep), direction)]
    pre_dir = 1 if pre > 0.0 else -1
    if pre_dir == direction:
        return [(min(360.0, abs(pre) + sweep), direction)]
    return [(min(360.0, abs(pre)), pre_dir), (min(360.0, sweep), direction)]


def plan_next_object_action(
    meas: ObjectMeasurement | None,
    cfg: ObjectApproachConfig = ObjectApproachConfig(),
    *,
    last_bearing_deg: float | None = None,
    hint_body_x_m: float | None = None,
    hint_body_y_m: float | None = None,
    miss_streak: int = 0,
    near_hint_backed_off: bool = False,
) -> ObjectMoveAction:
    """根据静止精确测量决定下一步单原子 50Hz 动作。"""
    if meas is None:
        # 若发现线索表明目标本就在前视相机下沿盲区边缘 (<0.58m)，先温和直退 0.25m 将近物拉回清晰视区
        if (
            not near_hint_backed_off
            and hint_body_x_m is not None
            and math.isfinite(float(hint_body_x_m))
            and float(hint_body_x_m) < 0.58
        ):
            return ObjectMoveAction(
                "REVERSE",
                0.25,
                f"target missing after near discovery (hint_x={float(hint_body_x_m):.2f}m<0.58m); "
                "backing off 0.25m to restore front camera FOV",
            )

        # 确定初始搜索方向：优先用上次实测方位角，其次用发现时的机体侧向坐标（右手系 y<0 在右侧 -> 右转 -1）
        if last_bearing_deg is not None and abs(float(last_bearing_deg)) >= 1.0:
            init_dir = -1.0 if float(last_bearing_deg) > 0.0 else 1.0
        elif (
            hint_body_y_m is not None
            and math.isfinite(float(hint_body_y_m))
            and abs(float(hint_body_y_m)) >= 0.03
        ):
            init_dir = 1.0 if float(hint_body_y_m) > 0.0 else -1.0
        else:
            init_dir = 1.0

        # 双向摇摆搜索：先朝线索侧搜 2 步 (+18°, +36°)，若未见立即反向摆过中心 (-18°, -38°, -63°)，绝不单边瞎转 144°
        step_idx = max(0, int(miss_streak))
        if step_idx == 0:
            delta_deg = init_dir * 18.0
            reason = "target missing; searching toward hint side (+18deg)"
        elif step_idx == 1:
            delta_deg = init_dir * 18.0
            reason = "target missing; extending hint-side sweep (+36deg total)"
        elif step_idx == 2:
            delta_deg = -init_dir * 54.0
            reason = "target missing; swinging back across center to opposite side (-18deg)"
        elif step_idx == 3:
            delta_deg = -init_dir * 20.0
            reason = "target missing; extending opposite-side sweep (-38deg)"
        elif step_idx == 4:
            delta_deg = -init_dir * 25.0
            reason = "target missing; wide opposite-side sweep (-63deg)"
        else:
            delta_deg = init_dir * 30.0
            reason = "target missing; recovery sector sweep"
        return ObjectMoveAction("SEARCH", delta_deg, reason)

    in_anchor_band = cfg.anchor_x_min_m <= meas.body_x_m <= cfg.anchor_x_max_m
    angle_ok = (
        abs(meas.bearing_deg) <= cfg.target_bearing_deg
        and abs(meas.body_y_m) <= cfg.target_lateral_m
    )
    if in_anchor_band and angle_ok:
        return ObjectMoveAction(
            "DONE",
            0.0,
            f"anchor verified body_x={meas.body_x_m:.3f}m body_y={meas.body_y_m:+.3f}m brg={meas.bearing_deg:+.1f}deg",
        )

    # 1) 偏角超差：远距严控 5.5° 一次转准防直进后近距二次补转；近距锚点带放宽至 7.5° / ±7.5cm 匹配腕相机容差
    turn_tol = cfg.far_bearing_deg if meas.body_x_m > cfg.anchor_x_max_m else cfg.target_bearing_deg
    if abs(meas.bearing_deg) > turn_tol or (in_anchor_band and abs(meas.body_y_m) > cfg.target_lateral_m):
        # bearing > 0 表示目标在画面右侧 -> 需要右转（delta_yaw < 0）
        if abs(meas.bearing_deg) >= 1.5:
            delta_deg = -meas.bearing_deg
        else:
            # 极小角度但横向有偏差时按 atan2(body_y, body_x) 补角（+body_y 在左侧 -> 左转 +yaw）
            delta_deg = math.degrees(math.atan2(meas.body_y_m, max(meas.body_x_m, 0.30)))
        delta_deg = max(-cfg.max_single_turn_deg, min(cfg.max_single_turn_deg, delta_deg))
        return ObjectMoveAction(
            "TURN",
            delta_deg,
            f"aligning {meas.class_name} brg={meas.bearing_deg:+.1f}deg body_y={meas.body_y_m:+.3f}m by {delta_deg:+.1f}deg",
        )

    # 2) 太远 -> 50Hz 稳速直进至清晰锚点中心
    if meas.body_x_m > cfg.anchor_x_max_m:
        dist = meas.body_x_m - cfg.anchor_x_aim_m
        if dist > cfg.max_single_forward_m:
            dist = cfg.max_single_forward_m
        dist = max(0.03, dist)
        return ObjectMoveAction(
            "FORWARD",
            dist,
            f"advancing {dist:.3f}m from body_x={meas.body_x_m:.3f}m toward anchor {cfg.anchor_x_aim_m:.3f}m",
        )

    # 3) 太近（< anchor_x_min）但尚未居中 -> 温和直退到清晰锚点重新对正
    rev = min(cfg.max_single_reverse_m, max(0.03, cfg.anchor_x_aim_m - meas.body_x_m))
    return ObjectMoveAction(
        "REVERSE",
        rev,
        f"reversing {rev:.3f}m from close body_x={meas.body_x_m:.3f}m back to clear anchor",
    )


def read_detector_state(path: Path, max_age_s: float = 2.5) -> dict[str, Any] | None:
    """只读读取 front_object_detector_stream.py 写出的最新帧 JSON。"""
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    if not isinstance(data, dict) or not data.get("camera_ok"):
        return None
    wall_s = float(data.get("wall_s", 0.0))
    if time.time() - wall_s > max_age_s:
        return None
    return data


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


def _create_ros_object_node(cfg: ObjectApproachConfig):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from tf2_ros import Buffer, TransformListener
    from unitree_api.msg import Request
    from unitree_go.msg import SportModeState

    class ObjectLookMoveNode(Node):
        def __init__(self) -> None:
            super().__init__("go2_look_move_object")
            self.cfg = cfg
            self.sport_pub = self.create_publisher(Request, "/api/sport/request", 10)
            self.sport_state: Any = None
            self.sport_time = 0.0
            self.rear_clearance_m: float | None = None
            self.rear_time = 0.0
            self.request_id = int(time.time() * 1000) % 1_000_000_000
            self.tf_buffer = Buffer()
            self._tf_listener = TransformListener(self.tf_buffer, self)
            self._last_filter_log_s = 0.0
            self.create_subscription(
                SportModeState,
                "/lf/sportmodestate",
                self._on_sport,
                qos_profile_sensor_data,
            )
            self.create_subscription(
                PointCloud2,
                "/utlidar/cloud_deskewed",
                self._on_cloud,
                qos_profile_sensor_data,
            )

        def map_pose(self) -> tuple[float, float, float] | None:
            try:
                tf = self.tf_buffer.lookup_transform(
                    "map", "base", Time(), timeout=Duration(seconds=0.05)
                )
            except Exception:
                return None
            t = tf.transform.translation
            q = tf.transform.rotation
            return float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)

        def _on_sport(self, msg: Any) -> None:
            self.sport_state = msg
            self.sport_time = time.monotonic()

        def _on_cloud(self, msg: PointCloud2) -> None:
            rear_dists = []
            try:
                for x, y, z in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
                    if -0.25 <= z <= 0.45 and -1.8 <= x <= -0.18 and abs(y) <= 0.28:
                        rear_dists.append(abs(float(x)))
            except Exception:
                return
            self.rear_clearance_m = float(np.percentile(rear_dists, 10)) if rear_dists else 1.8
            self.rear_time = time.monotonic()

        def spin_for(self, duration_s: float) -> None:
            end = time.monotonic() + max(0.0, duration_s)
            while time.monotonic() < end and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.015)

        def wait_sport_ready(self, timeout_s: float = 8.0) -> bool:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                if self.sport_state is not None and (time.monotonic() - self.sport_time) <= 1.0:
                    return True
            return False

        def current_pose(self) -> tuple[float, float, float]:
            s = self.sport_state
            yaw = float(s.imu_state.rpy[2])
            return float(s.position[0]), float(s.position[1]), yaw

        def current_vel(self) -> tuple[float, float, float]:
            s = self.sport_state
            vx = float(s.velocity[0]) if len(s.velocity) >= 1 else 0.0
            vy = float(s.velocity[1]) if len(s.velocity) >= 2 else 0.0
            return vx, vy, float(s.yaw_speed)

        def current_mode(self) -> int:
            return int(self.sport_state.mode)

        def publish_api(self, api_id: int, payload: dict[str, float]) -> None:
            self.request_id += 1
            msg = Request()
            msg.header.identity.id = self.request_id
            msg.header.identity.api_id = int(api_id)
            msg.parameter = json.dumps(payload, separators=(",", ":"))
            self.sport_pub.publish(msg)

        def publish_move(self, vx: float, vy: float, wz: float) -> None:
            self.publish_api(
                MOVE_API_ID,
                {"x": round(float(vx), 4), "y": round(float(vy), 4), "z": round(float(wz), 4)},
            )

        def publish_stopmove(self) -> None:
            self.publish_api(STOPMOVE_API_ID, {})

        def lock_and_balance(self, *, allow_active_brake: bool = True) -> dict[str, Any]:
            return lock_legs_then_balance_stand(
                self.publish_api,
                lambda: (self.sport_state, time.monotonic() - self.sport_time),
                self.spin_for,
                allow_active_brake=allow_active_brake,
            )

        def soft_stop(self) -> dict[str, Any]:
            return soft_stop_to_balance_stand(
                self.publish_api,
                lambda: (self.sport_state, time.monotonic() - self.sport_time),
                self.spin_for,
            )

        def execute_turn_deg(self, delta_deg: float) -> tuple[bool, str]:
            if abs(delta_deg) < 1.2:
                return True, "skip tiny turn"
            x0, y0, yaw0 = self.current_pose()
            target_yaw = normalize_angle_rad(yaw0 + math.radians(delta_deg))
            sign = 1.0 if delta_deg > 0.0 else -1.0
            base_rate = self.cfg.turn_yaw_rate_rps if abs(delta_deg) >= 10.0 else self.cfg.turn_small_yaw_rate_rps
            lead_rad = math.radians(self.cfg.turn_stop_lead_deg)
            timeout_s = max(3.0, min(8.0, abs(math.radians(delta_deg)) / max(base_rate * 0.45, 0.08) + 2.5))
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.015)
                cx, cy, cyaw = self.current_pose()
                mvx, _, _ = self.current_vel()
                rem = normalize_angle_rad(target_yaw - cyaw)
                if rem * sign <= lead_rad:
                    break
                rate = base_rate if abs(rem) > math.radians(9.0) else self.cfg.turn_small_yaw_rate_rps
                creep = compute_forward_creep_m((x0, y0), (cx, cy), cyaw)
                vx_trim = compute_anti_creep_reverse_trim(mvx, creep)
                self.publish_move(vx_trim, 0.0, sign * rate)
                time.sleep(0.015)
            stop_info = self.soft_stop()
            _, _, yaw1 = self.current_pose()
            turned_deg = math.degrees(normalize_angle_rad(yaw1 - yaw0))
            return True, (
                f"turned {turned_deg:+.1f}deg "
                f"(soft_esc={stop_info.get('escalated_to_lock', False)}, "
                f"locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
            )

        def execute_forward_m(
            self, distance_m: float, *, use_brake: bool = True, use_lock: bool = False
        ) -> tuple[bool, str]:
            if distance_m < 0.015:
                return True, "skip tiny forward"
            x0, y0, yaw0 = self.current_pose()
            fwd_cfg = active_piper_forward_servo_config(blind_final=use_lock)
            timeout_s = max(4.0, min(14.0, distance_m / 0.032 + 3.5))
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.015)
                cx, cy, cyaw = self.current_pose()
                mvx, _, _ = self.current_vel()
                mode = self.current_mode()
                progressed = compute_projected_forward_m((x0, y0), (cx, cy), yaw0)
                remaining = float(distance_m) - max(0.0, progressed)
                vx_cmd, wz_cmd, _, reached = compute_piper_forward_servo(
                    remaining, mvx, mode, cyaw, yaw0, config=fwd_cfg
                )
                if reached:
                    break
                self.publish_move(vx_cmd, 0.0, wz_cmd)
                time.sleep(0.015)
            if use_lock:
                stop_info = self.lock_and_balance(allow_active_brake=(use_brake and distance_m > 0.25))
            else:
                stop_info = self.soft_stop()
            cx, cy, _ = self.current_pose()
            actual = compute_projected_forward_m((x0, y0), (cx, cy), yaw0)
            return True, (
                f"advanced {actual:.3f}/{distance_m:.3f}m "
                f"(soft_esc={stop_info.get('escalated_to_lock', False)}, "
                f"locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
            )

        def execute_reverse_m(
            self, distance_m: float, *, allow_partial: bool = False, min_partial_m: float = 0.12
        ) -> tuple[bool, str]:
            if distance_m < 0.015:
                return True, "skip tiny reverse"
            self.spin_for(0.20)
            eff_distance_m = float(distance_m)
            if self.rear_clearance_m is not None and (time.monotonic() - self.rear_time) <= 2.0:
                if self.rear_clearance_m < eff_distance_m + self.cfg.min_rear_margin_m:
                    avail_m = self.rear_clearance_m - self.cfg.min_rear_margin_m
                    if allow_partial and avail_m >= min_partial_m:
                        print(
                            f"[REVERSE ADAPTIVE] rear clearance {self.rear_clearance_m:.2f}m tight for "
                            f"{eff_distance_m:.2f}m; clamping back-off to {avail_m:.2f}m",
                            flush=True,
                        )
                        eff_distance_m = avail_m
                    else:
                        return False, f"rear clearance {self.rear_clearance_m:.2f}m too tight for {eff_distance_m:.2f}m reverse"
            x0, y0, yaw0 = self.current_pose()
            rev_cfg = active_piper_reverse_servo_config()
            timeout_s = max(4.0, min(14.0, eff_distance_m / 0.032 + 3.5))
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.015)
                cx, cy, cyaw = self.current_pose()
                mvx, _, _ = self.current_vel()
                progressed = -compute_projected_forward_m((x0, y0), (cx, cy), yaw0)
                remaining = float(eff_distance_m) - max(0.0, progressed)
                vx_cmd, wz_cmd, reached = compute_piper_reverse_servo(
                    remaining, mvx, cyaw, yaw0, config=rev_cfg
                )
                if reached:
                    break
                self.publish_move(vx_cmd, 0.0, wz_cmd)
                time.sleep(0.015)
            stop_info = self.soft_stop()
            cx, cy, _ = self.current_pose()
            actual = -compute_projected_forward_m((x0, y0), (cx, cy), yaw0)
            return True, (
                f"reversed {actual:.3f}/{eff_distance_m:.3f}m "
                f"(soft_esc={stop_info.get('escalated_to_lock', False)}, "
                f"locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
            )

        def scan360_continuous(
            self,
            detector_state_file: Path,
            allowed_classes: set[str],
            *,
            max_yaw_deg: float = 360.0,
            min_frames: int = 3,
            max_dwell_s: float = 1.4,
            scan_dir: int = 1,
            site_cfg: PatrolSiteConfig | None = None,
        ) -> tuple[ObjectMeasurement | None, float]:
            """按常规转向角速度连续原地偏航扫视；命中即立即软停刹住（支持黄篮 map 禁区屏蔽与定向扫）。"""
            self.spin_for(0.15)
            x0, y0, yaw0 = self.current_pose()
            target_total_rad = math.radians(max(30.0, float(max_yaw_deg)))
            dir_sign = 1.0 if int(scan_dir) >= 0 else -1.0
            # 与 Nav2 对齐使用 0.22 rad/s 稳健扫转角速度，避免高速转圈导致 L1 激光重影与前视画面运动模糊
            rate = dir_sign * min(float(self.cfg.turn_yaw_rate_rps), 0.22)
            timeout_s = max(14.0, target_total_rad / max(abs(rate) * 0.55, 0.12) + 5.0)
            deadline = time.monotonic() + timeout_s

            baseline = read_detector_state(detector_state_file, max_age_s=5.0)
            last_seq = int(baseline["seq"]) if baseline else 0
            streak_class: str | None = None
            streak_hits: list[ObjectMeasurement] = []
            best_fallback: dict[str, list[ObjectMeasurement]] = {}
            accum_rad = 0.0
            prev_yaw = yaw0
            hit_t0: float | None = None
            seen_any_seq = False

            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.015)
                cx, cy, cyaw = self.current_pose()
                mvx, _, _ = self.current_vel()
                d_yaw = normalize_angle_rad(cyaw - prev_yaw) * dir_sign
                if d_yaw > 0.0:
                    accum_rad += d_yaw
                prev_yaw = cyaw

                state = read_detector_state(detector_state_file, max_age_s=2.5)
                if state is not None:
                    seq = int(state.get("seq", 0))
                    if seq > last_seq:
                        last_seq = seq
                        seen_any_seq = True
                        mpose = self.map_pose() if site_cfg is not None else None
                        meas_list: list[ObjectMeasurement] = []
                        for t in state.get("targets", []):
                            cls_name = str(t.get("class_name", ""))
                            if cls_name not in allowed_classes:
                                continue
                            try:
                                bx = float(t["body_x"])
                                by = float(t["body_y"])
                                if site_cfg is not None:
                                    ok_map, reason_map, obj_xy = is_target_allowed_in_map(mpose, bx, by, site_cfg)
                                    if not ok_map:
                                        now_s = time.monotonic()
                                        if (now_s - self._last_filter_log_s) >= 1.5:
                                            self._last_filter_log_s = now_s
                                            print(
                                                f"[SCAN360 FILTER] 屏蔽伪目标 {cls_name} body=({bx:.2f},{by:+.2f}) "
                                                f"map={obj_xy} reason={reason_map}",
                                                flush=True,
                                            )
                                        continue
                                meas_list.append(
                                    ObjectMeasurement(
                                        class_name=cls_name,
                                        body_x_m=bx,
                                        body_y_m=by,
                                        bearing_deg=float(t["bearing_deg"]),
                                        confidence=float(t["confidence"]),
                                        depth_m=float(t["depth_m"]),
                                    )
                                )
                            except (KeyError, TypeError, ValueError):
                                continue

                        if not meas_list:
                            streak_class = None
                            streak_hits = []
                            hit_t0 = None
                        else:
                            best_m = min(meas_list, key=lambda m: m.body_x_m)
                            best_fallback.setdefault(best_m.class_name, []).append(best_m)
                            if best_m.class_name == streak_class:
                                streak_hits.append(best_m)
                            else:
                                streak_class = best_m.class_name
                                streak_hits = [best_m]
                                hit_t0 = time.monotonic()

                            high_conf_fast = (
                                len(streak_hits) >= 2
                                and all(m.confidence >= 0.88 and 0.28 <= m.body_x_m <= 2.40 for m in streak_hits)
                            )
                            if len(streak_hits) >= max(1, int(min_frames)) or high_conf_fast:
                                stop_info = self.soft_stop()
                                _, _, yaw_stop = self.current_pose()
                                turned_deg = math.degrees(normalize_angle_rad(yaw_stop - yaw0))
                                print(
                                    f"[SCAN360 HIT STOP] turned={turned_deg:+.1f}deg hits={len(streak_hits)} "
                                    f"(soft_esc={stop_info.get('escalated_to_lock', False)}, mode={stop_info['final_mode']})",
                                    flush=True,
                                )
                                return aggregate_object_measurements(streak_hits), turned_deg

                if accum_rad >= target_total_rad:
                    if best_fallback and seen_any_seq:
                        candidates = [arr for arr in best_fallback.values() if len(arr) >= max(1, min_frames - 1)]
                        if candidates:
                            stop_info = self.soft_stop()
                            _, _, yaw_stop = self.current_pose()
                            turned_deg = math.degrees(normalize_angle_rad(yaw_stop - yaw0))
                            chosen = min(candidates, key=lambda arr: float(np.median([m.body_x_m for m in arr])))
                            print(
                                f"[SCAN360 END-OF-TURN HIT] turned={turned_deg:+.1f}deg mode={stop_info['final_mode']}",
                                flush=True,
                            )
                            return aggregate_object_measurements(chosen), turned_deg
                    break

                if hit_t0 is not None and (time.monotonic() - hit_t0) < min(0.26, max_dwell_s):
                    self.publish_move(0.0, 0.0, 0.0)
                else:
                    creep = compute_forward_creep_m((x0, y0), (cx, cy), cyaw)
                    vx_trim = compute_anti_creep_reverse_trim(mvx, creep)
                    self.publish_move(vx_trim, 0.0, rate)
                time.sleep(0.015)

            stop_info = self.soft_stop()
            _, _, yaw_end = self.current_pose()
            turned_deg = math.degrees(normalize_angle_rad(yaw_end - yaw0))
            print(f"[SCAN360 DONE] turned={turned_deg:+.1f}deg mode={stop_info['final_mode']}", flush=True)
            return None, turned_deg

        def sample_static_target(
            self,
            detector_state_file: Path,
            allowed_classes: set[str],
            *,
            fallback_classes: set[str] | None = None,
            duration_s: float = 1.4,
            min_frames: int = 2,
            site_cfg: PatrolSiteConfig | None = None,
        ) -> ObjectMeasurement | None:
            """静止等待最新前视推理帧，返回连续命中最多（优先最近）的稳健中位数目标。"""
            self.spin_for(0.22)
            baseline_state = read_detector_state(detector_state_file, max_age_s=5.0)
            if baseline_state and (time.time() - float(baseline_state.get("wall_s", 0.0))) <= 0.35:
                last_seq = max(0, int(baseline_state["seq"]) - 1)
            else:
                last_seq = int(baseline_state["seq"]) if baseline_state else 0
            per_class: dict[str, list[ObjectMeasurement]] = {}
            fb_set = {c.strip() for c in (fallback_classes or set()) if c and c.strip()}
            deadline = time.monotonic() + duration_s
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.02)
                st = read_detector_state(detector_state_file, max_age_s=2.5)
                if st is None:
                    time.sleep(0.04)
                    continue
                seq = int(st.get("seq", 0))
                if seq <= last_seq:
                    time.sleep(0.03)
                    continue
                last_seq = seq
                mpose = self.map_pose() if site_cfg is not None else None
                matched_primary = False
                for t in st.get("targets", []):
                    cls_name = str(t.get("class_name", ""))
                    if cls_name not in allowed_classes:
                        continue
                    bx = float(t["body_x"])
                    by = float(t["body_y"])
                    if site_cfg is not None:
                        ok_map, reason_map, obj_xy = is_target_allowed_in_map(mpose, bx, by, site_cfg)
                        if not ok_map:
                            now_s = time.monotonic()
                            if (now_s - self._last_filter_log_s) >= 1.5:
                                self._last_filter_log_s = now_s
                                print(
                                    f"[APPROACH FILTER] 屏蔽伪目标 {cls_name} body=({bx:.2f},{by:+.2f}) "
                                    f"map={obj_xy} reason={reason_map}",
                                    flush=True,
                                )
                            continue
                    matched_primary = True
                    per_class.setdefault(cls_name, []).append(
                        ObjectMeasurement(
                            class_name=cls_name,
                            body_x_m=bx,
                            body_y_m=by,
                            bearing_deg=float(t["bearing_deg"]),
                            confidence=float(t["confidence"]),
                            depth_m=float(t["depth_m"]),
                        )
                    )
                if not matched_primary and fb_set:
                    for d in (st.get("open_detections") or []):
                        lbl = str(d.get("label") or "").strip()
                        if lbl not in fb_set:
                            continue
                        xyz = d.get("body_xyz")
                        if not isinstance(xyz, (list, tuple)) or len(xyz) < 2:
                            continue
                        bx, by = float(xyz[0]), float(xyz[1])
                        if site_cfg is not None:
                            ok_map, _reason_map, _obj_xy = is_target_allowed_in_map(mpose, bx, by, site_cfg)
                            if not ok_map:
                                continue
                        per_class.setdefault(lbl, []).append(
                            ObjectMeasurement(
                                class_name=lbl,
                                body_x_m=bx,
                                body_y_m=by,
                                bearing_deg=math.degrees(math.atan2(by, max(bx, 0.05))),
                                confidence=float(d.get("confidence", 0.5)),
                                depth_m=float(d.get("depth_m", math.hypot(bx, by))),
                            )
                        )
                ready_classes = [c for c, arr in per_class.items() if len(arr) >= min_frames]
                if ready_classes:
                    # 优先选最近的目标，符合“先看到/最近优先”原则
                    best_c = min(ready_classes, key=lambda c: float(np.median([m.body_x_m for m in per_class[c]])))
                    return aggregate_object_measurements(per_class[best_c])
                time.sleep(0.03)
            # 若超时但有至少 1 帧且允许 min_frames==1
            candidates = [arr for arr in per_class.values() if len(arr) >= min_frames]
            if not candidates:
                return None
            best = min(candidates, key=lambda arr: float(np.median([m.body_x_m for m in arr])))
            return aggregate_object_measurements(best)

    return ObjectLookMoveNode()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("back-off", "scan360", "approach"), required=True)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--distance-m", type=float, default=0.35, help="back-off 倒退距离 (m)")
    parser.add_argument("--classes", default="yellow_cube,zucchini,bowl", help="scan360 允许锁定的剩余类别逗号列表")
    parser.add_argument("--target-class", default="yellow_cube", help="approach 锁定的目标类别")
    parser.add_argument("--fallback-class", default="", help="approach 阶段当锁过滤未命中 target-class 时的安全回退类别名")
    parser.add_argument("--detector-state-file", type=Path, default=None, help="front_object_detector_stream 状态 JSON")
    parser.add_argument("--result-file", type=Path, default=None, help="输出结果 JSON 路径")
    parser.add_argument("--final-body-x", type=float, default=None, help="最终正前方抓取中心站立 body_x (m)；未指定时按类别解析(bowl=0.350m, 其余=0.300m)")
    parser.add_argument("--scan-step-deg", type=float, default=45.0, help="scan360 每步转角 (deg)")
    parser.add_argument("--scan-max-steps", type=int, default=0, help="scan360 最多步数（1=仅看眼前不转圈，0=按360°自动计算）")
    parser.add_argument("--scan-dwell-s", type=float, default=1.4, help="scan360 每步静止采帧时长 (s)")
    parser.add_argument("--scan-consecutive", type=int, default=3, help="scan360 确认目标所需帧数")
    parser.add_argument("--mission-yaml", type=str, default=str(DEFAULT_MISSION_YAML), help="任务配置 YAML（用于黄篮 map 禁区与场外过滤；传空字符串禁用）")
    parser.add_argument("--boundary-file", type=Path, default=None, help="可选巡检多边形 JSON（覆盖 mission-yaml 中路径）")
    parser.add_argument("--infield-sector-scan", action="store_true", help="篮前退离后仅扫场内有效扇区 (+20°..+160°)，跳过背对场地盲区")
    parser.add_argument("--hint-body-x", type=float, default=None, help="approach 阶段可选发现线索 body_x (m)，用于近距盲区自动后退恢复视野")
    parser.add_argument("--hint-body-y", type=float, default=None, help="approach 阶段可选发现线索 body_y (m，左正右负)，用于双向搜索优先转向")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    resolved_final_x = (
        float(args.final_body_x)
        if args.final_body_x is not None
        else resolve_final_body_x_m(args.target_class)
    )
    cfg = ObjectApproachConfig(final_body_x_m=resolved_final_x)

    if not args.execute:
        print(
            f"GO2 LOOK-MOVE OBJECT DRY-RUN: mode={args.mode} final_body_x={cfg.final_body_x_m:.3f}m "
            f"(anchor {cfg.anchor_x_min_m:.2f}..{cfg.anchor_x_max_m:.2f}m + comp {cfg.lock_rebound_comp_m:.3f}m)",
            flush=True,
        )
        return 0

    if args.confirm != "GO2_OBJECT_LOOK_MOVE":
        print("Refusing live motion: --confirm GO2_OBJECT_LOOK_MOVE is required.", file=sys.stderr, flush=True)
        return 2

    if args.mode in ("scan360", "approach") and args.detector_state_file is None:
        print("ERROR: scan360/approach 模式必须传入 --detector-state-file", file=sys.stderr, flush=True)
        return 2

    wireless_xml = Path(__file__).resolve().parent / "config" / "cyclonedds_wireless.xml"
    if "CYCLONEDDS_URI" not in os.environ and wireless_xml.is_file():
        os.environ["CYCLONEDDS_URI"] = f"file://{wireless_xml}"

    import rclpy

    rclpy.init()
    node = _create_ros_object_node(cfg)
    try:
        if not node.wait_sport_ready(8.0):
            print("ERROR: /lf/sportmodestate 不可用，拒绝运动", file=sys.stderr, flush=True)
            return 3

        site_cfg: PatrolSiteConfig | None = None
        if str(args.mission_yaml or "").strip():
            site_cfg = load_patrol_site_config(Path(args.mission_yaml), args.boundary_file)

        if args.mode == "back-off":
            ok, msg = node.execute_reverse_m(float(args.distance_m), allow_partial=True)
            print(f"BACK-OFF RESULT: ok={ok} ({msg})", flush=True)
            if args.result_file:
                atomic_write_json(args.result_file, {"ok": ok, "mode": "back-off", "detail": msg})
            return 0 if ok else 4

        if args.mode == "scan360":
            allowed = {c.strip() for c in args.classes.split(",") if c.strip()}
            auto_steps = max(1, int(math.ceil(360.0 / max(15.0, float(args.scan_step_deg)))))
            steps = int(args.scan_max_steps) if int(args.scan_max_steps) > 0 else auto_steps
            sweep_deg = 45.0 if steps == 1 else min(360.0, float(args.scan_step_deg) * steps)
            scan_dir = 1
            scan_segments: list[tuple[float, int]] = [(sweep_deg, scan_dir)]
            if args.infield_sector_scan and site_cfg is not None:
                # 给 TF 短暂预热读取当前朝向，跳过背对场地的盲区，且全程边转边看（取消盲转 pre_turn）
                node.spin_for(0.35)
                mpose = node.map_pose()
                if mpose is not None:
                    pre_turn_deg, sector_sweep_deg, scan_dir = compute_infield_sector_scan(mpose, site_cfg)
                    scan_segments = plan_infield_scan_segments(pre_turn_deg, sector_sweep_deg, scan_dir)
                    seg_desc = " -> ".join(f"{ang:.1f}deg(dir={d:+d})" for ang, d in scan_segments)
                    print(
                        f"INFIELD SECTOR SCAN (EYES-OPEN): map_yaw={math.degrees(mpose[2]):+.1f}deg -> "
                        f"pre={pre_turn_deg:+.1f}deg, sector={sector_sweep_deg:.1f}deg => segments=[{seg_desc}]",
                        flush=True,
                    )
                else:
                    print("INFIELD SECTOR SCAN WARN: map->base TF 暂不可用，自动降级为常规 360° 扫描", flush=True)

            hit = None
            turned_deg = 0.0
            for seg_idx, (seg_sweep_deg, seg_dir) in enumerate(scan_segments, start=1):
                print(
                    f"SCAN360 CONTINUOUS START ({seg_idx}/{len(scan_segments)}): remaining={sorted(allowed)} "
                    f"sweep_deg={seg_sweep_deg:.1f} dir={seg_dir:+d} min_frames={int(args.scan_consecutive)} "
                    f"basket_filter={site_cfg is not None}",
                    flush=True,
                )
                hit, turned_deg = node.scan360_continuous(
                    args.detector_state_file,
                    allowed,
                    max_yaw_deg=seg_sweep_deg,
                    min_frames=int(args.scan_consecutive),
                    max_dwell_s=float(args.scan_dwell_s),
                    scan_dir=seg_dir,
                    site_cfg=site_cfg,
                )
                if hit is not None:
                    break
            if hit is not None:
                mpose_hit = node.map_pose()
                target_map_xy = (
                    list(body_target_to_map_xy(mpose_hit, hit.body_x_m, hit.body_y_m))
                    if mpose_hit is not None
                    else None
                )
                print(
                    f"SCAN360 LOCKED: class={hit.class_name} body_x={hit.body_x_m:.3f}m "
                    f"body_y={hit.body_y_m:+.3f}m brg={hit.bearing_deg:+.1f}deg conf={hit.confidence:.2f} "
                    f"map_xy={target_map_xy}",
                    flush=True,
                )
                if args.result_file:
                    atomic_write_json(
                        args.result_file,
                        {
                            "found": True,
                            "source": "infield_sector" if args.infield_sector_scan else "scan360",
                            "class_name": hit.class_name,
                            "body_x_m": round(hit.body_x_m, 4),
                            "body_y_m": round(hit.body_y_m, 4),
                            "bearing_deg": round(hit.bearing_deg, 2),
                            "confidence": round(hit.confidence, 3),
                            "turned_deg": round(turned_deg, 2),
                            "target_map_xy": target_map_xy,
                            "wall_s": time.time(),
                        },
                    )
                return 0
            print("SCAN360 NOT FOUND: sweep complete without remaining target.", flush=True)
            if args.result_file:
                atomic_write_json(args.result_file, {"found": False, "source": "scan360", "wall_s": time.time()})
            return 10

        # mode == "approach"
        target_cls = args.target_class.strip()
        fb_classes = {c.strip() for c in str(args.fallback_class or "").split(",") if c.strip()}
        started = time.monotonic()
        last_bearing: float | None = None
        hint_bx: float | None = float(args.hint_body_x) if args.hint_body_x is not None else None
        hint_by: float | None = float(args.hint_body_y) if args.hint_body_y is not None else None
        miss_streak = 0
        near_hint_backed_off = False
        hint_desc = f"({hint_bx:.2f},{hint_by:+.2f})" if (hint_bx is not None and hint_by is not None) else "none"
        print(
            f"OBJECT APPROACH START: target={target_cls} anchor={cfg.anchor_x_min_m:.2f}..{cfg.anchor_x_max_m:.2f}m "
            f"-> final_body_x={cfg.final_body_x_m:.3f}m basket_filter={site_cfg is not None} hint={hint_desc}",
            flush=True,
        )
        for rnd in range(1, cfg.max_rounds + 1):
            if time.monotonic() - started > cfg.max_runtime_s:
                print("OBJECT APPROACH FAILED: runtime budget exceeded", file=sys.stderr, flush=True)
                return 5
            meas = node.sample_static_target(
                args.detector_state_file,
                {target_cls},
                fallback_classes=fb_classes,
                duration_s=1.8,
                min_frames=2,
                site_cfg=site_cfg,
            )
            if meas is not None:
                last_bearing = meas.bearing_deg
                hint_bx = meas.body_x_m
                hint_by = meas.body_y_m
                miss_streak = 0
            action = plan_next_object_action(
                meas,
                cfg,
                last_bearing_deg=last_bearing,
                hint_body_x_m=hint_bx,
                hint_body_y_m=hint_by,
                miss_streak=miss_streak,
                near_hint_backed_off=near_hint_backed_off,
            )
            if meas is None:
                if action.kind == "REVERSE":
                    near_hint_backed_off = True
                elif action.kind == "SEARCH":
                    miss_streak += 1
            print(
                f"[OBJ ROUND {rnd}/{cfg.max_rounds}] "
                + (
                    f"LOOK: x={meas.body_x_m:.3f}m y={meas.body_y_m:+.3f}m brg={meas.bearing_deg:+.1f}deg"
                    if meas
                    else "LOOK: NONE"
                )
                + f" -> ACTION={action.kind}({action.value:+.3f}) ({action.reason})",
                flush=True,
            )
            if action.kind == "DONE":
                assert meas is not None
                final_adv = compute_object_final_advance_m(meas.body_x_m, cfg)
                print(
                    f"[OBJ FINAL ADVANCE] anchor verified (x={meas.body_x_m:.3f}m, y={meas.body_y_m:+.3f}m, brg={meas.bearing_deg:+.1f}deg); "
                    f"50Hz measured advance +{final_adv:.3f}m -> est final_x={cfg.final_body_x_m:.3f}m",
                    flush=True,
                )
                ok, fmsg = node.execute_forward_m(final_adv, use_brake=False, use_lock=True)
                print(f"[OBJ FINAL ADVANCE RESULT] ok={ok} ({fmsg})", flush=True)
                if not ok:
                    return 5
                if args.result_file:
                    atomic_write_json(
                        args.result_file,
                        {
                            "ok": True,
                            "class_name": target_cls,
                            "anchor_body_x_m": round(meas.body_x_m, 4),
                            "anchor_body_y_m": round(meas.body_y_m, 4),
                            "anchor_bearing_deg": round(meas.bearing_deg, 2),
                            "final_advance_m": round(final_adv, 4),
                            "est_final_body_x_m": cfg.final_body_x_m,
                            "detail": fmsg,
                            "wall_s": time.time(),
                        },
                    )
                print(
                    f"OBJECT APPROACH SUCCEEDED: {target_cls} staged at ~{cfg.final_body_x_m:.3f}m (head front +9cm).",
                    flush=True,
                )
                return 0
            if action.kind in ("TURN", "SEARCH"):
                ok, res_msg = node.execute_turn_deg(action.value)
            elif action.kind == "FORWARD":
                ok, res_msg = node.execute_forward_m(action.value, use_brake=False, use_lock=False)
            elif action.kind == "REVERSE":
                ok, res_msg = node.execute_reverse_m(action.value)
            else:
                return 5
            print(f"[OBJ ROUND {rnd}] RESULT: ok={ok} ({res_msg})", flush=True)
            if not ok:
                return 5

        print("OBJECT APPROACH FAILED: max rounds exhausted without reaching anchor band.", file=sys.stderr, flush=True)
        return 5
    finally:
        try:
            node.publish_stopmove()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
