#!/usr/bin/env python3
"""统一 Look-Move-Lock-Verify 50Hz 视觉精停控制器（适配 Go2 EDU + 背负 PiPER-L + 无线双 D435i）。

核心架构（摒弃 2.3Hz 无线相机逐帧驱动多层旧状态机）：
1. Look（静止精确测量）：在完全静止（mode=1）时采集 2 帧前视 RGB-D，取稳健中位数得到精确的
   目标前缘深度 ``near_depth_m`` 与方位角 ``bearing_deg``；
2. Move（50Hz IMU/里程计一口气闭环执行）：
   - ``TURN``：直接锁定目标航向 ``target_yaw = cur_yaw + delta_yaw``，50Hz IMU 闭环以
     ``0.28 rad/s``（+ 只退不进防前溜阻尼）一口气转到位，不受 2.3Hz 相机延迟/偶发丢帧影响；
   - ``FORWARD``：50Hz 里程计实时追踪前向位移 + 背臂零偏闭环压速（3.5~5.5 cm/s）+ IMU 航向锁直，
     同时后台相机线程实时做近障/提前到达急停监督；
   - ``REVERSE``：验证后向激光净空后，50Hz 锁航向抗左偏直退所需厘米数；
3. Lock & Balance（刚柔结合零滑行制动）：每步到位瞬间立即执行
   ``反推消速 -> STOPMOVE(1003) -> StandUp(1004 / mode=6) 锁腿停稳消振 -> BalanceStand(1002 / mode=1)``；
4. Verify（静止复核）：切回 mode=1 静站后丢弃运动残影帧，重新静止采帧核验是否命中目标区间
   （黄篮默认 ``0.28..0.30 m`` 且 ``|bearing| <= 5.0°``）；未命中则自动补 1 次厘米级/度级微修正。

本控制器核心规划与 50Hz 执行原语与目标类别解耦，后续地面物体（黄色立方体/西葫芦/碗）
正面靠近趴下抓取可直接复用同一套引擎。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any

import numpy as np

from basket_approach_zone import BasketZoneConfig
from dashboard_telemetry import DashboardPublisher
from face_basket_in_place import (
    compute_anti_creep_reverse_trim,
    compute_forward_creep_m,
    compute_target_yaw_to_basket,
    front_obstacle_depth_m,
    load_basket_zone_from_yaml,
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


@dataclass(frozen=True, slots=True)
class TargetMeasurement:
    near_depth_m: float
    safety_depth_m: float
    bearing_deg: float
    confidence: float
    is_fragment: bool
    fills_lateral: bool
    bbox_xyxy: tuple[int, int, int, int]


@dataclass(frozen=True, slots=True)
class LookMoveConfig:
    target_depth_min_m: float = 0.28
    target_depth_max_m: float = 0.30
    target_depth_aim_m: float = 0.292
    target_bearing_deg: float = 5.0
    far_bearing_deg: float = 5.5
    # 远距一步拉进宽锚点带，减少中间停顿次数
    max_single_forward_m: float = 0.65
    max_single_reverse_m: float = 0.18
    turn_yaw_rate_rps: float = 0.35
    turn_small_yaw_rate_rps: float = 0.24
    turn_stop_lead_deg: float = 1.5
    fragment_min_turn_deg: float = 8.0
    max_single_turn_deg: float = 48.0
    min_turn_clearance_m: float = 0.26
    min_rear_margin_m: float = 0.28
    front_obstacle_stop_m: float = 0.22
    emergency_safety_depth_m: float = 0.20
    max_rounds: int = 10
    max_runtime_s: float = 70.0
    sector_search_deg: float = 38.0


@dataclass(frozen=True, slots=True)
class LookMoveAction:
    kind: str  # DONE | TURN | FORWARD | REVERSE | SEARCH | BLOCKED
    value: float = 0.0  # TURN: delta_yaw_deg (+left/-right); FORWARD/REVERSE: distance_m (>0)
    bearing_hint_deg: float | None = None
    reason: str = ""


def aggregate_static_measurements(samples: list[TargetMeasurement]) -> TargetMeasurement | None:
    """将静止采集的多帧目标测量取稳健中位数，过滤单帧深度毛刺。"""
    valid = [
        s
        for s in samples
        if all(
            math.isfinite(v)
            for v in (s.near_depth_m, s.safety_depth_m, s.bearing_deg, s.confidence)
        )
        and s.confidence >= 0.70
        and 0.10 <= s.near_depth_m <= 2.20
    ]
    if not valid:
        return None
    near_med = float(np.median([s.near_depth_m for s in valid]))
    safe_med = float(np.median([s.safety_depth_m for s in valid]))
    brg_med = float(np.median([s.bearing_deg for s in valid]))
    conf_med = float(np.median([s.confidence for s in valid]))
    # 多数投票决定是否切边/满屏
    frag_votes = sum(1 for s in valid if s.is_fragment)
    full_votes = sum(1 for s in valid if s.fills_lateral)
    return TargetMeasurement(
        near_depth_m=near_med,
        safety_depth_m=safe_med,
        bearing_deg=brg_med,
        confidence=conf_med,
        is_fragment=(frag_votes > len(valid) / 2.0),
        fills_lateral=(full_votes >= max(1, len(valid) // 2)),
        bbox_xyxy=valid[-1].bbox_xyxy,
    )


def plan_next_look_move_action(
    meas: TargetMeasurement | None,
    config: LookMoveConfig | None = None,
) -> LookMoveAction:
    """根据当前静止精确测量决定下一步唯一动作（纯函数、无隐式状态机）。"""
    cfg = config or LookMoveConfig()
    if meas is None:
        return LookMoveAction("SEARCH", cfg.sector_search_deg, None, "target not visible in static look")

    if not all(math.isfinite(v) for v in (meas.near_depth_m, meas.safety_depth_m, meas.bearing_deg)):
        return LookMoveAction("BLOCKED", 0.0, None, "non-finite target measurement")

    if meas.safety_depth_m <= min(0.14, cfg.emergency_safety_depth_m):
        retreat_m = min(cfg.max_single_reverse_m, max(0.04, cfg.target_depth_aim_m - meas.near_depth_m))
        return LookMoveAction("REVERSE", retreat_m, None, f"emergency close safety={meas.safety_depth_m:.3f}m")

    in_depth_band = cfg.target_depth_min_m <= meas.near_depth_m <= cfg.target_depth_max_m
    img_w = max(640.0, float(meas.bbox_xyxy[2]))
    bbox_width_frac = max(0.0, float(meas.bbox_xyxy[2] - meas.bbox_xyxy[0])) / img_w
    eff_bearing_tol = (
        cfg.far_bearing_deg
        if meas.near_depth_m > cfg.target_depth_max_m
        else cfg.target_bearing_deg
    )
    close_broad_centered = (
        meas.near_depth_m <= max(0.36, cfg.target_depth_max_m)
        and bbox_width_frac >= 0.55
        and abs(meas.bearing_deg) <= max(eff_bearing_tol + 1.0, 6.0)
    )
    angle_ok = (
        meas.fills_lateral
        or close_broad_centered
        or (not meas.is_fragment and abs(meas.bearing_deg) <= eff_bearing_tol)
    )

    # 1. 距离与朝向同时命中 -> 完成
    if in_depth_band and angle_ok:
        return LookMoveAction(
            "DONE",
            0.0,
            meas.bearing_deg,
            f"verified in band {meas.near_depth_m:.3f}m, bearing={meas.bearing_deg:+.1f}deg",
        )

    # 2. 过近 (< min_depth) -> 优先 50Hz 锁航向直退回靶心
    if meas.near_depth_m < cfg.target_depth_min_m:
        retreat_m = min(
            cfg.max_single_reverse_m,
            max(0.015, cfg.target_depth_aim_m - meas.near_depth_m),
        )
        return LookMoveAction(
            "REVERSE",
            retreat_m,
            None,
            f"too close ({meas.near_depth_m:.3f}m < {cfg.target_depth_min_m:.2f}m); retreating {retreat_m:.3f}m",
        )

    # 3. 朝向未正（且非近距双边满屏）-> 50Hz IMU 一步转正
    if not angle_ok:
        # bearing > 0 目标在画面右侧 -> 顺时针右转 (delta_yaw < 0)
        raw_mag = abs(meas.bearing_deg)
        if meas.is_fragment and meas.near_depth_m > 0.38:
            turn_mag = max(raw_mag, cfg.fragment_min_turn_deg)
        else:
            turn_mag = max(raw_mag, 3.0)
        turn_mag = min(cfg.max_single_turn_deg, turn_mag)
        sign = -1.0 if meas.bearing_deg > 0.0 else 1.0
        return LookMoveAction(
            "TURN",
            sign * turn_mag,
            meas.bearing_deg,
            f"centering bearing={meas.bearing_deg:+.1f}deg (fragment={meas.is_fragment}) by {sign*turn_mag:+.1f}deg",
        )

    # 4. 已正对但距离偏远 (> max_depth) -> 50Hz 闭环压速+锁航向直线推进
    need_m = meas.near_depth_m - cfg.target_depth_aim_m
    step_m = min(cfg.max_single_forward_m, max(0.015, need_m))
    hint = None if (meas.is_fragment or meas.fills_lateral) else meas.bearing_deg
    return LookMoveAction(
        "FORWARD",
        step_m,
        hint,
        f"advancing {step_m:.3f}m from {meas.near_depth_m:.3f}m toward {cfg.target_depth_aim_m:.3f}m",
    )


def compute_final_blind_advance_m(
    anchor_near_depth_m: float,
    stop_depth_m: float,
    final_advance_m: float,
    lock_rebound_comp_m: float = 0.015,
) -> float:
    """在 D435i 清晰锚点(如 0.26..0.35m)验证通过后，计算最后一段 50Hz 精准前推距离。

    叠加 ``lock_rebound_comp_m`` (实测 ~1.5cm) 抵消 StandUp(1004) 锁腿抬头时的前视回缩。
    """
    if not all(
        math.isfinite(v)
        for v in (anchor_near_depth_m, stop_depth_m, final_advance_m, lock_rebound_comp_m)
    ):
        return 0.0
    if final_advance_m <= 0.0:
        return 0.0
    aim_final_m = max(0.14, (stop_depth_m - 0.008) - final_advance_m)
    need_m = max(0.0, anchor_near_depth_m - aim_final_m)
    if need_m <= 0.005:
        return 0.0
    return min(0.38, need_m + max(0.0, lock_rebound_comp_m))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument(
        "--config",
        type=Path,
        default=Path(__file__).resolve().parent / "config" / "real_mission.local.yaml",
    )
    parser.add_argument("--host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.117"))
    parser.add_argument("--port", type=int, default=5601)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--stop-depth", type=float, default=0.30)
    parser.add_argument(
        "--final-advance-m",
        type=float,
        default=0.0,
        help="measured 50Hz odom+heading final forward advance after visual anchor is verified (0..0.15 m)",
    )
    parser.add_argument("--stop-bearing", type=float, default=5.0)
    parser.add_argument("--max-runtime", type=float, default=55.0)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("output/autonomous_basket_docking"),
    )
    args = parser.parse_args()
    if not 0.0 <= float(args.final_advance_m) <= 0.15:
        parser.error("--final-advance-m must be in [0.0, 0.15] m")
    return args


def _run_live(args: argparse.Namespace, zone: BasketZoneConfig) -> int:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    from unitree_api.msg import Request
    from unitree_go.msg import SportModeState

    from basket_rgbd_detector import YellowBasketDetector
    from check_return_rear_clearance import rear_clearance
    from network_rgbd_source import TcpRgbdSource
    from return_maneuver_policy import usable_scan_range

    stop_depth_m = float(args.stop_depth)
    final_adv_m = float(args.final_advance_m)
    # 若启用终段 50Hz 精准前推，针对 40x28cm 黄篮将视觉清晰锚点放宽至 [0.26, 0.48]m (中心 0.36m)，
    # 避免反复碎步微调；最终落点仍由 anchor_near - aim_final + 0.015m 精确算齐至 ~0.19m。
    min_depth_m = (stop_depth_m - 0.04) if final_adv_m > 0.0 else (stop_depth_m - 0.02)
    max_depth_m = (stop_depth_m + 0.18) if final_adv_m > 0.0 else stop_depth_m
    aim_depth_m = (stop_depth_m + 0.06) if final_adv_m > 0.0 else (stop_depth_m - 0.008)
    cfg = LookMoveConfig(
        target_depth_min_m=min_depth_m,
        target_depth_max_m=max_depth_m,
        target_depth_aim_m=aim_depth_m,
        target_bearing_deg=float(args.stop_bearing),
        emergency_safety_depth_m=min(0.20, max(0.11, min_depth_m - 0.05)),
        front_obstacle_stop_m=min(0.22, max(0.14, min_depth_m - 0.04)),
        max_runtime_s=float(args.max_runtime) if float(args.max_runtime) > 0 else 55.0,
    )

    run_dir = args.output / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    log_path = run_dir / "docking.jsonl"
    dashboard = DashboardPublisher()

    class RgbdThread:
        def __init__(self, host: str, port: int, timeout_s: float) -> None:
            self.source = TcpRgbdSource(host=host, port=port, timeout_s=timeout_s)
            self.detector = YellowBasketDetector()
            self.lock = threading.Lock()
            self.stopping = threading.Event()
            self.thread: threading.Thread | None = None
            self.frame_seq = 0
            self.last_frame_at = 0.0
            self.last_frame_id = 0
            self.last_meas: TargetMeasurement | None = None
            self.last_front_depth_m: float | None = None
            self.error: str | None = None

        def start(self) -> None:
            self.source.start()
            first = self.source.read()
            self._handle(first)
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

        def _handle(self, frame) -> None:
            obs = self.detector.detect(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
            front_d = front_obstacle_depth_m(frame.aligned_depth_m)
            meas = (
                TargetMeasurement(
                    near_depth_m=float(obs.near_depth_m),
                    safety_depth_m=float(obs.safety_depth_m),
                    bearing_deg=float(obs.bearing_deg),
                    confidence=float(obs.confidence),
                    is_fragment=bool(obs.narrow_side_fragment),
                    fills_lateral=bool(obs.fills_lateral_view),
                    bbox_xyxy=tuple(int(v) for v in obs.bbox_xyxy),
                )
                if obs is not None
                else None
            )
            now = time.monotonic()
            with self.lock:
                self.frame_seq += 1
                self.last_frame_at = now
                self.last_frame_id = int(frame.frame_id)
                self.last_meas = meas
                self.last_front_depth_m = front_d
            dashboard.publish(
                {
                    "kind": "basket",
                    "frame_id": frame.frame_id,
                    "camera_timestamp_ms": frame.timestamp_ms,
                    "width": frame.color_bgr.shape[1],
                    "height": frame.color_bgr.shape[0],
                    "state": "look_move_dock",
                    "detections": (
                        [
                            {
                                "class_name": "yellow_basket",
                                "bbox_xyxy": list(meas.bbox_xyxy),
                                "confidence": meas.confidence,
                                "distance_m": meas.near_depth_m,
                                "bearing_deg": meas.bearing_deg,
                                "accepted": True,
                            }
                        ]
                        if meas is not None
                        else []
                    ),
                }
            )

        def _loop(self) -> None:
            try:
                while not self.stopping.is_set():
                    frame = self.source.read()
                    self._handle(frame)
            except Exception as exc:
                if not self.stopping.is_set():
                    self.error = f"{type(exc).__name__}: {exc}"

        def latest(self) -> tuple[int, float, int, TargetMeasurement | None, float | None]:
            with self.lock:
                return (
                    self.frame_seq,
                    self.last_frame_at,
                    self.last_frame_id,
                    self.last_meas,
                    self.last_front_depth_m,
                )

        def collect_static(
            self, after_monotonic: float, *, count: int = 2, timeout_s: float = 2.4
        ) -> list[TargetMeasurement]:
            """丢弃静止前在途帧，收集 ``count`` 帧完全静止后的新鲜目标测量。"""
            samples: list[TargetMeasurement] = []
            seen_frames = 0
            last_seq = -1
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and not self.stopping.is_set():
                if self.error is not None:
                    raise RuntimeError(self.error)
                seq, ts, _, meas, _ = self.latest()
                if seq != last_seq and ts > after_monotonic:
                    last_seq = seq
                    seen_frames += 1
                    if meas is not None:
                        samples.append(meas)
                    if len(samples) >= count or (seen_frames >= count + 1 and not samples):
                        break
                time.sleep(0.03)
            return samples

        def stop(self) -> None:
            self.stopping.set()
            self.source.stop()
            if self.thread is not None:
                self.thread.join(timeout=2.0)

    class LookMoveNode(Node):
        def __init__(self) -> None:
            super().__init__("go2_look_move_dock")
            self.pub = self.create_publisher(Request, "/api/sport/request", 10)
            self.latest_state: SportModeState | None = None
            self.latest_state_at = 0.0
            self.latest_scan: LaserScan | None = None
            self.latest_scan_at = 0.0
            self.create_subscription(SportModeState, "/lf/sportmodestate", self._on_state, 10)
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        def _on_state(self, msg: SportModeState) -> None:
            self.latest_state = msg
            self.latest_state_at = time.monotonic()

        def _on_scan(self, msg: LaserScan) -> None:
            self.latest_scan = msg
            self.latest_scan_at = time.monotonic()

        def ready(self) -> bool:
            return (
                self.latest_state is not None
                and self.pub.get_subscription_count() >= 1
                and (time.monotonic() - self.latest_state_at) <= 0.8
            )

        def kinematics(self) -> tuple[tuple[float, float], float, float, int] | None:
            st = self.latest_state
            if st is None or (time.monotonic() - self.latest_state_at) > 0.6:
                return None
            xy = (float(st.position[0]), float(st.position[1]))
            yaw = float(st.imu_state.rpy[2])
            vx = float(st.velocity[0]) if len(st.velocity) >= 1 else 0.0
            mode = int(st.mode)
            return xy, yaw, vx, mode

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

        def fresh_turn_clearance(self) -> float | None:
            scan = self.latest_scan
            if scan is None or (time.monotonic() - self.latest_scan_at) > 0.6:
                return None
            quads: list[list[float]] = [[], [], [], []]
            for i, raw in enumerate(scan.ranges):
                val = usable_scan_range(raw, scan.range_min, scan.range_max)
                if val is not None:
                    ang = (scan.angle_min + i * scan.angle_increment) % (2.0 * math.pi)
                    quads[int(ang / (math.pi / 2.0)) % 4].append(val)
            if any(not q for q in quads):
                return None
            return min(min(q) for q in quads)

        def fresh_rear_clearance(self) -> float | None:
            if self.latest_scan is None or (time.monotonic() - self.latest_scan_at) > 0.6:
                return None
            return rear_clearance(self.latest_scan)

        def publish_api(self, api_id: int, payload: dict[str, float]) -> None:
            req = Request()
            req.header.identity.api_id = int(api_id)
            req.parameter = json.dumps(payload, separators=(",", ":"))
            self.pub.publish(req)

        def lock_and_balance_stop(self, *, allow_active_brake: bool = True) -> dict[str, Any]:
            return lock_legs_then_balance_stand(
                self.publish_api,
                lambda: (self.latest_state, time.monotonic() - self.latest_state_at),
                time.sleep,
                allow_active_brake=allow_active_brake,
            )

        def soft_stop(self) -> dict[str, Any]:
            return soft_stop_to_balance_stand(
                self.publish_api,
                lambda: (self.latest_state, time.monotonic() - self.latest_state_at),
                time.sleep,
            )

    def write_log(log_f, event: str, **fields: Any) -> None:
        rec = {"wall_time_s": time.time(), "event": event, **fields}
        log_f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        log_f.flush()

    def execute_50hz_turn(
        node: LookMoveNode,
        cam: RgbdThread,
        delta_deg: float,
        *,
        stop_on_visible: bool = False,
        timeout_s: float = 8.0,
    ) -> tuple[bool, str]:
        kin0 = node.kinematics()
        if kin0 is None:
            return False, "sport state unavailable before turn"
        anchor_xy, start_yaw, _, _ = kin0
        sign = 1.0 if delta_deg >= 0.0 else -1.0
        target_abs_rad = math.radians(max(0.5, abs(delta_deg) - cfg.turn_stop_lead_deg))
        wz_mag = cfg.turn_yaw_rate_rps if abs(delta_deg) >= 12.0 else cfg.turn_small_yaw_rate_rps
        wz_cmd = sign * wz_mag
        t_start = time.monotonic()
        while (time.monotonic() - t_start) < timeout_s:
            if cam.error is not None:
                node.lock_and_balance_stop()
                return False, f"camera error during turn: {cam.error}"
            kin = node.kinematics()
            if kin is None:
                node.lock_and_balance_stop()
                return False, "sport state lost during turn"
            cur_xy, cur_yaw, mvx, _ = kin
            clr = node.fresh_turn_clearance()
            if clr is None or clr < cfg.min_turn_clearance_m:
                node.lock_and_balance_stop()
                return False, f"turn clearance unsafe ({clr})"
            _, ts, _, meas, front_d = cam.latest()
            if stop_on_visible and (time.monotonic() - ts) <= 0.8 and meas is not None:
                stop_info = node.soft_stop()
                return True, f"target spotted during search (mode={stop_info['final_mode']})"
            if front_d is not None and front_d < cfg.front_obstacle_stop_m and meas is None:
                node.lock_and_balance_stop()
                return False, f"front non-basket obstacle {front_d:.3f}m during turn"

            turned_rad = sign * normalize_angle_rad(cur_yaw - start_yaw)
            if turned_rad >= target_abs_rad:
                stop_info = node.soft_stop()
                return True, (
                    f"turned {math.degrees(turned_rad):+.1f}deg "
                    f"(soft_esc={stop_info.get('escalated_to_lock', False)}, "
                    f"locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
                )
            fwd_creep = compute_forward_creep_m(anchor_xy, cur_xy, cur_yaw)
            vx_trim = compute_anti_creep_reverse_trim(mvx, fwd_creep)
            node.publish_api(MOVE_API_ID, {"x": float(vx_trim), "y": 0.0, "z": float(wz_cmd)})
            time.sleep(0.02)

        node.lock_and_balance_stop()
        return False, f"turn timeout ({timeout_s:.1f}s)"

    def execute_50hz_forward(
        node: LookMoveNode,
        cam: RgbdThread,
        distance_m: float,
        bearing_hint_deg: float | None,
        *,
        blind_final: bool = False,
        timeout_s: float = 14.0,
    ) -> tuple[bool, str]:
        kin0 = node.kinematics()
        if kin0 is None:
            return False, "sport state unavailable before forward"
        anchor_xy, start_yaw, _, _ = kin0
        target_yaw = start_yaw
        if not blind_final and bearing_hint_deg is not None and abs(bearing_hint_deg) <= 5.5:
            target_yaw = normalize_angle_rad(start_yaw - 0.5 * math.radians(bearing_hint_deg))
        t_start = time.monotonic()
        eff_timeout_s = max(float(timeout_s), float(distance_m) / 0.022 + 5.0)
        while (time.monotonic() - t_start) < eff_timeout_s:
            if not blind_final and cam.error is not None:
                node.lock_and_balance_stop()
                return False, f"camera error during forward: {cam.error}"
            kin = node.kinematics()
            if kin is None:
                node.lock_and_balance_stop()
                return False, "sport state lost during forward"
            cur_xy, cur_yaw, mvx, mode = kin

            if not blind_final:
                # 实时相机防撞护栏（盲区终段前推不依赖 <0.22m 失效深度）
                _, ts, _, meas, front_d = cam.latest()
                if (time.monotonic() - ts) > 1.2:
                    node.lock_and_balance_stop()
                    return False, "RGB-D stream stalled during forward"
                if meas is not None:
                    if meas.safety_depth_m <= cfg.emergency_safety_depth_m:
                        stop_info = node.lock_and_balance_stop(allow_active_brake=True)
                        return True, f"early safety cutoff at {meas.safety_depth_m:.3f}m (mode={stop_info['final_mode']})"
                elif front_d is not None and front_d < cfg.front_obstacle_stop_m:
                    node.lock_and_balance_stop(allow_active_brake=True)
                    return False, f"front obstacle {front_d:.3f}m during forward"

            progressed_m = compute_projected_forward_m(anchor_xy, cur_xy, start_yaw)
            remaining_m = float(distance_m) - max(0.0, progressed_m)
            cmd_vx, cmd_wz, _, reached = compute_piper_forward_servo(
                remaining_m,
                mvx,
                mode,
                cur_yaw,
                target_yaw,
                config=active_piper_forward_servo_config(blind_final=blind_final),
            )
            if reached:
                # 中间段改用带前溜兜底的柔停消除顿挫；仅终段盲推保留 1 次无反推轻锁腿定格
                if blind_final:
                    stop_info = node.lock_and_balance_stop(allow_active_brake=False)
                else:
                    stop_info = node.soft_stop()
                return True, (
                    f"advanced {progressed_m:.3f}/{distance_m:.3f}m "
                    f"(soft_esc={stop_info.get('escalated_to_lock', False)}, "
                    f"locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
                )
            node.publish_api(MOVE_API_ID, {"x": float(cmd_vx), "y": 0.0, "z": float(cmd_wz)})
            time.sleep(0.02)

        stop_info = node.lock_and_balance_stop(allow_active_brake=False)
        kin_end = node.kinematics()
        if kin_end is not None:
            prog_end = compute_projected_forward_m(anchor_xy, kin_end[0], start_yaw)
            if blind_final and prog_end >= 0.80 * float(distance_m):
                return True, (
                    f"advanced {prog_end:.3f}/{distance_m:.3f}m at timeout>=80% "
                    f"(locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
                )
            if (not blind_final) and prog_end >= 0.05:
                return True, (
                    f"partial advance {prog_end:.3f}/{distance_m:.3f}m at timeout; next round will re-verify "
                    f"(locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
                )
        return False, f"forward timeout ({eff_timeout_s:.1f}s)"

    def execute_50hz_reverse(
        node: LookMoveNode,
        cam: RgbdThread,
        distance_m: float,
        *,
        timeout_s: float = 9.0,
    ) -> tuple[bool, str]:
        kin0 = node.kinematics()
        if kin0 is None:
            return False, "sport state unavailable before reverse"
        rear0 = node.fresh_rear_clearance()
        if rear0 is None or rear0 <= distance_m + cfg.min_rear_margin_m:
            return False, f"rear corridor not clear ({rear0}m)"
        anchor_xy, start_yaw, _, _ = kin0
        t_start = time.monotonic()
        eff_timeout_s = max(float(timeout_s), float(distance_m) / 0.022 + 5.0)
        while (time.monotonic() - t_start) < eff_timeout_s:
            kin = node.kinematics()
            if kin is None:
                node.lock_and_balance_stop()
                return False, "sport state lost during reverse"
            rear = node.fresh_rear_clearance()
            if rear is None or rear <= cfg.min_rear_margin_m:
                node.lock_and_balance_stop()
                return False, f"rear clearance lost during reverse ({rear}m)"
            cur_xy, cur_yaw, mvx, _ = kin
            retreated_m = -compute_projected_forward_m(anchor_xy, cur_xy, start_yaw)
            rem_m = float(distance_m) - max(0.0, retreated_m)
            cmd_vx, cmd_wz, reached = compute_piper_reverse_servo(
                rem_m, mvx, cur_yaw, start_yaw, config=active_piper_reverse_servo_config()
            )
            if reached:
                stop_info = node.soft_stop()
                return True, (
                    f"retreated {retreated_m:.3f}/{distance_m:.3f}m "
                    f"(soft_esc={stop_info.get('escalated_to_lock', False)}, "
                    f"locked6={stop_info['locked_mode6']}, mode={stop_info['final_mode']})"
                )
            node.publish_api(MOVE_API_ID, {"x": float(cmd_vx), "y": 0.0, "z": float(cmd_wz)})
            time.sleep(0.02)

        node.lock_and_balance_stop()
        return False, f"reverse timeout ({timeout_s:.1f}s)"

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LookMoveNode()
    cam = RgbdThread(args.host, args.port, args.timeout)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    started_at = time.monotonic()
    print("YELLOW BASKET UNIFIED LOOK-MOVE-LOCK DOCKING", flush=True)
    print(
        f"Target: depth {cfg.target_depth_min_m:.2f}..{cfg.target_depth_max_m:.2f} m "
        f"(aim {cfg.target_depth_aim_m:.3f} m), bearing <= {cfg.target_bearing_deg:.1f} deg; "
        "50Hz IMU/odom closed-loop + JointLock(1004)->BalanceStand(1002)",
        flush=True,
    )
    print(f"Output: {run_dir}", flush=True)

    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not node.ready():
            time.sleep(0.05)
        if not node.ready():
            print("ERROR: Go2 Sport endpoints not ready", flush=True)
            return 3

        cam.start()
        with log_path.open("a", encoding="utf-8") as log_f:
            # 0. 确保完全静止在 mode=1 后再开始第 1 轮静止测量
            node.soft_stop()
            map_turn_attempted = False
            search_attempted = False
            far_nudge_attempted = False
            last_seen_near_m: float | None = None

            for round_idx in range(1, cfg.max_rounds + 1):
                if (time.monotonic() - started_at) > cfg.max_runtime_s:
                    print("ERROR: look-move docking runtime budget exceeded", flush=True)
                    return 5

                samples = cam.collect_static(time.monotonic(), count=2, timeout_s=2.4)
                meas = aggregate_static_measurements(samples)
                if meas is not None:
                    last_seen_near_m = meas.near_depth_m
                action = plan_next_look_move_action(meas, cfg)

                kin = node.kinematics()
                print(
                    f"[ROUND {round_idx}/{cfg.max_rounds}] LOOK: "
                    + (
                        f"near={meas.near_depth_m:.3f}m safe={meas.safety_depth_m:.3f}m "
                        f"brg={meas.bearing_deg:+.1f}deg frag={meas.is_fragment} full={meas.fills_lateral}"
                        if meas is not None
                        else "target=NONE"
                    )
                    + f" -> ACTION={action.kind}({action.value:+.3f}) ({action.reason})",
                    flush=True,
                )
                write_log(
                    log_f,
                    "round_plan",
                    round=round_idx,
                    measurement=(None if meas is None else {
                        "near_depth_m": meas.near_depth_m,
                        "safety_depth_m": meas.safety_depth_m,
                        "bearing_deg": meas.bearing_deg,
                        "is_fragment": meas.is_fragment,
                        "fills_lateral": meas.fills_lateral,
                        "bbox_xyxy": list(meas.bbox_xyxy),
                    }),
                    action={"kind": action.kind, "value": action.value, "reason": action.reason},
                    sport_xy=(list(kin[0]) if kin else None),
                    sport_yaw_deg=(math.degrees(kin[1]) if kin else None),
                )

                if action.kind == "DONE":
                    final_step_m = compute_final_blind_advance_m(
                        meas.near_depth_m, stop_depth_m, float(args.final_advance_m)
                    )
                    if final_step_m > 0.005:
                        print(
                            f"[FINAL ADVANCE] Visual anchor verified (near={meas.near_depth_m:.3f}m, "
                            f"brg={meas.bearing_deg:+.1f}deg); executing 50Hz measured advance +{final_step_m:.3f}m",
                            flush=True,
                        )
                        ok_fin, det_fin = execute_50hz_forward(
                            node, cam, final_step_m, None, blind_final=True, timeout_s=16.0
                        )
                        print(f"[FINAL ADVANCE RESULT] ok={ok_fin} ({det_fin})", flush=True)
                        write_log(log_f, "final_advance", step_m=final_step_m, ok=ok_fin, detail=det_fin)
                        if not ok_fin:
                            return 7
                    else:
                        node.lock_and_balance_stop(allow_active_brake=False)
                    est_final = meas.near_depth_m - final_step_m
                    print(
                        "DOCKING SUCCEEDED: visual anchor "
                        f"{cfg.target_depth_min_m:.2f}..{cfg.target_depth_max_m:.2f} m verified "
                        f"(anchor={meas.near_depth_m:.3f}m, bearing={meas.bearing_deg:+.1f}deg) "
                        f"+ final_advance={final_step_m:.3f}m -> est_front={est_final:.3f}m; "
                        "JointLock->BalanceStand stop latched",
                        flush=True,
                    )
                    return 0

                if action.kind == "BLOCKED":
                    node.lock_and_balance_stop()
                    print(f"ERROR: look-move blocked: {action.reason}", flush=True)
                    return 7

                if action.kind == "SEARCH":
                    # 若刚在 >0.85m 远处看到篮子、转正后恰好滑出俯视上边缘变 NONE，先直进 0.22m 拉入视野中心
                    if (
                        not far_nudge_attempted
                        and last_seen_near_m is not None
                        and last_seen_near_m >= 0.85
                    ):
                        far_nudge_attempted = True
                        print(
                            f"[ROUND {round_idx}] FAR-EDGE NUDGE: last_near={last_seen_near_m:.3f}m, "
                            "advancing +0.220m to pull basket into downward FOV",
                            flush=True,
                        )
                        ok, detail = execute_50hz_forward(
                            node, cam, 0.22, None, blind_final=False, timeout_s=8.0
                        )
                        print(f"[ROUND {round_idx}] FAR-EDGE NUDGE RESULT: ok={ok} ({detail})", flush=True)
                        if not ok:
                            return 5
                        continue
                    # 先用地图 basket_center 做一次 50Hz IMU 一步粗对准；若仍不可见再做 ±38° 扇形寻篮
                    if not map_turn_attempted:
                        map_turn_attempted = True
                        mpose = node.map_pose()
                        if mpose is not None:
                            target_map_yaw = compute_target_yaw_to_basket(
                                (mpose[0], mpose[1]), (zone.center_x_m, zone.center_y_m)
                            )
                            delta_map_deg = math.degrees(normalize_angle_rad(target_map_yaw - mpose[2]))
                            if abs(delta_map_deg) > 6.0:
                                print(
                                    f"[ROUND {round_idx}] MAP COARSE TURN: {delta_map_deg:+.1f}deg toward basket",
                                    flush=True,
                                )
                                ok, detail = execute_50hz_turn(
                                    node, cam, delta_map_deg, stop_on_visible=True, timeout_s=12.0
                                )
                                print(f"[ROUND {round_idx}] MAP TURN RESULT: ok={ok} ({detail})", flush=True)
                                if not ok:
                                    return 5
                                continue
                    if not search_attempted:
                        search_attempted = True
                        for sweep_deg in (-cfg.sector_search_deg, 2.0 * cfg.sector_search_deg):
                            print(
                                f"[ROUND {round_idx}] SECTOR SEARCH: {sweep_deg:+.1f}deg",
                                flush=True,
                            )
                            ok, detail = execute_50hz_turn(
                                node, cam, sweep_deg, stop_on_visible=True, timeout_s=12.0
                            )
                            print(f"[ROUND {round_idx}] SEARCH RESULT: ok={ok} ({detail})", flush=True)
                            if not ok:
                                return 5
                            if "spotted" in detail:
                                break
                        continue
                    print("ERROR: basket not found after map turn and sector search", flush=True)
                    return 7

                if action.kind == "TURN":
                    ok, detail = execute_50hz_turn(node, cam, action.value)
                    print(f"[ROUND {round_idx}] TURN RESULT: ok={ok} ({detail})", flush=True)
                    write_log(log_f, "turn_result", round=round_idx, ok=ok, detail=detail)
                    if not ok:
                        return 7
                    continue

                if action.kind == "FORWARD":
                    ok, detail = execute_50hz_forward(
                        node, cam, action.value, action.bearing_hint_deg
                    )
                    print(f"[ROUND {round_idx}] FORWARD RESULT: ok={ok} ({detail})", flush=True)
                    write_log(log_f, "forward_result", round=round_idx, ok=ok, detail=detail)
                    if not ok:
                        return 7
                    continue

                if action.kind == "REVERSE":
                    ok, detail = execute_50hz_reverse(node, cam, action.value)
                    print(f"[ROUND {round_idx}] REVERSE RESULT: ok={ok} ({detail})", flush=True)
                    write_log(log_f, "reverse_result", round=round_idx, ok=ok, detail=detail)
                    if not ok:
                        return 7
                    continue

            # 最后一次静态复核
            final_samples = cam.collect_static(time.monotonic(), count=2, timeout_s=2.4)
            final_meas = aggregate_static_measurements(final_samples)
            final_action = plan_next_look_move_action(final_meas, cfg)
            if final_action.kind == "DONE" and final_meas is not None:
                final_step_m = compute_final_blind_advance_m(
                    final_meas.near_depth_m, stop_depth_m, float(args.final_advance_m)
                )
                if final_step_m > 0.005:
                    ok_fin, det_fin = execute_50hz_forward(
                        node, cam, final_step_m, None, blind_final=True, timeout_s=8.0
                    )
                    print(f"[FINAL ADVANCE RESULT] ok={ok_fin} ({det_fin})", flush=True)
                    if not ok_fin:
                        return 7
                else:
                    node.lock_and_balance_stop(allow_active_brake=False)
                est_final = final_meas.near_depth_m - final_step_m
                print(
                    "DOCKING SUCCEEDED: visual anchor "
                    f"{cfg.target_depth_min_m:.2f}..{cfg.target_depth_max_m:.2f} m verified "
                    f"(anchor={final_meas.near_depth_m:.3f}m, bearing={final_meas.bearing_deg:+.1f}deg) "
                    f"+ final_advance={final_step_m:.3f}m -> est_front={est_final:.3f}m; "
                    "JointLock->BalanceStand stop latched",
                    flush=True,
                )
                return 0
            print(
                f"ERROR: docking did not converge within {cfg.max_rounds} rounds "
                f"(last={final_action.reason})",
                flush=True,
            )
            return 7
    except KeyboardInterrupt:
        node.lock_and_balance_stop()
        return 130
    except Exception as exc:
        node.lock_and_balance_stop()
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        return 6
    finally:
        try:
            node.soft_stop()
        except Exception:
            pass
        cam.stop()
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> int:
    args = parse_args()
    zone = load_basket_zone_from_yaml(args.config)
    if not args.execute:
        print(
            f"LOOK-MOVE DOCK DRY-RUN: basket=({zone.center_x_m:.3f},{zone.center_y_m:.3f}) "
            f"stop_depth={args.stop_depth:.2f}m stop_bearing={args.stop_bearing:.1f}deg",
            flush=True,
        )
        return 0
    if args.confirm != "AUTONOMOUS_BASKET_DOCK":
        print("Refusing live motion: --confirm AUTONOMOUS_BASKET_DOCK is required.", flush=True)
        return 2
    return _run_live(args, zone)


if __name__ == "__main__":
    raise SystemExit(main())
