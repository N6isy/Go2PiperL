#!/usr/bin/env python3
"""进入篮周可达区后的单向闭环原地转向（含只退不进防前溜、前视 D435i 视觉居中与近障护栏）。

关键安全约束：
1. 原地转向严禁输出任何正向线速度（vx 恒 <= 0.0，仅允许柔和负向防前溜阻尼）或侧移（vy = 0.0）；
2. 黄色篮子较矮、头部 /scan 激光雷达可能漏扫，以前视 D435i 深度为最高优先级防撞护栏：
   - 看到黄篮且 safety_depth_m <= 0.33 m 连续 2 帧 -> 立刻刹停并以 0 交棒给带后退恢复的
     autonomous_basket_docking.py；
   - 前方中央有效深度 < 0.32 m（且非黄篮）连续 2 帧 -> 立刻刹停防撞（非 0 中止）；
3. 启用 ``--visual-center``（终段面篮）时：只要前视相机看到黄篮（含画面左右边缘），直接切入
   相机 ``bearing_deg`` 闭环把车头转正到 ``|bearing| <= 8°`` 再交棒；地图到位未见黄篮时在
   ``±42°`` 内有界扇形寻篮；
4. 机身位移监控与防前溜阻尼均使用高频平滑的 ``/lf/sportmodestate``，且停止时闭环确认 ``mode == 1``。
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

import numpy as np
import yaml

from basket_approach_zone import BasketZoneConfig, load_basket_zone_config
from go2_piper_chassis_control import lock_legs_then_balance_stand


MOVE_API_ID = 1008
STOPMOVE_API_ID = 1003


@dataclass(frozen=True)
class FaceBasketConfig:
    yaw_tolerance_deg: float = 8.0
    overshoot_stop_deg: float = 25.0
    max_yaw_rate_rps: float = 0.25
    min_yaw_rate_rps: float = 0.16
    slowdown_angle_deg: float = 28.0
    max_odom_drift_m: float = 0.35
    anti_creep_base_mps: float = 0.055
    anti_creep_vel_gain: float = 0.85
    anti_creep_pos_gain: float = 0.50
    max_anti_creep_mps: float = 0.115
    anti_creep_vel_deadband_mps: float = 0.012
    anti_creep_pos_deadband_m: float = 0.020
    anti_creep_reverse_cutoff_mps: float = -0.015
    min_turn_clearance_m: float = 0.28
    visual_lock_frames: int = 3
    visual_lock_min_depth_m: float = 0.18
    visual_lock_max_depth_m: float = 1.65
    visual_lock_max_bearing_deg: float = 18.0
    visual_center_tolerance_deg: float = 5.0
    visual_center_lock_frames: int = 2
    visual_center_min_yaw_rate_rps: float = 0.17
    visual_center_max_yaw_rate_rps: float = 0.30
    sector_search_limit_deg: float = 42.0
    sector_search_yaw_rate_rps: float = 0.26
    visual_min_confidence: float = 0.70
    close_basket_handoff_depth_m: float = 0.22
    close_basket_handoff_frames: int = 2
    front_obstacle_stop_depth_m: float = 0.25
    front_obstacle_stop_frames: int = 2
    max_turn_time_s: float = 24.0


@dataclass(frozen=True)
class TurnCommand:
    vx_mps: float
    vy_mps: float
    wz_rps: float
    yaw_error_deg: float
    drift_m: float
    done: bool
    abort: bool
    reason: str


def normalize_angle_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def compute_target_yaw_to_basket(
    robot_xy: tuple[float, float],
    basket_xy: tuple[float, float],
) -> float:
    return math.atan2(basket_xy[1] - robot_xy[1], basket_xy[0] - robot_xy[0])


def should_skip_turn(initial_yaw_error_deg: float, skip_if_within_deg: float) -> bool:
    """当初始朝向误差已足够小时（如出发预对准 <=40°），直接零运动跳过原地转向。"""
    if not math.isfinite(initial_yaw_error_deg) or not math.isfinite(skip_if_within_deg):
        return False
    return skip_if_within_deg > 0.0 and abs(initial_yaw_error_deg) <= skip_if_within_deg


def compute_odom_drift_m(
    anchor_odom_xy: tuple[float, float],
    current_odom_xy: tuple[float, float],
) -> float:
    """使用平滑的 Sport 里程计计算原地转向期间的真实机身位移。"""
    dx = float(current_odom_xy[0]) - float(anchor_odom_xy[0])
    dy = float(current_odom_xy[1]) - float(anchor_odom_xy[1])
    drift = math.hypot(dx, dy)
    return drift if math.isfinite(drift) else float("inf")


def compute_forward_creep_m(
    anchor_odom_xy: tuple[float, float],
    current_odom_xy: tuple[float, float],
    current_odom_yaw_rad: float,
) -> float:
    """将 Sport 里程计位移投影到当前车头前向轴（正值表示向前溜出距离）。"""
    dx = float(current_odom_xy[0]) - float(anchor_odom_xy[0])
    dy = float(current_odom_xy[1]) - float(anchor_odom_xy[1])
    if not all(math.isfinite(v) for v in (dx, dy, current_odom_yaw_rad)):
        return 0.0
    return math.cos(current_odom_yaw_rad) * dx + math.sin(current_odom_yaw_rad) * dy


def compute_anti_creep_reverse_trim(
    measured_vx_mps: float,
    forward_creep_m: float,
    config: FaceBasketConfig | None = None,
) -> float:
    """严格单向“只退不进”防前溜阻尼：返回值恒在 [-max_anti_creep_mps, 0.0]，严禁输出正值。"""
    cfg = config or FaceBasketConfig()
    if not math.isfinite(measured_vx_mps) or not math.isfinite(forward_creep_m):
        return 0.0
    if measured_vx_mps <= cfg.anti_creep_reverse_cutoff_mps:
        return 0.0
    vel_active = measured_vx_mps > cfg.anti_creep_vel_deadband_mps
    pos_active = forward_creep_m > cfg.anti_creep_pos_deadband_m
    if not vel_active and not pos_active:
        return 0.0
    mag = (
        cfg.anti_creep_base_mps
        + cfg.anti_creep_vel_gain * max(0.0, measured_vx_mps)
        + cfg.anti_creep_pos_gain * max(0.0, forward_creep_m)
    )
    clamped = min(max(0.0, cfg.max_anti_creep_mps), max(0.0, mag))
    return -clamped


def compute_turn_step(
    anchor_odom_xy: tuple[float, float],
    current_odom_xy: tuple[float, float],
    current_map_xy: tuple[float, float],
    current_map_yaw_rad: float,
    basket_xy: tuple[float, float],
    locked_sign: int,
    config: FaceBasketConfig | None = None,
    *,
    measured_vx_mps: float = 0.0,
    current_odom_yaw_rad: float | None = None,
) -> TurnCommand:
    """计算单步地图导向的单向闭环原地转向指令（vx 仅允许 <=0 防前溜阻尼，vy 恒为 0）。"""
    cfg = config or FaceBasketConfig()
    if not all(
        math.isfinite(v)
        for v in (
            anchor_odom_xy[0],
            anchor_odom_xy[1],
            current_odom_xy[0],
            current_odom_xy[1],
            current_map_xy[0],
            current_map_xy[1],
            current_map_yaw_rad,
            basket_xy[0],
            basket_xy[1],
        )
    ):
        return TurnCommand(0.0, 0.0, 0.0, float("nan"), float("inf"), False, True, "non_finite_pose")

    drift_m = compute_odom_drift_m(anchor_odom_xy, current_odom_xy)
    if drift_m > cfg.max_odom_drift_m:
        return TurnCommand(
            0.0,
            0.0,
            0.0,
            0.0,
            drift_m,
            False,
            True,
            f"odom_drift_exceeded({drift_m:.3f}m>{cfg.max_odom_drift_m:.2f}m)",
        )

    target_yaw = compute_target_yaw_to_basket(current_map_xy, basket_xy)
    yaw_err = normalize_angle_rad(target_yaw - current_map_yaw_rad)
    yaw_err_deg = math.degrees(yaw_err)

    if abs(yaw_err_deg) <= cfg.yaw_tolerance_deg:
        return TurnCommand(0.0, 0.0, 0.0, yaw_err_deg, drift_m, True, False, "aligned_by_map")

    if locked_sign in (-1, 1):
        if yaw_err * locked_sign < 0.0 and abs(yaw_err_deg) <= cfg.overshoot_stop_deg:
            return TurnCommand(
                0.0, 0.0, 0.0, yaw_err_deg, drift_m, True, False, "aligned_overshoot_stop"
            )
        turn_sign = locked_sign
    else:
        turn_sign = 1 if yaw_err >= 0.0 else -1

    slowdown_deg = max(1.0, cfg.slowdown_angle_deg)
    ratio = min(1.0, abs(yaw_err_deg) / slowdown_deg)
    wz_mag = cfg.min_yaw_rate_rps + ratio * (cfg.max_yaw_rate_rps - cfg.min_yaw_rate_rps)
    wz = turn_sign * wz_mag
    forward_creep = (
        compute_forward_creep_m(anchor_odom_xy, current_odom_xy, current_odom_yaw_rad)
        if current_odom_yaw_rad is not None
        else 0.0
    )
    vx_trim = compute_anti_creep_reverse_trim(measured_vx_mps, forward_creep, cfg)
    return TurnCommand(vx_trim, 0.0, wz, yaw_err_deg, drift_m, False, False, "turning")


def compute_visual_centering_step(
    bearing_deg: float,
    is_fragment: bool,
    fills_lateral_view: bool,
    drift_m: float,
    measured_vx_mps: float,
    forward_creep_m: float,
    config: FaceBasketConfig | None = None,
) -> TurnCommand:
    """基于前视相机黄篮方位角 ``bearing_deg`` 计算视觉闭环原地居中指令。

    注：``bearing_deg > 0`` 表示黄篮在画面右侧，需要顺时针右转（``wz < 0``）。
    """
    cfg = config or FaceBasketConfig()
    if not all(math.isfinite(v) for v in (bearing_deg, drift_m, measured_vx_mps, forward_creep_m)):
        return TurnCommand(0.0, 0.0, 0.0, float("nan"), float("inf"), False, True, "non_finite_visual_state")
    if drift_m > cfg.max_odom_drift_m:
        return TurnCommand(
            0.0,
            0.0,
            0.0,
            bearing_deg,
            drift_m,
            False,
            True,
            f"odom_drift_exceeded({drift_m:.3f}m>{cfg.max_odom_drift_m:.2f}m)",
        )
    if fills_lateral_view or (not is_fragment and abs(bearing_deg) <= cfg.visual_center_tolerance_deg):
        return TurnCommand(0.0, 0.0, 0.0, bearing_deg, drift_m, True, False, "visual_centered")

    turn_sign = -1 if bearing_deg > 0.0 else 1
    ratio = min(1.0, abs(bearing_deg) / 22.0)
    wz_mag = cfg.visual_center_min_yaw_rate_rps + ratio * (
        cfg.visual_center_max_yaw_rate_rps - cfg.visual_center_min_yaw_rate_rps
    )
    vx_trim = compute_anti_creep_reverse_trim(measured_vx_mps, forward_creep_m, cfg)
    return TurnCommand(vx_trim, 0.0, turn_sign * wz_mag, bearing_deg, drift_m, False, False, "visual_centering")


class SectorBasketSearch:
    """地图对准后若前视未见黄篮，在 ``±limit_deg`` 内先顺向后反向有界原地寻篮。"""

    def __init__(
        self,
        anchor_yaw_rad: float,
        first_sign: int,
        limit_deg: float = 42.0,
        yaw_rate_rps: float = 0.20,
    ) -> None:
        self.anchor_yaw_rad = float(anchor_yaw_rad)
        self.first_sign = 1 if first_sign >= 0 else -1
        self.limit_rad = math.radians(max(5.0, float(limit_deg)))
        self.yaw_rate_rps = max(0.10, abs(float(yaw_rate_rps)))
        self.phase = 0  # 0: first_sign 方向扫, 1: -first_sign 方向扫, 2: 结束

    def step(
        self,
        current_yaw_rad: float,
        drift_m: float,
        measured_vx_mps: float,
        forward_creep_m: float,
        config: FaceBasketConfig | None = None,
    ) -> TurnCommand:
        cfg = config or FaceBasketConfig()
        if drift_m > cfg.max_odom_drift_m:
            return TurnCommand(
                0.0,
                0.0,
                0.0,
                0.0,
                drift_m,
                False,
                True,
                f"odom_drift_exceeded({drift_m:.3f}m>{cfg.max_odom_drift_m:.2f}m)",
            )
        delta = normalize_angle_rad(float(current_yaw_rad) - self.anchor_yaw_rad)
        delta_deg = math.degrees(delta)
        if self.phase == 0:
            if delta * self.first_sign >= self.limit_rad:
                self.phase = 1
            else:
                vx_trim = compute_anti_creep_reverse_trim(measured_vx_mps, forward_creep_m, cfg)
                return TurnCommand(
                    vx_trim, 0.0, self.first_sign * self.yaw_rate_rps, delta_deg, drift_m, False, False, "sector_search_leg1"
                )
        if self.phase == 1:
            second_sign = -self.first_sign
            if delta * second_sign >= self.limit_rad:
                self.phase = 2
            else:
                vx_trim = compute_anti_creep_reverse_trim(measured_vx_mps, forward_creep_m, cfg)
                return TurnCommand(
                    vx_trim, 0.0, second_sign * self.yaw_rate_rps, delta_deg, drift_m, False, False, "sector_search_leg2"
                )
        return TurnCommand(0.0, 0.0, 0.0, delta_deg, drift_m, False, True, "sector_search_exhausted_no_basket")


def visual_observation_centered(observation, config: FaceBasketConfig | None = None) -> bool:
    """判定前视 RGB-D 是否已稳定看到完整且基本居中的黄色篮子（非 visual-center 模式用）。"""
    cfg = config or FaceBasketConfig()
    if observation is None:
        return False
    if observation.narrow_side_fragment:
        return False
    if not all(
        math.isfinite(v)
        for v in (observation.near_depth_m, observation.bearing_deg, observation.confidence)
    ):
        return False
    if observation.confidence < cfg.visual_min_confidence:
        return False
    if not (cfg.visual_lock_min_depth_m <= observation.near_depth_m <= cfg.visual_lock_max_depth_m):
        return False
    if observation.fills_lateral_view:
        return True
    return abs(observation.bearing_deg) <= cfg.visual_lock_max_bearing_deg


def visual_observation_usable_for_centering(observation, config: FaceBasketConfig | None = None) -> bool:
    """判定前视观测是否足够可靠以驱动视觉方位角居中（允许画面左/右边缘局部黄篮）。"""
    cfg = config or FaceBasketConfig()
    if observation is None:
        return False
    if not all(
        math.isfinite(v)
        for v in (observation.near_depth_m, observation.bearing_deg, observation.confidence)
    ):
        return False
    return (
        observation.confidence >= cfg.visual_min_confidence
        and cfg.visual_lock_min_depth_m <= observation.near_depth_m <= cfg.visual_lock_max_depth_m
    )


def basket_close_for_docking(observation, config: FaceBasketConfig | None = None) -> bool:
    """判定前视相机是否已贴近黄色篮子（<=0.33m），需立刻刹停交给带后退恢复的视觉停靠接管。"""
    cfg = config or FaceBasketConfig()
    if observation is None:
        return False
    if not all(
        math.isfinite(v)
        for v in (observation.near_depth_m, observation.safety_depth_m, observation.confidence)
    ):
        return False
    if observation.confidence < cfg.visual_min_confidence:
        return False
    closest = min(observation.near_depth_m, observation.safety_depth_m)
    return 0.10 <= closest <= cfg.close_basket_handoff_depth_m


def front_obstacle_depth_m(
    aligned_depth_m: np.ndarray | None,
    *,
    min_valid_m: float = 0.12,
    max_valid_m: float = 2.0,
    min_pixels: int = 80,
) -> float | None:
    """计算前视深度图中央前向区域（排除最底部地面边缘）的稳健近障距离（10% 分位数）。"""
    if aligned_depth_m is None or aligned_depth_m.ndim != 2:
        return None
    h, w = aligned_depth_m.shape
    if h < 10 or w < 10:
        return None
    roi = aligned_depth_m[int(h * 0.30):int(h * 0.78), int(w * 0.28):int(w * 0.72)]
    valid = roi[np.isfinite(roi) & (roi >= min_valid_m) & (roi <= max_valid_m)]
    if valid.size < min_pixels:
        return None
    return float(np.percentile(valid, 10.0))


def load_basket_zone_from_yaml(config_path: Path) -> BasketZoneConfig:
    document = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if not isinstance(document, dict):
        raise ValueError(f"invalid mission config: {config_path}")
    staging = ((document.get("drop_zone") or {}).get("staging_pose")) or {}
    staging_pose = (
        float(staging["x_m"]),
        float(staging["y_m"]),
        float(staging["yaw_deg"]),
    )
    return load_basket_zone_config(document, staging_pose)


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
    parser.add_argument("--discovery-timeout", type=float, default=8.0)
    parser.add_argument("--max-turn-time", type=float, default=24.0)
    parser.add_argument("--yaw-tolerance-deg", type=float, default=8.0)
    parser.add_argument(
        "--skip-if-within-deg",
        type=float,
        default=0.0,
        help="if >0 and initial heading error to basket is within this angle (deg), exit 0 immediately without moving",
    )
    parser.add_argument(
        "--visual-center",
        action="store_true",
        help="use front RGB-D bearing closed-loop centering (<=8deg) and +-42deg sector search before handing off",
    )
    return parser.parse_args()


def _run_execute(args: argparse.Namespace, zone: BasketZoneConfig) -> int:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    from unitree_api.msg import Request
    from unitree_go.msg import SportModeState

    from basket_rgbd_detector import YellowBasketDetector
    from network_rgbd_source import TcpRgbdSource
    from return_maneuver_policy import usable_scan_range

    cfg = FaceBasketConfig(
        yaw_tolerance_deg=float(args.yaw_tolerance_deg),
        max_turn_time_s=float(args.max_turn_time),
    )
    visual_center_mode = bool(args.visual_center)

    class VisualGuardWatcher:
        def __init__(self, host: str, port: int, config: FaceBasketConfig) -> None:
            self.source = TcpRgbdSource(host=host, port=port, timeout_s=2.0)
            self.detector = YellowBasketDetector()
            self.config = config
            self.lock = threading.Lock()
            self.stopping = threading.Event()
            self.thread: threading.Thread | None = None
            self.lock_streak = 0
            self.tight_center_streak = 0
            self.close_basket_streak = 0
            self.front_obstacle_streak = 0
            self.last_frame_at = 0.0
            self.last_usable = False
            self.last_is_fragment = False
            self.last_fills_lateral = False
            self.last_depth_m: float | None = None
            self.last_bearing_deg: float | None = None
            self.last_front_depth_m: float | None = None
            self.error: str | None = None

        def start(self) -> None:
            self.source.start()
            try:
                first = self.source.read()
            except Exception:
                self.source.stop()
                raise
            self._process(first)
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

        def _process(self, frame) -> None:
            obs = self.detector.detect(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
            centered = visual_observation_centered(obs, self.config)
            usable = visual_observation_usable_for_centering(obs, self.config)
            tight_centered = (
                usable
                and obs is not None
                and (
                    obs.fills_lateral_view
                    or (
                        not obs.narrow_side_fragment
                        and abs(obs.bearing_deg) <= self.config.visual_center_tolerance_deg
                    )
                )
            )
            close_basket = basket_close_for_docking(obs, self.config)
            front_depth = front_obstacle_depth_m(frame.aligned_depth_m)
            # 若前方近物本身就是已识别的黄篮，按 close_basket 交棒视觉停靠而不误报撞墙
            front_too_close = (
                front_depth is not None
                and front_depth < self.config.front_obstacle_stop_depth_m
                and not usable
            )
            now = time.monotonic()
            with self.lock:
                self.last_frame_at = now
                self.lock_streak = self.lock_streak + 1 if centered else 0
                self.tight_center_streak = self.tight_center_streak + 1 if tight_centered else 0
                self.close_basket_streak = self.close_basket_streak + 1 if close_basket else 0
                self.front_obstacle_streak = self.front_obstacle_streak + 1 if front_too_close else 0
                self.last_usable = usable
                self.last_is_fragment = bool(obs.narrow_side_fragment) if obs is not None else False
                self.last_fills_lateral = bool(obs.fills_lateral_view) if obs is not None else False
                self.last_depth_m = None if obs is None else float(obs.near_depth_m)
                self.last_bearing_deg = None if obs is None else float(obs.bearing_deg)
                self.last_front_depth_m = front_depth

        def _loop(self) -> None:
            try:
                while not self.stopping.is_set():
                    frame = self.source.read()
                    self._process(frame)
            except Exception as exc:
                if not self.stopping.is_set():
                    self.error = f"{type(exc).__name__}: {exc}"

        def snapshot(self) -> dict:
            with self.lock:
                fresh = (time.monotonic() - self.last_frame_at) <= 0.8
                return {
                    "fresh": fresh,
                    "frame_at": self.last_frame_at,
                    "locked": fresh and self.lock_streak >= self.config.visual_lock_frames,
                    "tight_centered": fresh and self.tight_center_streak >= self.config.visual_center_lock_frames,
                    "usable": fresh and self.last_usable,
                    "is_fragment": self.last_is_fragment,
                    "fills_lateral": self.last_fills_lateral,
                    "close_basket": fresh and self.close_basket_streak >= self.config.close_basket_handoff_frames,
                    "front_blocked": fresh and self.front_obstacle_streak >= self.config.front_obstacle_stop_frames,
                    "lock_streak": self.lock_streak,
                    "tight_center_streak": self.tight_center_streak,
                    "close_basket_streak": self.close_basket_streak,
                    "depth_m": self.last_depth_m,
                    "bearing_deg": self.last_bearing_deg,
                    "front_depth_m": self.last_front_depth_m,
                }

        def wait_fresh_after(self, min_monotonic_s: float, timeout_s: float = 1.2) -> dict:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline and not self.stopping.is_set():
                snap = self.snapshot()
                if snap["fresh"] and snap["frame_at"] > min_monotonic_s:
                    return snap
                time.sleep(0.04)
            return self.snapshot()

        def stop(self) -> None:
            self.stopping.set()
            self.source.stop()
            if self.thread is not None:
                self.thread.join(timeout=2.0)

    class FaceBasketNode(Node):
        def __init__(self) -> None:
            super().__init__("go2_face_basket_in_place")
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

        def sport_ready(self) -> bool:
            return (
                self.latest_state is not None
                and self.pub.get_subscription_count() >= 1
                and (time.monotonic() - self.latest_state_at) <= 1.0
            )

        def sport_odom_xy(self) -> tuple[float, float] | None:
            if not self.sport_ready() or self.latest_state is None:
                return None
            pos = self.latest_state.position
            if len(pos) < 2:
                return None
            return float(pos[0]), float(pos[1])

        def sport_kinematics(self) -> tuple[float, float] | None:
            if not self.sport_ready() or self.latest_state is None:
                return None
            vel = self.latest_state.velocity
            rpy = self.latest_state.imu_state.rpy
            vx = float(vel[0]) if len(vel) >= 1 else 0.0
            yaw = float(rpy[2]) if len(rpy) >= 3 else 0.0
            return vx, yaw

        def fresh_turn_clearance(self) -> float | None:
            scan = self.latest_scan
            if scan is None or (time.monotonic() - self.latest_scan_at) > 0.6:
                return None
            quadrants: list[list[float]] = [[], [], [], []]
            for i, raw in enumerate(scan.ranges):
                val = usable_scan_range(raw, scan.range_min, scan.range_max)
                if val is not None:
                    angle = (scan.angle_min + i * scan.angle_increment) % (2.0 * math.pi)
                    quadrants[int(angle / (math.pi / 2.0)) % 4].append(val)
            if any(not q for q in quadrants):
                return None
            return min(min(q) for q in quadrants)

        def map_pose(self) -> tuple[float, float, float] | None:
            try:
                tf = self.tf_buffer.lookup_transform(
                    "map", "base", Time(), timeout=Duration(seconds=0.05)
                )
            except Exception:
                return None
            stamp_ns = Time.from_msg(tf.header.stamp).nanoseconds
            age_s = (self.get_clock().now().nanoseconds - stamp_ns) / 1.0e9
            if stamp_ns <= 0 or age_s < -0.5 or age_s > 1.5:
                return None
            t = tf.transform.translation
            q = tf.transform.rotation
            return float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)

        def publish_api(self, api_id: int, payload: dict[str, float]) -> None:
            req = Request()
            req.header.identity.api_id = int(api_id)
            req.parameter = json.dumps(payload, separators=(",", ":"))
            self.pub.publish(req)

        def publish_move(self, vx: float, vy: float, wz: float) -> None:
            self.publish_api(MOVE_API_ID, {"x": float(vx), "y": float(vy), "z": float(wz)})

        def publish_stop(self, timeout_s: float = 1.8) -> dict:
            return lock_legs_then_balance_stand(
                self.publish_api,
                lambda: (self.latest_state, time.monotonic() - self.latest_state_at),
                lambda dt: rclpy.spin_once(self, timeout_sec=dt),
                balance_timeout_s=max(0.8, float(timeout_s)),
            )

    watcher = VisualGuardWatcher(args.host, args.port, cfg)
    rclpy.init()
    node = FaceBasketNode()
    try:
        watcher.start()
        deadline = time.monotonic() + float(args.discovery_timeout)
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                node.sport_ready()
                and node.sport_odom_xy() is not None
                and node.map_pose() is not None
                and node.fresh_turn_clearance() is not None
            ):
                break
        if not node.sport_ready() or node.sport_odom_xy() is None:
            print("FACE BASKET FAILED: Sport command/state topic not ready.", flush=True)
            return 3
        initial_pose = node.map_pose()
        if initial_pose is None:
            print("FACE BASKET FAILED: fresh map->base TF unavailable.", flush=True)
            return 3

        # 先静置观察 0.35s 前视画面：若已紧密居中或贴近黄篮，0 秒直通视觉停靠
        peek_end = time.monotonic() + 0.35
        while rclpy.ok() and time.monotonic() < peek_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            snap = watcher.snapshot()
            ready_now = snap["tight_centered"] if visual_center_mode else snap["locked"]
            if ready_now or snap["close_basket"]:
                node.publish_stop()
                tag = "VISUAL CENTERED" if ready_now else "CLOSE BASKET HANDOFF"
                print(
                    f"FACE BASKET SKIPPED [{tag}]: near={snap['depth_m']}m "
                    f"bearing={snap['bearing_deg']}deg front_depth={snap['front_depth_m']}m.",
                    flush=True,
                )
                return 0
            if snap["front_blocked"]:
                node.publish_stop()
                print(
                    f"FACE BASKET STOPPED [FRONT OBSTACLE]: front_depth={snap['front_depth_m']:.3f}m "
                    f"< {cfg.front_obstacle_stop_depth_m:.2f}m.",
                    flush=True,
                )
                return 5

        basket_xy = (zone.center_x_m, zone.center_y_m)
        anchor_odom_xy = node.sport_odom_xy()
        assert anchor_odom_xy is not None
        initial_target_yaw = compute_target_yaw_to_basket((initial_pose[0], initial_pose[1]), basket_xy)
        initial_err = normalize_angle_rad(initial_target_yaw - initial_pose[2])
        initial_err_deg = math.degrees(initial_err)
        if should_skip_turn(initial_err_deg, float(args.skip_if_within_deg)):
            node.publish_stop()
            print(
                f"FACE BASKET SKIPPED [WITHIN PREALIGN ANGLE]: yaw_err={initial_err_deg:+.1f}deg "
                f"(threshold=+-{float(args.skip_if_within_deg):.1f}deg), zero motion needed.",
                flush=True,
            )
            return 0
        locked_sign = 1 if initial_err >= 0.0 else -1
        sector_search: SectorBasketSearch | None = None
        print(
            f"FACE BASKET START (visual_center={visual_center_mode}): "
            f"robot_map=({initial_pose[0]:.3f},{initial_pose[1]:.3f}) "
            f"yaw={math.degrees(initial_pose[2]):+.1f}deg -> basket=({basket_xy[0]:.3f},{basket_xy[1]:.3f}) "
            f"delta={initial_err_deg:+.1f}deg sign={locked_sign:+d}",
            flush=True,
        )

        started_at = time.monotonic()
        last_log_at = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            now = time.monotonic()
            if watcher.error is not None:
                node.publish_stop()
                print(f"FACE BASKET FAILED: RGB-D watcher error: {watcher.error}", flush=True)
                return 4

            snap = watcher.snapshot()
            if not snap["fresh"]:
                node.publish_stop()
                print("FACE BASKET FAILED: front RGB-D frames became stale during turn.", flush=True)
                return 4

            if visual_center_mode and snap["tight_centered"]:
                stop_info = node.publish_stop()
                settled_at = time.monotonic()
                post_snap = watcher.wait_fresh_after(settled_at, timeout_s=1.0)
                if (
                    post_snap["usable"]
                    and post_snap["bearing_deg"] is not None
                    and (
                        post_snap["fills_lateral"]
                        or (
                            not post_snap["is_fragment"]
                            and abs(post_snap["bearing_deg"]) <= cfg.visual_center_tolerance_deg + 0.8
                        )
                    )
                ):
                    print(
                        f"FACE BASKET COMPLETE [VISUAL CENTERED]: streak={snap['tight_center_streak']}, "
                        f"near={post_snap['depth_m']:.3f}m, bearing={post_snap['bearing_deg']:+.1f}deg, "
                        f"locked_mode6={stop_info['locked_mode6']}, final_mode={stop_info['final_mode']}, "
                        f"elapsed={time.monotonic() - started_at:.2f}s",
                        flush=True,
                    )
                    return 0
            elif not visual_center_mode and snap["locked"]:
                node.publish_stop()
                print(
                    f"FACE BASKET COMPLETE [VISUAL LOCK]: streak={snap['lock_streak']}, "
                    f"near={snap['depth_m']:.3f}m, bearing={snap['bearing_deg']:+.1f}deg, "
                    f"elapsed={now - started_at:.2f}s",
                    flush=True,
                )
                return 0

            if snap["close_basket"]:
                node.publish_stop()
                print(
                    f"FACE BASKET COMPLETE [CLOSE BASKET HANDOFF]: near={snap['depth_m']:.3f}m, "
                    f"bearing={snap['bearing_deg']:+.1f}deg, elapsed={now - started_at:.2f}s",
                    flush=True,
                )
                return 0
            if snap["front_blocked"]:
                node.publish_stop()
                print(
                    f"FACE BASKET ABORTED [FRONT DEPTH GUARD]: front_depth={snap['front_depth_m']:.3f}m "
                    f"< {cfg.front_obstacle_stop_depth_m:.2f}m.",
                    flush=True,
                )
                return 5

            if now - started_at > cfg.max_turn_time_s:
                node.publish_stop()
                print(f"FACE BASKET FAILED: turn timeout ({cfg.max_turn_time_s:.1f}s).", flush=True)
                return 5

            cur_odom = node.sport_odom_xy()
            kin = node.sport_kinematics()
            if cur_odom is None or kin is None:
                node.publish_stop()
                print("FACE BASKET FAILED: /lf/sportmodestate became stale during turn.", flush=True)
                return 5
            measured_vx, sport_yaw = kin

            clearance = node.fresh_turn_clearance()
            if clearance is None or clearance < cfg.min_turn_clearance_m:
                node.publish_stop()
                print(
                    f"FACE BASKET FAILED: turn clearance unsafe ({clearance} < {cfg.min_turn_clearance_m:.2f}m).",
                    flush=True,
                )
                return 5

            pose = node.map_pose()
            if pose is None:
                node.publish_stop()
                print("FACE BASKET FAILED: map->base TF became stale during turn.", flush=True)
                return 5

            drift_m = compute_odom_drift_m(anchor_odom_xy, cur_odom)
            forward_creep = compute_forward_creep_m(anchor_odom_xy, cur_odom, sport_yaw)

            # 终段视觉居中模式：只要相机看到了黄篮（含边缘），立即切入视觉方位角闭环！
            if visual_center_mode and snap["usable"] and snap["bearing_deg"] is not None:
                cmd = compute_visual_centering_step(
                    snap["bearing_deg"],
                    snap["is_fragment"],
                    snap["fills_lateral"],
                    drift_m,
                    measured_vx,
                    forward_creep,
                    cfg,
                )
                mode_tag = "VIS_CENTER"
            elif sector_search is not None:
                cmd = sector_search.step(sport_yaw, drift_m, measured_vx, forward_creep, cfg)
                mode_tag = "SECTOR_SEARCH"
            else:
                cmd = compute_turn_step(
                    anchor_odom_xy,
                    cur_odom,
                    (pose[0], pose[1]),
                    pose[2],
                    basket_xy,
                    locked_sign,
                    cfg,
                    measured_vx_mps=measured_vx,
                    current_odom_yaw_rad=sport_yaw,
                )
                mode_tag = "MAP_TURN"
                # 终段开启视觉居中时：地图角度到了但还没看见黄篮，启动 ±42° 有界扇形寻篮
                if visual_center_mode and cmd.done:
                    sector_search = SectorBasketSearch(
                        sport_yaw,
                        locked_sign,
                        limit_deg=cfg.sector_search_limit_deg,
                        yaw_rate_rps=cfg.sector_search_yaw_rate_rps,
                    )
                    print(
                        f"FACE BASKET MAP ALIGNED (yaw_err={cmd.yaw_error_deg:+.1f}deg) "
                        f"but basket not visible yet; starting +-{cfg.sector_search_limit_deg:.0f}deg visual sector search.",
                        flush=True,
                    )
                    continue

            if cmd.abort:
                node.publish_stop()
                print(f"FACE BASKET ABORTED [{mode_tag}]: {cmd.reason}", flush=True)
                return 5
            if cmd.done:
                stop_info = node.publish_stop()
                if visual_center_mode:
                    # 严禁发 publish_move(0,0,0)（会保持 mode=3 踏步前溜）！先锁腿切回 mode=1 静站，再采新帧复核
                    settled_at = time.monotonic()
                    post_snap = watcher.wait_fresh_after(settled_at, timeout_s=1.0)
                    if (
                        post_snap["usable"]
                        and post_snap["bearing_deg"] is not None
                        and (
                            post_snap["fills_lateral"]
                            or (
                                not post_snap["is_fragment"]
                                and abs(post_snap["bearing_deg"]) <= cfg.visual_center_tolerance_deg + 0.8
                            )
                        )
                    ):
                        print(
                            f"FACE BASKET COMPLETE [VISUAL CENTERED]: streak=settled_verify, "
                            f"near={post_snap['depth_m']:.3f}m, bearing={post_snap['bearing_deg']:+.1f}deg, "
                            f"locked_mode6={stop_info['locked_mode6']}, final_mode={stop_info['final_mode']}, "
                            f"elapsed={time.monotonic() - started_at:.2f}s",
                            flush=True,
                        )
                        return 0
                    continue
                print(
                    f"FACE BASKET COMPLETE [{cmd.reason}]: yaw_err={cmd.yaw_error_deg:+.1f}deg, "
                    f"odom_drift={cmd.drift_m:.3f}m, elapsed={now - started_at:.2f}s",
                    flush=True,
                )
                return 0

            node.publish_move(min(0.0, cmd.vx_mps), 0.0, cmd.wz_rps)
            if now - last_log_at >= 0.5:
                last_log_at = now
                fdepth = "none" if snap["front_depth_m"] is None else f"{snap['front_depth_m']:.2f}m"
                b_str = "none" if snap["bearing_deg"] is None else f"{snap['bearing_deg']:+.1f}deg"
                d_str = "none" if snap["depth_m"] is None else f"{snap['depth_m']:.2f}m"
                print(
                    f"FACE BASKET [{mode_tag}]: err={cmd.yaw_error_deg:+.1f}deg "
                    f"cmd=({min(0.0, cmd.vx_mps):+.3f},0.000,{cmd.wz_rps:+.2f}) "
                    f"mvx={measured_vx:+.3f} odom_drift={cmd.drift_m:.3f}m "
                    f"scan={clearance:.2f}m front_d={fdepth} basket=({d_str},{b_str}) "
                    f"center={snap['tight_center_streak']}",
                    flush=True,
                )
        node.publish_stop()
        return 130
    except KeyboardInterrupt:
        node.publish_stop()
        return 130
    finally:
        try:
            node.publish_stop()
        except Exception:
            pass
        watcher.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> int:
    args = parse_args()
    zone = load_basket_zone_from_yaml(args.config)
    if not args.execute:
        print(
            f"FACE BASKET DRY-RUN: basket=({zone.center_x_m:.3f},{zone.center_y_m:.3f}) "
            f"standoff={zone.approach_standoff_m:.2f}m zone_r={zone.zone_handoff_radius_m:.2f}m "
            f"(visual_center={args.visual_center}; pass --execute --confirm FACE_BASKET_TURN to move)",
            flush=True,
        )
        return 0
    if args.confirm != "FACE_BASKET_TURN":
        print("Refusing motion: --confirm FACE_BASKET_TURN is required.", flush=True)
        return 2
    return _run_execute(args, zone)


if __name__ == "__main__":
    raise SystemExit(main())
