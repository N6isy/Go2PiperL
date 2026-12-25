#!/usr/bin/env python3
"""Autonomously center and approach the fixed yellow basket with front RGB-D.

Upgraded for Unitree Go2 EDU + dorsal PiPER-L 6-DoF arm + wireless dual D435i:
- 2.3 Hz front RGB-D updates target depth/bearing anchors;
- 50 Hz Sport state servo loop suppresses dorsal-arm forward gait bias, holds
  IMU heading straight during forward/reverse translation, and triggers early
  sub-centimeter arrival cutoff from 50 Hz odometry interpolation;
- Arrival and stage stops execute JointLock (StandUp 1004 / mode=6) -> settle
  damping -> BalanceStand (1002 / mode=1) so dorsal-arm momentum never causes
  2-3 compliant extra steps past the 0.28..0.30 m parking band.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

from basket_alignment_policy import (
    BasketAlignmentConfig,
    BasketAlignmentDecision,
    BasketAlignmentPolicy,
    MapStagingEdgeReacquirer,
)
from basket_reacquisition import reacquisition_decision
from basket_reverse_recovery import (
    BasketReverseConfig,
    BasketReverseRecovery,
    parking_arrival_valid,
)
from basket_rgbd_detector import YellowBasketDetector, draw_basket_overlay
from basket_yaw_search import BasketYawSearch
from check_return_rear_clearance import rear_clearance
from dashboard_telemetry import DashboardPublisher
from docking_feedback_guard import feedback_fault
from docking_feedback_record import sport_feedback_record
from docking_runtime import valid_runtime, within_runtime
from face_basket_in_place import (
    compute_anti_creep_reverse_trim,
    compute_forward_creep_m,
)
from go2_piper_chassis_control import (
    BALANCESTAND_API_ID,
    MOVE_API_ID,
    STANDUP_API_ID,
    STOPMOVE_API_ID,
    compute_piper_forward_servo,
    compute_piper_reverse_servo,
    compute_projected_forward_m,
    estimate_live_front_depth_m,
    lock_legs_then_balance_stand,
    normalize_angle_rad,
)
from network_rgbd_source import TcpRgbdSource
from return_maneuver_policy import usable_scan_range
from validate_yellow_basket_rgbd import TkDisplay


class BasketDockingSportNode(Node):
    def __init__(self, stop_depth_m: float = 0.30) -> None:
        super().__init__("autonomous_yellow_basket_docking")
        self.stop_depth_m = float(stop_depth_m)
        self.target_stop_depth_m = max(0.20, self.stop_depth_m - 0.006)
        self.publisher = self.create_publisher(Request, "/api/sport/request", 10)
        self.subscription = self.create_subscription(
            SportModeState, "/lf/sportmodestate", self._state_callback, 10
        )
        self.latest_state: SportModeState | None = None
        self.latest_state_monotonic = 0.0
        self.latest_scan: LaserScan | None = None
        self.latest_scan_monotonic = 0.0
        self.scan_subscription = self.create_subscription(
            LaserScan, "/scan", self._scan_callback, qos_profile_sensor_data
        )
        self.command_lock = threading.Lock()
        self.execute_live = False
        self.moving = False
        self.reversing = False
        self.frame_at = 0.0
        self.motion_fault: str | None = None
        self.last_actual_cmd: tuple[float, float] = (0.0, 0.0)

        # 50 Hz servo state
        self._servo_mode = "idle"  # idle | forward | turn | reverse | braking
        self._early_arrival_latched = False
        self._early_turn_done = False

        # Forward servo anchors
        self._fwd_cam_depth_m = 0.50
        self._fwd_anchor_xy: tuple[float, float] = (0.0, 0.0)
        self._fwd_anchor_yaw = 0.0
        self._fwd_target_yaw = 0.0
        self._fwd_visual_bearing_deg: float | None = None

        # In-place turn servo anchors
        self._turn_anchor_xy: tuple[float, float] = (0.0, 0.0)
        self._turn_anchor_yaw = 0.0
        self._turn_wz_rps = 0.0
        self._turn_max_delta_rad: float | None = None

        # Reverse servo anchors
        self._rev_anchor_xy: tuple[float, float] = (0.0, 0.0)
        self._rev_anchor_yaw = 0.0
        self._rev_target_retreat_m = 0.05

        # Non-blocking 50 Hz lock-legs -> settle -> BalanceStand state machine
        self._brake_stage = "done"
        self._brake_stage_at = 0.0
        self._brake_last_balance_at = 0.0
        self._brake_calm_streak = 0
        self._brake_done_event = threading.Event()
        self._brake_done_event.set()

        self.create_timer(0.10, self._motion_watchdog)
        self.create_timer(0.02, self._servo_tick)

    def _motion_watchdog(self) -> None:
        with self.command_lock:
            fault = feedback_fault(
                self.moving,
                time.monotonic() - self.frame_at,
                self.ready(),
                self.reversing,
                self.fresh_rear_clearance() if self.reversing else None,
            )
            if fault:
                self.motion_fault = fault
                self.moving = False
                self.reversing = False
                self._servo_mode = "idle"
                for _ in range(5):
                    self._publish(STOPMOVE_API_ID, {})
                self._brake_done_event.set()
                self.get_logger().error(fault)

    def _state_callback(self, state: SportModeState) -> None:
        self.latest_state = state
        self.latest_state_monotonic = time.monotonic()

    def _scan_callback(self, scan: LaserScan) -> None:
        self.latest_scan = scan
        self.latest_scan_monotonic = time.monotonic()

    def _kinematics_snapshot(
        self,
    ) -> tuple[int, int, int, tuple[float, float], float, float, float, float, float] | None:
        state = self.latest_state
        if state is None or (time.monotonic() - self.latest_state_monotonic) > 0.6:
            return None
        mode = int(state.mode)
        gait = int(state.gait_type)
        err = int(state.error_code)
        xy = (float(state.position[0]), float(state.position[1]))
        yaw = float(state.imu_state.rpy[2])
        vx = float(state.velocity[0]) if len(state.velocity) >= 1 else 0.0
        vy = float(state.velocity[1]) if len(state.velocity) >= 2 else 0.0
        speed = math.hypot(vx, vy)
        gyro = state.imu_state.gyroscope
        abs_gy = abs(float(gyro[1])) if len(gyro) >= 2 else 0.0
        abs_gz = abs(float(gyro[2])) if len(gyro) >= 3 else abs(float(state.yaw_speed))
        return mode, gait, err, xy, yaw, vx, speed, abs_gy, abs_gz

    def _start_brake_locked(self, now: float, *, early_arrival: bool = False) -> None:
        self.moving = False
        self.reversing = False
        self.last_actual_cmd = (0.0, 0.0)
        if early_arrival:
            self._early_arrival_latched = True
        kin = self._kinematics_snapshot()
        if kin is None:
            for _ in range(4):
                self._publish(STOPMOVE_API_ID, {})
            self._servo_mode = "idle"
            self._brake_stage = "done"
            self._brake_done_event.set()
            return
        mode, gait, _, _, _, vx, speed, _, abs_gz = kin
        if mode in (5, 7) or (mode == 1 and gait == 0 and speed <= 0.025 and abs_gz <= 0.05):
            for _ in range(2):
                self._publish(STOPMOVE_API_ID, {})
            self._servo_mode = "idle"
            self._brake_stage = "done"
            self._brake_done_event.set()
            return
        self._servo_mode = "braking"
        self._brake_stage = "reverse_pulse" if (mode == 3 and vx > 0.035) else "touchdown"
        self._brake_stage_at = now
        self._brake_last_balance_at = 0.0
        self._brake_calm_streak = 0
        self._brake_done_event.clear()

    def _step_brake_locked(self, now: float) -> None:
        kin = self._kinematics_snapshot()
        if kin is None:
            self._publish(STOPMOVE_API_ID, {})
            if (now - self._brake_stage_at) >= 0.40:
                self._servo_mode = "idle"
                self._brake_stage = "done"
                self._brake_done_event.set()
            return
        mode, gait, err, _, _, _, speed, abs_gy, abs_gz = kin
        if mode in (5, 7):
            self._publish(STOPMOVE_API_ID, {})
            self._servo_mode = "idle"
            self._brake_stage = "done"
            self._brake_done_event.set()
            return

        elapsed = now - self._brake_stage_at
        if self._brake_stage == "reverse_pulse":
            if elapsed < 0.06:
                self._publish(MOVE_API_ID, {"x": -0.10, "y": 0.0, "z": 0.0})
                return
            self._brake_stage = "touchdown"
            self._brake_stage_at = now
            elapsed = 0.0

        if self._brake_stage == "touchdown":
            self._publish(STOPMOVE_API_ID, {})
            if speed <= 0.065 or elapsed >= 0.20:
                if err == 0:
                    self._brake_stage = "joint_lock"
                    self._brake_stage_at = now
                    self._brake_calm_streak = 0
                    self._publish(STANDUP_API_ID, {})
                else:
                    self._brake_stage = "balance_stand"
                    self._brake_stage_at = now
                    self._brake_calm_streak = 0
            return

        if self._brake_stage == "joint_lock":
            if elapsed < 0.07 and mode != 6:
                self._publish(STANDUP_API_ID, {})
            if speed <= 0.020 and abs_gy <= 0.08 and abs_gz <= 0.08:
                self._brake_calm_streak += 1
            else:
                self._brake_calm_streak = 0
            if (elapsed >= 0.22 and self._brake_calm_streak >= 3) or elapsed >= 0.55:
                self._brake_stage = "balance_stand"
                self._brake_stage_at = now
                self._brake_calm_streak = 0
                self._brake_last_balance_at = now
                self._publish(BALANCESTAND_API_ID, {})
            return

        if self._brake_stage == "balance_stand":
            if mode != 1 and (now - self._brake_last_balance_at) >= 0.16:
                self._publish(BALANCESTAND_API_ID, {})
                self._brake_last_balance_at = now
            else:
                self._publish(STOPMOVE_API_ID, {})
            if mode == 1 and gait == 0 and speed <= 0.035 and abs_gz <= 0.08:
                self._brake_calm_streak += 1
                if self._brake_calm_streak >= 2:
                    self._servo_mode = "idle"
                    self._brake_stage = "done"
                    self._brake_done_event.set()
            else:
                self._brake_calm_streak = 0
                if elapsed >= 1.50:
                    if mode == 6:
                        self._publish(BALANCESTAND_API_ID, {})
                    self._publish(STOPMOVE_API_ID, {})
                    self._servo_mode = "idle"
                    self._brake_stage = "done"
                    self._brake_done_event.set()

    def _servo_tick(self) -> None:
        with self.command_lock:
            if not self.execute_live or self.motion_fault is not None:
                return
            now = time.monotonic()
            if self._servo_mode == "braking":
                self._step_brake_locked(now)
                return
            if self._servo_mode == "idle":
                return

            kin = self._kinematics_snapshot()
            if kin is None:
                return
            mode, _, _, cur_xy, cur_yaw, mvx, _, _, _ = kin

            if self._servo_mode == "forward":
                live_depth_m = estimate_live_front_depth_m(
                    self._fwd_cam_depth_m,
                    self._fwd_anchor_xy,
                    cur_xy,
                    self._fwd_anchor_yaw,
                )
                remaining_m = live_depth_m - self.target_stop_depth_m
                cmd_vx, cmd_wz, _, reached = compute_piper_forward_servo(
                    remaining_m,
                    mvx,
                    mode,
                    cur_yaw,
                    self._fwd_target_yaw,
                    visual_bearing_deg=self._fwd_visual_bearing_deg,
                )
                if reached:
                    self._start_brake_locked(now, early_arrival=True)
                    return
                self.reversing = False
                self.moving = True
                self.last_actual_cmd = (cmd_vx, cmd_wz)
                self._publish(MOVE_API_ID, {"x": float(cmd_vx), "y": 0.0, "z": float(cmd_wz)})
                return

            if self._servo_mode == "turn":
                if self._turn_max_delta_rad is not None:
                    turned_rad = abs(normalize_angle_rad(cur_yaw - self._turn_anchor_yaw))
                    if turned_rad >= self._turn_max_delta_rad:
                        self._early_turn_done = True
                        self._start_brake_locked(now, early_arrival=False)
                        return
                fwd_creep = compute_forward_creep_m(self._turn_anchor_xy, cur_xy, cur_yaw)
                cmd_vx = compute_anti_creep_reverse_trim(mvx, fwd_creep)
                self.reversing = False
                self.moving = True
                self.last_actual_cmd = (cmd_vx, self._turn_wz_rps)
                self._publish(
                    MOVE_API_ID,
                    {"x": float(cmd_vx), "y": 0.0, "z": float(self._turn_wz_rps)},
                )
                return

            if self._servo_mode == "reverse":
                progress_m = -compute_projected_forward_m(
                    self._rev_anchor_xy, cur_xy, self._rev_anchor_yaw
                )
                retreat_rem_m = self._rev_target_retreat_m - progress_m
                cmd_vx, cmd_wz, reached = compute_piper_reverse_servo(
                    retreat_rem_m, mvx, cur_yaw, self._rev_anchor_yaw
                )
                if reached:
                    self._start_brake_locked(now, early_arrival=True)
                    return
                self.reversing = True
                self.moving = True
                self.last_actual_cmd = (cmd_vx, cmd_wz)
                self._publish(MOVE_API_ID, {"x": float(cmd_vx), "y": 0.0, "z": float(cmd_wz)})

    def is_braking(self) -> bool:
        with self.command_lock:
            return self._servo_mode == "braking"

    def wait_brake_done(self, timeout_s: float = 2.6) -> bool:
        return self._brake_done_event.wait(timeout=timeout_s)

    def consume_early_arrival(self) -> bool:
        with self.command_lock:
            val = self._early_arrival_latched
            self._early_arrival_latched = False
            return val

    def consume_early_turn_done(self) -> bool:
        with self.command_lock:
            val = self._early_turn_done
            self._early_turn_done = False
            return val

    def command_decision(
        self,
        decision: BasketAlignmentDecision,
        observation,
        sport_xy: tuple[float, float],
        sport_yaw: float,
        reverse_recovery: BasketReverseRecovery | None,
    ) -> None:
        with self.command_lock:
            if self.motion_fault:
                raise RuntimeError(self.motion_fault)
            now = time.monotonic()
            moving_cmd = abs(decision.forward_mps) > 1e-6 or abs(decision.yaw_rate_rps) > 1e-6
            if not moving_cmd:
                if self._servo_mode not in ("idle", "braking") or self.moving:
                    self._start_brake_locked(now, early_arrival=False)
                return

            # 1. Reverse recovery: 50 Hz straight heading-locked retreat
            if decision.forward_mps < 0.0:
                anchor_xy = (
                    reverse_recovery.start_xy
                    if (reverse_recovery is not None and reverse_recovery.start_xy is not None)
                    else sport_xy
                )
                anchor_yaw = (
                    reverse_recovery.start_yaw
                    if (reverse_recovery is not None and reverse_recovery.start_yaw is not None)
                    else sport_yaw
                )
                max_budget_m = (
                    reverse_recovery.config.distance_m - 0.015
                    if reverse_recovery is not None
                    else 0.14
                )
                if reverse_recovery is not None and reverse_recovery.stand_off:
                    cur_prog = max(
                        0.0, -compute_projected_forward_m(anchor_xy, sport_xy, anchor_yaw)
                    )
                    cam_need = (
                        cur_prog + max(0.01, (reverse_recovery.config.restore_depth_m + 0.004) - observation.near_depth_m)
                        if observation is not None and math.isfinite(observation.near_depth_m)
                        else reverse_recovery.required_retreat_m + 0.010
                    )
                    target_retreat = min(
                        max_budget_m,
                        max(reverse_recovery.required_retreat_m + 0.008, cam_need),
                    )
                else:
                    target_retreat = max_budget_m
                self._rev_anchor_xy = tuple(anchor_xy)
                self._rev_anchor_yaw = float(anchor_yaw)
                self._rev_target_retreat_m = max(0.012, float(target_retreat))
                self._servo_mode = "reverse"
                self.reversing = True
                self.moving = True
                return

            # 2. Forward approach: 50 Hz bias-compensated speed + heading hold + odometry cutoff
            if decision.forward_mps > 0.0:
                raw_near = (
                    observation.near_depth_m
                    if (observation is not None and math.isfinite(observation.near_depth_m))
                    else decision.control_depth_m
                )
                if raw_near is None or not math.isfinite(raw_near):
                    self._start_brake_locked(now, early_arrival=False)
                    return
                cam_depth = (
                    min(float(raw_near), float(decision.control_depth_m))
                    if (decision.control_depth_m is not None and math.isfinite(decision.control_depth_m))
                    else float(raw_near)
                )
                full_unclipped = bool(
                    observation is not None
                    and not observation.narrow_side_fragment
                    and not observation.fills_lateral_view
                    and math.isfinite(observation.bearing_deg)
                )
                if self._servo_mode != "forward":
                    if full_unclipped:
                        corr_rad = max(
                            -math.radians(4.5),
                            min(math.radians(4.5), -0.55 * math.radians(observation.bearing_deg)),
                        )
                        self._fwd_target_yaw = normalize_angle_rad(sport_yaw + corr_rad)
                    else:
                        self._fwd_target_yaw = float(sport_yaw)
                elif full_unclipped and abs(observation.bearing_deg) <= 5.5:
                    corr_rad = max(
                        -math.radians(3.0),
                        min(math.radians(3.0), -0.35 * math.radians(observation.bearing_deg)),
                    )
                    self._fwd_target_yaw = normalize_angle_rad(sport_yaw + corr_rad)

                self._fwd_cam_depth_m = cam_depth
                self._fwd_anchor_xy = tuple(sport_xy)
                self._fwd_anchor_yaw = float(sport_yaw)
                self._fwd_visual_bearing_deg = (
                    float(observation.bearing_deg) if full_unclipped else None
                )
                self._servo_mode = "forward"
                self.reversing = False
                self.moving = True
                return

            # 3. Pure in-place turn: 50 Hz anti-creep + early yaw completion cutoff
            wz = float(decision.yaw_rate_rps)
            sign = 1.0 if wz >= 0.0 else -1.0
            # Ensure yaw rate clears Go2's quadruped stepping static friction deadband
            wz_eff = sign * max(0.15, min(0.24, abs(wz)))
            if self._servo_mode != "turn" or (wz_eff * self._turn_wz_rps) < 0.0:
                self._turn_anchor_xy = tuple(sport_xy)
            self._turn_anchor_yaw = float(sport_yaw)
            self._turn_wz_rps = wz_eff
            if (
                decision.state != "yaw_search"
                and observation is not None
                and not observation.narrow_side_fragment
                and math.isfinite(observation.bearing_deg)
            ):
                self._turn_max_delta_rad = max(
                    math.radians(1.2),
                    abs(math.radians(observation.bearing_deg)) - math.radians(1.2),
                )
            elif decision.state == "turn_reacquire":
                # Step partial-edge reacquire in bounded ~7 deg increments per camera frame
                self._turn_max_delta_rad = math.radians(7.0)
            else:
                self._turn_max_delta_rad = None
            self._servo_mode = "turn"
            self.reversing = False
            self.moving = True

    def fresh_rear_clearance(self) -> float | None:
        if (
            self.latest_scan is None
            or time.monotonic() - self.latest_scan_monotonic > 0.5
            or self.count_publishers("/scan") != 1
        ):
            return None
        return rear_clearance(self.latest_scan)

    def fresh_turn_clearance(self) -> float | None:
        scan = self.latest_scan
        if (
            scan is None
            or time.monotonic() - self.latest_scan_monotonic > 0.5
            or self.count_publishers("/scan") != 1
        ):
            return None
        quadrants: list[list[float]] = [[] for _ in range(4)]
        for i, raw in enumerate(scan.ranges):
            value = usable_scan_range(raw, scan.range_min, scan.range_max)
            if value is not None:
                angle = (scan.angle_min + i * scan.angle_increment) % (2 * math.pi)
                quadrants[int(angle / (math.pi / 2)) % 4].append(value)
        if any(not values for values in quadrants):
            return None
        return min(min(values) for values in quadrants)

    def _publish(self, api_id: int, payload: dict[str, float]) -> None:
        request = Request()
        request.header.identity.api_id = api_id
        request.parameter = json.dumps(payload, separators=(",", ":"))
        self.publisher.publish(request)

    def stop(self, *, synchronous_fallback: bool = False) -> None:
        if not synchronous_fallback and self.execute_live:
            with self.command_lock:
                self._start_brake_locked(time.monotonic(), early_arrival=False)
            if self._brake_done_event.wait(timeout=2.6):
                return
        with self.command_lock:
            self.moving = False
            self.reversing = False
            self._servo_mode = "idle"
            self._brake_done_event.set()
        lock_legs_then_balance_stand(
            self._publish,
            lambda: (self.latest_state, time.monotonic() - self.latest_state_monotonic),
            time.sleep,
        )

    def ready(self) -> bool:
        return (
            self.latest_state is not None
            and self.publisher.get_subscription_count() >= 1
            and time.monotonic() - self.latest_state_monotonic <= 1.0
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--host", default=os.environ.get("GO2_RGBD_HOST", "192.168.123.18"))
    parser.add_argument("--port", type=int, default=5601)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument(
        "--max-runtime",
        type=float,
        default=60.0,
        help="total seconds; 0 continues until docked or stopped (safety guards remain)",
    )
    parser.add_argument("--stop-depth", type=float, default=0.30)
    parser.add_argument("--stop-bearing", type=float, default=180.0)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--map-staging-edge-reacquire",
        action="store_true",
        help=(
            "after arriving at the basket approach zone, allow bounded partial-edge "
            "turn/approach reacquisition before full-basket lock"
        ),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("output/autonomous_basket_docking"),
    )
    args = parser.parse_args()
    if os.environ.get("GO2_TASK_DASHBOARD") == "1":
        args.headless = True
    if args.execute and args.confirm != "AUTONOMOUS_BASKET_DOCK":
        parser.error("live motion requires --confirm AUTONOMOUS_BASKET_DOCK")
    if not valid_runtime(args.max_runtime):
        parser.error("--max-runtime must be 0 (no total limit) or 10..120 seconds")
    if not 0.20 <= args.stop_depth <= 0.50:
        parser.error("--stop-depth must be in 0.20..0.50 m")
    if not 0.0 < args.stop_bearing <= 180.0:
        parser.error("--stop-bearing must be in (0,180] degrees")
    return args


def add_controller_overlay(canvas, observation, decision, execute: bool):
    height, width = canvas.shape[:2]
    mode = "LIVE AUTONOMOUS" if execute else "DRY RUN / NO MOTION"
    control_depth = (
        f"{decision.control_depth_m:.3f}m"
        if decision.control_depth_m is not None
        else "n/a"
    )
    detail = (
        f"{mode} state={decision.state} "
        f"ctrl_depth={control_depth} "
        f"cmd=({decision.forward_mps:+.3f}m/s,"
        f"{decision.yaw_rate_rps:+.3f}rad/s)"
    )
    cv2.rectangle(canvas, (0, height - 58), (width, height), (0, 0, 0), -1)
    cv2.putText(
        canvas,
        detail,
        (12, height - 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (80, 255, 80) if execute else (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        decision.reason,
        (12, height - 10),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.46,
        (80, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return canvas


def main() -> int:
    args = parse_args()
    run_dir = args.output / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    log_path = run_dir / "docking.jsonl"

    detector = YellowBasketDetector()
    dashboard = DashboardPublisher()
    policy = BasketAlignmentPolicy(
        BasketAlignmentConfig(
            success_max_depth_m=args.stop_depth,
            success_max_bearing_deg=args.stop_bearing,
            # Turn in place first if bearing > 5 deg so forward creep never sweeps the basket off-screen
            align_before_drive_deg=min(5.0, max(3.5, args.stop_bearing)),
            maximum_yaw_rate_rps=0.20,
            yaw_slew_per_frame_rps=0.12,
        )
    )
    edge_reacquirer = (
        MapStagingEdgeReacquirer(
            args.stop_depth,
            args.stop_bearing,
            turn_rate_rps=0.18,
            max_usable_depth_m=1.35,
            max_forward_progress_m=0.90,
            max_planar_displacement_m=1.10,
        )
        if args.map_staging_edge_reacquire
        else None
    )
    reverse_recovery = BasketReverseRecovery(
        BasketReverseConfig(
            distance_m=0.22,
            speed_mps=0.12,
            minimum_arrival_depth_m=args.stop_depth - .02,
            restore_depth_m=args.stop_depth,
            timeout_s=9.0,
            max_lateral_drift_m=0.10,
            max_yaw_drift_deg=12.0,
            allow_view_recovery=args.map_staging_edge_reacquire,
        )
    )
    yaw_search = BasketYawSearch() if args.map_staging_edge_reacquire else None
    source = TcpRgbdSource(host=args.host, port=args.port, timeout_s=args.timeout)
    display = (
        None
        if args.headless
        else TkDisplay("Go2 front RGB-D - AUTONOMOUS yellow-basket docking")
    )

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = BasketDockingSportNode(stop_depth_m=args.stop_depth)
    source_started = False
    executor = None
    spin_thread = None
    execute = bool(args.execute)
    detection_streak = 0
    command_active = False
    start_time = time.monotonic()
    print("YELLOW BASKET AUTONOMOUS DOCKING")
    print("Mode:", "LIVE MOTION" if execute else "DRY RUN / NO MOTION")
    print(
        f"Target: front-edge depth {args.stop_depth-.02:.2f}..{args.stop_depth:.2f} m; "
        "50Hz PiPER bias-compensated servo + JointLock(1004)->BalanceStand(1002) braking; "
        f"complete-view bearing <={args.stop_bearing:.1f} deg; missing target/safety limit => STOP",
        flush=True,
    )
    print(f"Output: {run_dir}", flush=True)

    def safe_stop(*, sync_fallback: bool = False) -> None:
        nonlocal command_active
        if execute and (command_active or node.is_braking()):
            try:
                node.stop(synchronous_fallback=sync_fallback)
            except Exception as error:
                print(
                    f"WARNING: local STOPMOVE failed: {error}; supervisor stop remains required",
                    flush=True,
                )
            finally:
                command_active = False

    observation = None
    sport_xy = (0.0, 0.0)
    sport_yaw = 0.0

    def dispatch(decision) -> None:
        nonlocal command_active
        if not execute:
            return
        moving = abs(decision.forward_mps) > 1e-6 or abs(decision.yaw_rate_rps) > 1e-6
        node.command_decision(decision, observation, sport_xy, sport_yaw, reverse_recovery)
        if moving:
            command_active = True
        elif command_active:
            node.wait_brake_done(timeout_s=2.6)
            command_active = False

    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.10)
        if not node.ready():
            print("ERROR: Unitree Sport command/state endpoints are not ready")
            return 3

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        node.execute_live = execute

        source.start()
        source_started = True
        with log_path.open("a", encoding="utf-8") as log_file:
            while within_runtime(time.monotonic() - start_time, args.max_runtime):
                if not node.ready():
                    safe_stop()
                    print("ERROR: fresh /lf/sportmodestate became unavailable")
                    return 4

                # If 50 Hz servo just triggered early arrival or turn completion braking,
                # wait for JointLock -> BalanceStand settle and flush any pre-stop buffered frame.
                if execute and node.is_braking():
                    node.wait_brake_done(timeout_s=2.6)
                    node.frame_at = time.monotonic()
                early_arrived = execute and node.consume_early_arrival()
                early_turned = execute and node.consume_early_turn_done()
                if early_arrived or early_turned:
                    if early_arrived:
                        policy.refresh_for_stationary_verify()
                    # Flush one potentially in-flight TCP frame captured while decelerating
                    _ = source.read()
                    node.frame_at = time.monotonic()

                frame = source.read()
                observation = detector.detect(
                    frame.color_bgr, frame.aligned_depth_m, frame.intrinsics
                )
                node.frame_at = time.monotonic()
                if node.motion_fault:
                    safe_stop()
                    print("ERROR: " + node.motion_fault)
                    return 7
                if not node.ready():
                    safe_stop()
                    print("ERROR: Sport state became stale during RGB-D read/detection")
                    return 4
                detection_streak = detection_streak + 1 if observation else 0
                sport_state = node.latest_state
                sport_xy = tuple(float(v) for v in sport_state.position[:2])
                sport_yaw = float(sport_state.imu_state.rpy[2])

                # Once full-basket approach has locked, let BasketAlignmentPolicy handle
                # continuous close-range edge clipping first instead of interrupting with 3-frame hold.
                prefer_locked_policy = bool(
                    edge_reacquirer is not None
                    and edge_reacquirer.finished
                    and policy._basket_locked
                    and policy._approach_started
                )
                if prefer_locked_policy:
                    policy_decision = policy.update(observation)
                    if policy_decision.state != "hold":
                        decision = policy_decision
                    else:
                        edge_decision = edge_reacquirer.update(
                            observation, sport_yaw, sport_xy
                        )
                        decision = edge_decision if edge_decision is not None else policy_decision
                else:
                    edge_decision = (
                        edge_reacquirer.update(observation, sport_yaw, sport_xy)
                        if edge_reacquirer is not None
                        else None
                    )
                    decision = (
                        edge_decision
                        if edge_decision is not None
                        else policy.update(observation)
                    )

                rear_depth = node.fresh_rear_clearance()
                if reverse_recovery is not None:
                    reverse_completed_before = reverse_recovery.completed
                    recovery_decision = reacquisition_decision(
                        observation,
                        decision,
                        yaw_search,
                        reverse_recovery,
                        sport_xy,
                        sport_yaw,
                        node.fresh_turn_clearance(),
                        rear_depth,
                        time.monotonic(),
                    )
                    if recovery_decision is not None:
                        decision = recovery_decision
                    if (
                        recovery_decision is not None
                        and edge_reacquirer is not None
                        and recovery_decision.reason == "basket reacquired; handing over to visual servo"
                    ):
                        edge_reacquirer.rearm_after_search()
                        policy.reset()
                    if (
                        not reverse_completed_before
                        and reverse_recovery.completed
                        and reverse_recovery.failure is None
                        and recovery_decision is not None
                    ):
                        if edge_reacquirer is not None:
                            edge_reacquirer = MapStagingEdgeReacquirer(
                                args.stop_depth,
                                args.stop_bearing,
                                minimum_edge_width_fraction=(
                                    0.35 if reverse_recovery.stand_off else 0.08
                                ),
                                turn_rate_rps=0.18,
                                max_usable_depth_m=1.35,
                                max_forward_progress_m=0.90,
                                max_planar_displacement_m=1.10,
                            )
                        policy.reset()
                    if reverse_recovery.failure:
                        decision = BasketAlignmentDecision(
                            'blocked', 0., 0., 0, False, reverse_recovery.failure)
                if decision.aligned and not parking_arrival_valid(
                        observation, decision, args.stop_depth-.02, args.stop_depth):
                    decision = BasketAlignmentDecision(
                        'blocked', 0., 0., 0, False,
                        'parking arrival raw/tracked depth band not verified; no drop permitted')

                dispatch(decision)
                edge_reacquire_turn = decision.state == "turn_reacquire"
                tracked_edge_motion = bool(
                    observation is not None
                    and observation.narrow_side_fragment
                    and decision.state in ("approach", "approach_partial")
                    and decision.forward_mps > 0.0
                )
                actual_vx, actual_wz = node.last_actual_cmd

                record = {
                    "frame_id": frame.frame_id,
                    "timestamp_ms": frame.timestamp_ms,
                    "wall_time_s": time.time(),
                    "sport_yaw_rad": sport_yaw,
                    "sport_position_xy": list(sport_xy),
                    **sport_feedback_record(sport_state),
                    "edge_approach_anchor_xy": (
                        edge_reacquirer.approach_start_xy
                        if edge_reacquirer is not None
                        else None
                    ),
                    "edge_approach_anchor_yaw_rad": (
                        edge_reacquirer.approach_start_yaw_rad
                        if edge_reacquirer is not None
                        else None
                    ),
                    "edge_forward_progress_m": (
                        edge_reacquirer.forward_progress_m
                        if edge_reacquirer is not None
                        else None
                    ),
                    "edge_planar_displacement_m": (
                        edge_reacquirer.planar_displacement_m
                        if edge_reacquirer is not None
                        else None
                    ),
                    "detected": observation is not None,
                    "motion_eligible_detection": (
                        observation is not None
                        and (
                            not observation.narrow_side_fragment
                            or tracked_edge_motion
                            or edge_reacquire_turn
                            or decision.aligned
                        )
                    ),
                    "tracked_edge_motion": tracked_edge_motion,
                    "edge_reacquire_turn": edge_reacquire_turn,
                    "execute": execute,
                    "detection_streak": detection_streak,
                    "state": decision.state,
                    "forward_mps": decision.forward_mps,
                    "yaw_rate_rps": decision.yaw_rate_rps,
                    "actual_servo_vx_mps": actual_vx,
                    "actual_servo_wz_rps": actual_wz,
                    "early_arrived_before_frame": early_arrived,
                    "stable_count": decision.stable_count,
                    "aligned": decision.aligned,
                    "reason": decision.reason,
                    "control_depth_m": decision.control_depth_m,
                    "control_bearing_deg": decision.control_bearing_deg,
                    "rear_clearance_m": rear_depth,
                    "scan_receive_age_s": (
                        time.monotonic() - node.latest_scan_monotonic
                        if node.latest_scan is not None
                        else None
                    ),
                    "scan_publishers": node.count_publishers("/scan"),
                    "sport_receive_age_s": time.monotonic() - node.latest_state_monotonic,
                    "reverse_recovery_completed": (
                        reverse_recovery.completed
                        if reverse_recovery is not None
                        else False
                    ),
                    "stand_off_reverse": reverse_recovery.stand_off,
                    "stand_off_required": reverse_recovery.stand_off_required,
                    "stand_off_reference_depth_m": reverse_recovery.stand_off_reference_depth_m,
                    "required_retreat_m": reverse_recovery.required_retreat_m,
                    "reference_depth_estimate_m": reverse_recovery.reference_depth_estimate(
                        sport_xy
                    ),
                    "minimum_parking_depth_m": args.stop_depth - 0.02,
                }
                if observation is not None:
                    record.update(
                        {
                            "bbox_xyxy": list(observation.bbox_xyxy),
                            "depth_m": observation.depth_m,
                            "near_depth_m": observation.near_depth_m,
                            "safety_depth_m": observation.safety_depth_m,
                            "bearing_deg": observation.bearing_deg,
                        }
                    )
                log_file.write(json.dumps(record, ensure_ascii=False) + "\n")
                log_file.flush()
                if decision.state == "blocked":
                    safe_stop()
                    print(
                        "ERROR: bounded basket alignment stopped: " + decision.reason,
                        flush=True,
                    )
                    if edge_reacquirer is not None:
                        print(
                            f"PARTIAL APPROACH GUARD: forward_progress={edge_reacquirer.forward_progress_m:.3f}m "
                            f"planar_displacement={edge_reacquirer.planar_displacement_m:.3f}m",
                            flush=True,
                        )
                    return 7
                dashboard.publish(
                    {
                        "kind": "basket",
                        "frame_id": frame.frame_id,
                        "camera_timestamp_ms": frame.timestamp_ms,
                        "width": frame.color_bgr.shape[1],
                        "height": frame.color_bgr.shape[0],
                        "state": decision.state,
                        "detections": (
                            [
                                {
                                    "class_name": "yellow_basket",
                                    "bbox_xyxy": list(observation.bbox_xyxy),
                                    "confidence": observation.confidence,
                                    "distance_m": observation.near_depth_m,
                                    "bearing_deg": observation.bearing_deg,
                                    "accepted": bool(record["motion_eligible_detection"]),
                                }
                            ]
                            if observation is not None
                            else []
                        ),
                    }
                )

                canvas = draw_basket_overlay(
                    frame.color_bgr,
                    observation,
                    tracked_edge=tracked_edge_motion,
                    edge_reacquire_turn=edge_reacquire_turn,
                    reverse_reacquire=decision.state == "reverse_reacquire",
                    live_motion=execute,
                )
                canvas = add_controller_overlay(canvas, observation, decision, execute)
                key = display.show(canvas) if display is not None else 255
                if frame.frame_id % 5 == 0 or decision.aligned:
                    depth = observation.near_depth_m if observation else float("nan")
                    safety_depth = (
                        observation.safety_depth_m if observation else float("nan")
                    )
                    bearing = observation.bearing_deg if observation else float("nan")
                    control_depth_value = (
                        decision.control_depth_m
                        if decision.control_depth_m is not None
                        else float("nan")
                    )
                    progress_detail = (
                        f"edge_forward={edge_reacquirer.forward_progress_m:.3f}m "
                        f"edge_planar={edge_reacquirer.planar_displacement_m:.3f}m "
                        if edge_reacquirer is not None
                        else ""
                    )
                    print(
                        f"frame={frame.frame_id} state={decision.state} "
                        f"raw_near={depth:.3f}m "
                        f"control_near={control_depth_value:.3f}m "
                        f"safety={safety_depth:.3f}m "
                        f"bearing={bearing:+.1f}deg "
                        f"{progress_detail}"
                        f"cmd=({decision.forward_mps:+.3f},{decision.yaw_rate_rps:+.3f}) "
                        f"servo=({actual_vx:+.3f},{actual_wz:+.3f})",
                        flush=True,
                    )
                if decision.aligned:
                    safe_stop()
                    print(
                        "DOCKING SUCCEEDED: front-edge parking range "
                        f"{args.stop_depth-.02:.2f}..{args.stop_depth:.2f} m verified; "
                        "JointLock->BalanceStand stop latched",
                        flush=True,
                    )
                    return 0
                if reverse_recovery is not None and reverse_recovery.failure:
                    safe_stop()
                    print(
                        f"ERROR: {reverse_recovery.failure}; no drop is permitted",
                        flush=True,
                    )
                    return 7
                if key in (27, ord("q"), ord("Q")):
                    safe_stop()
                    print("Docking stopped by operator")
                    return 130

        safe_stop()
        print("ERROR: autonomous docking timed out")
        return 5
    except KeyboardInterrupt:
        safe_stop()
        return 130
    except Exception as exc:
        safe_stop()
        print(f"ERROR: {type(exc).__name__}: {exc}")
        return 6
    finally:
        node.execute_live = False
        safe_stop(sync_fallback=True)
        if source_started:
            source.stop()
        if display is not None:
            display.close()
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
