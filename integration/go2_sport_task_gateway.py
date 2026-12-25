#!/usr/bin/env python3
"""Execute supervised trash-task commands through Unitree Sport with watchdogs."""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
from lateral_drift_control import lateral_command
from forward_heading_control import forward_heading_command

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.exceptions import ROSInterruptException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from d1_interfaces.action import PickObject
from d1_interfaces.msg import ArmTaskStatus
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

from lidar_turn_clearance import (
    odom_points_to_body,
    swept_footprint_clearance,
    translated_footprint_clearance,
)
from lidar_fault_record import write_lidar_record
from turn_completion_policy import TurnCompletionGuard, turn_command_rate
from lateral_completion_policy import LateralCompletionGuard
from segmented_lateral_policy import SegmentedLateralPolicy
from face_basket_in_place import compute_anti_creep_reverse_trim
from go2_piper_chassis_control import clamp_piper_walk_speed
from arm_pick_handoff import (
    arm_pick_seed,
    body_point_to_odom,
    dynamic_lateral_pick_seed,
    odom_point_to_body,
    pick_result_error,
    stowed_maximum_delta,
)


MOVE_API_ID = 1008
STOPMOVE_API_ID = 1003
BALANCESTAND_API_ID = 1002
STANDUP_API_ID = 1004
STANDDOWN_API_ID = 1005


def yaw_from_unitree_quaternion(values) -> float:
    """Return yaw from Unitree's documented [w, x, y, z] quaternion."""
    w, x, y, z = (float(value) for value in values)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def angle_delta(end: float, start: float) -> float:
    return math.atan2(math.sin(end - start), math.cos(end - start))


def parse_args() -> tuple[argparse.Namespace, list[str]]:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--bind-host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5602)
    parser.add_argument(
        "--motion-mode",
        choices=("rotate-only", "forward-only", "follow"),
        default="rotate-only",
    )
    parser.add_argument("--max-forward", type=float, default=0.10)
    parser.add_argument("--max-lateral", type=float, default=0.0)
    parser.add_argument("--max-yaw-rate", type=float, default=0.35)
    parser.add_argument("--packet-timeout", type=float, default=1.20)
    parser.add_argument("--max-motion-time", type=float, default=30.0)
    parser.add_argument("--max-translation-drift", type=float, default=0.30)
    parser.add_argument("--center-confirm-time", type=float, default=3.0)
    parser.add_argument("--center-confirm-frames", type=int, default=0,
                        help="distinct centered camera frames; zero retains timed confirmation")
    parser.add_argument("--post-center-forward-distance", type=float, default=0.20)
    parser.add_argument("--post-center-min-turn-clearance-x", type=float, default=0.38,
                        help="minimum target body-x clearance (m) to preserve before turning; caps final forward")
    parser.add_argument("--post-center-forward-speed", type=float, default=0.08)
    parser.add_argument("--post-center-forward-timeout", type=float, default=6.0)
    parser.add_argument("--post-center-forward-max-cross-track", type=float, default=0.05)
    parser.add_argument("--post-center-forward-max-yaw-drift-degrees", type=float, default=8.0)
    parser.add_argument("--post-center-forward-cross-track-gain", type=float, default=0.0)
    parser.add_argument("--post-center-forward-correction-max-lateral", type=float, default=0.0)
    parser.add_argument("--post-center-forward-yaw-gain", type=float, default=0.0)
    parser.add_argument("--post-center-forward-correction-max-yaw-rate", type=float, default=0.0)
    parser.add_argument("--settle-between-stages", action="store_true")
    parser.add_argument("--skip-post-turn-staging", action="store_true",
                        help="enter lying_down directly after post-turn settle without D1 lateral/forward shift")
    parser.add_argument("--skip-post-lateral-forward", action="store_true",
                        help="enter lying_down directly after post-turn lateral shift without D1 post-lateral forward shift")
    parser.add_argument("--sport-state-max-age", type=float, default=0.5)
    parser.add_argument("--post-center-turn-degrees", type=float, default=97.0)
    parser.add_argument("--post-center-turn-yaw-rate", type=float, default=0.20)
    parser.add_argument("--post-center-turn-min-yaw-rate", type=float, default=0.12)
    parser.add_argument("--post-center-turn-tolerance-degrees", type=float, default=7.0)
    parser.add_argument("--post-center-turn-timeout", type=float, default=25.0)
    parser.add_argument("--post-center-max-drift", type=float, default=0.10)
    parser.add_argument("--post-center-turn-drift-gain", type=float, default=0.0)
    parser.add_argument("--post-center-turn-max-correction-speed", type=float, default=0.0)
    parser.add_argument("--post-turn-lateral-distance", type=float, default=0.17)
    parser.add_argument("--post-turn-lateral-speed", type=float, default=0.05)
    parser.add_argument("--post-turn-lateral-timeout", type=float, default=7.0,
                        help="Minimum finite stage budget; actual budget also allows slow gait progress")
    parser.add_argument("--post-turn-lateral-max-forward-drift", type=float, default=0.05)
    parser.add_argument("--post-turn-lateral-max-yaw-drift-degrees", type=float, default=8.0)
    parser.add_argument("--post-turn-lateral-forward-gain", type=float, default=0.5)
    parser.add_argument("--post-turn-lateral-yaw-gain", type=float, default=0.8)
    parser.add_argument("--post-turn-lateral-correction-max-forward", type=float, default=0.025)
    parser.add_argument("--post-turn-lateral-correction-max-yaw-rate", type=float, default=0.08)
    parser.add_argument("--post-lateral-forward-distance", type=float, default=0.10)
    parser.add_argument("--post-lateral-forward-speed", type=float, default=0.05)
    parser.add_argument("--post-lateral-forward-timeout", type=float, default=5.0)
    parser.add_argument("--post-lateral-forward-max-cross-track", type=float, default=0.04)
    parser.add_argument("--post-lateral-forward-max-yaw-drift-degrees", type=float, default=5.0)
    parser.add_argument("--post-lateral-forward-yaw-gain", type=float, default=0.8)
    parser.add_argument("--post-lateral-forward-correction-max-yaw-rate", type=float, default=0.08)
    parser.add_argument("--minimum-visible-turn-clearance", type=float, default=0.75)
    parser.add_argument("--turn-emergency-clearance", type=float, default=0.45)
    parser.add_argument("--turn-clearance-max-age", type=float, default=0.75)
    parser.add_argument("--lidar-topic", default="/utlidar/cloud_deskewed")
    parser.add_argument("--lidar-max-age", type=float, default=0.60)
    parser.add_argument("--minimum-lidar-sweep-clearance", type=float, default=0.12)
    parser.add_argument("--lidar-emergency-clearance", type=float, default=0.06)
    parser.add_argument("--go2-footprint-half-length", type=float, default=0.48)
    parser.add_argument("--go2-footprint-half-width", type=float, default=0.25)
    parser.add_argument("--lie-transition-time", type=float, default=2.0)
    parser.add_argument("--arm-pick-start-timeout", type=float, default=120.0)
    parser.add_argument("--arm-pick-finish-timeout", type=float, default=180.0)
    parser.add_argument("--arm-task-status-discovery-timeout", type=float, default=10.0)
    parser.add_argument("--auto-arm-pick", action="store_true")
    parser.add_argument("--base-only-fixed-arm", action="store_true",
                        help="supervised empty run; arm mechanically secured, no D1 commands")
    parser.add_argument("--lying-hold-seconds", type=float, default=5.0)
    parser.add_argument("--fixed-wrist-demo", action="store_true")
    parser.add_argument(
        "--commissioning-skip-arm-pick",
        action="store_true",
        help=(
            "exercise the locomotion/return state machine without commanding "
            "D1; never use this flag to claim a successful pick"
        ),
    )
    parser.add_argument(
        "--commissioning-fallback-after-pick",
        action="store_true",
        help=("attempt one real pick; only after a failed result and live "
              "READY_STOWED/PAYLOAD_EMPTY/POSE_STOWED plus physical joint "
              "checks, stand up with synthetic no-payload transport"),
    )
    parser.add_argument(
        "--resume-lying-arm-pick",
        choices=("left", "right"),
        default=None,
        help=(
            "resume only from an operator-verified lying Go2 handoff; value is "
            "the target side in D1 base_link"
        ),
    )
    parser.add_argument(
        "--arm-pick-transport",
        choices=("native", "subprocess-fastrtps"),
        default="native",
    )
    parser.add_argument("--arm-pick-action", default="/arm/tasks/pick_object")
    parser.add_argument("--piper-pick-handoff-file", type=Path,
                        help="export the stationary pickup checkpoint and keep the base stopped")
    parser.add_argument("--resume-stationary-piper-pick", nargs=2, metavar=("OBJECT","SIDE"),
                        help="attended PiPER handoff with Go2 already lying; only STOP is sent to the base")
    parser.add_argument("--auto-piper-pick", action="store_true",
                        help="automatically dispatch verified PiPER-L carry-held grasp while lying, then stand up")
    parser.add_argument("--piper-transport", choices=("wireless", "wired"), default="wireless")
    parser.add_argument("--piper-pick-confirm", default="",
                        help="explicit ATTENDED_GO2_PIPER confirmation required for --auto-piper-pick")
    parser.add_argument("--piper-pick-result-dir", type=Path, default=None,
                        help="directory for PiPER-L handoff checkpoint, log, and verified result artifacts")
    parser.add_argument("--arm-pick-target-frame", default="base_link")
    parser.add_argument("--arm-pick-forward-m", type=float, default=0.0)
    parser.add_argument("--arm-pick-lateral-m", type=float, default=0.35)
    parser.add_argument("--arm-pick-height-m", type=float, default=-0.20)
    parser.add_argument("--arm-joint-topic", default="/d1/joint_states")
    parser.add_argument(
        "--arm-legacy-joint-topic",
        default="/joint_states",
        help=(
            "temporary compatibility input for a D1 stack started before the "
            "/d1/joint_states isolation update; messages without Joint0..Joint5 "
            "are ignored"
        ),
    )
    parser.add_argument("--arm-joint-feedback-timeout", type=float, default=1.0)
    parser.add_argument("--arm-stowed-tolerance-rad", type=float, default=0.034906585)
    parser.add_argument("--stand-recovery-time", type=float, default=3.0)
    parser.add_argument("--balance-settle-time", type=float, default=1.5)
    args, ros_args = parser.parse_known_args()
    if not args.execute:
        parser.error("refusing to publish motion without explicit --execute")
    if args.center_confirm_frames < 0:
        parser.error("--center-confirm-frames must be non-negative")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    for name in (
        "max_forward",
        "max_yaw_rate",
        "packet_timeout",
    ):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    if not math.isfinite(args.max_lateral) or args.max_lateral < 0.0:
        parser.error("--max-lateral must be finite and non-negative")
    if not math.isfinite(args.max_motion_time) or args.max_motion_time < 0.0:
        parser.error("--max-motion-time must be finite and non-negative")
    if not math.isfinite(args.max_translation_drift) or args.max_translation_drift <= 0.0:
        parser.error("--max-translation-drift must be finite and positive")
    for name in (
        "center_confirm_time",
        "post_center_forward_distance",
        "post_center_forward_speed",
        "post_center_forward_timeout",
        "post_center_forward_max_cross_track",
        "post_center_forward_max_yaw_drift_degrees",
        "post_center_turn_degrees",
        "post_center_turn_yaw_rate",
        "post_center_turn_min_yaw_rate",
        "post_center_turn_tolerance_degrees",
        "post_center_turn_timeout",
        "post_center_max_drift",
        "post_turn_lateral_distance",
        "post_turn_lateral_speed",
        "post_turn_lateral_timeout",
        "post_turn_lateral_max_forward_drift",
        "post_turn_lateral_max_yaw_drift_degrees",
        "post_turn_lateral_forward_gain",
        "post_turn_lateral_yaw_gain",
        "post_turn_lateral_correction_max_forward",
        "post_turn_lateral_correction_max_yaw_rate",
        "post_lateral_forward_distance",
        "post_lateral_forward_speed",
        "post_lateral_forward_timeout",
        "post_lateral_forward_max_cross_track",
        "post_lateral_forward_max_yaw_drift_degrees",
        "post_lateral_forward_yaw_gain",
        "post_lateral_forward_correction_max_yaw_rate",
        "minimum_visible_turn_clearance",
        "turn_emergency_clearance",
        "turn_clearance_max_age",
        "lidar_max_age",
        "minimum_lidar_sweep_clearance",
        "lidar_emergency_clearance",
        "go2_footprint_half_length",
        "go2_footprint_half_width",
        "lie_transition_time",
        "arm_pick_start_timeout",
        "arm_pick_finish_timeout",
        "arm_task_status_discovery_timeout",
        "arm_joint_feedback_timeout",
        "arm_stowed_tolerance_rad",
        "stand_recovery_time",
        "balance_settle_time",
    ):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0.0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    if args.post_center_turn_degrees >= 180.0:
        parser.error("--post-center-turn-degrees must be less than 180")
    if (not math.isfinite(args.post_center_turn_drift_gain)
            or args.post_center_turn_drift_gain < 0.0):
        parser.error("--post-center-turn-drift-gain must be finite and non-negative")
    if (not math.isfinite(args.post_center_turn_max_correction_speed)
            or not 0.0 <= args.post_center_turn_max_correction_speed <= 0.06):
        parser.error("--post-center-turn-max-correction-speed must be in 0..0.06 m/s")
    if (not math.isfinite(args.post_center_forward_cross_track_gain)
            or args.post_center_forward_cross_track_gain < 0.0):
        parser.error("--post-center-forward-cross-track-gain must be finite and non-negative")
    if (not math.isfinite(args.post_center_forward_correction_max_lateral)
            or not 0.0 <= args.post_center_forward_correction_max_lateral <= 0.05):
        parser.error("--post-center-forward-correction-max-lateral must be in 0..0.05 m/s")
    if (not math.isfinite(args.post_center_forward_yaw_gain)
            or args.post_center_forward_yaw_gain < 0.0):
        parser.error("--post-center-forward-yaw-gain must be finite and non-negative")
    if (not math.isfinite(args.post_center_forward_correction_max_yaw_rate)
            or not 0.0 <= args.post_center_forward_correction_max_yaw_rate <= min(0.08, args.max_yaw_rate)):
        parser.error("--post-center-forward-correction-max-yaw-rate must be in 0..0.08 rad/s")
    if not math.isfinite(args.sport_state_max_age) or args.sport_state_max_age <= 0.0:
        parser.error("--sport-state-max-age must be finite and positive")
    if args.post_turn_lateral_correction_max_forward > 0.025 or args.post_turn_lateral_correction_max_yaw_rate > 0.08:
        parser.error('lateral correction caps must not exceed 0.025 m/s and 0.08 rad/s')
    if args.post_turn_lateral_distance <= SegmentedLateralPolicy.ARRIVAL_REBOUND_M:
        parser.error('lateral distance must exceed the 0.01 m arrival rebound allowance')
    if args.post_turn_lateral_max_yaw_drift_degrees <= math.degrees(SegmentedLateralPolicy.ALIGN_TOLERANCE):
        parser.error('lateral hard yaw guard must exceed the coarse correction threshold')
    if args.post_lateral_forward_correction_max_yaw_rate > min(0.08, args.max_yaw_rate):
        parser.error('post-lateral forward yaw correction must not exceed 0.08 rad/s or the gateway limit')
    if args.post_center_turn_tolerance_degrees >= args.post_center_turn_degrees:
        parser.error("--post-center-turn-tolerance-degrees must be smaller than the turn")
    if args.post_center_turn_yaw_rate > args.max_yaw_rate:
        parser.error("--post-center-turn-yaw-rate must not exceed --max-yaw-rate")
    if args.post_center_turn_min_yaw_rate > args.post_center_turn_yaw_rate:
        parser.error("--post-center-turn-min-yaw-rate must not exceed the turn rate")
    if args.turn_emergency_clearance >= args.minimum_visible_turn_clearance:
        parser.error("--turn-emergency-clearance must be below the selection clearance")
    if args.lidar_emergency_clearance >= args.minimum_lidar_sweep_clearance:
        parser.error("--lidar-emergency-clearance must be below the lidar selection clearance")
    if not args.lidar_topic.startswith("/"):
        parser.error("--lidar-topic must be an absolute ROS topic")
    if not args.arm_pick_action.startswith("/"):
        parser.error("--arm-pick-action must be an absolute ROS action name")
    if not args.arm_joint_topic.startswith("/"):
        parser.error("--arm-joint-topic must be an absolute ROS topic")
    if not args.arm_legacy_joint_topic.startswith("/"):
        parser.error("--arm-legacy-joint-topic must be an absolute ROS topic")
    if not args.arm_pick_target_frame:
        parser.error("--arm-pick-target-frame must not be empty")
    for name in ("arm_pick_forward_m", "arm_pick_lateral_m", "arm_pick_height_m"):
        if not math.isfinite(getattr(args, name)):
            parser.error(f"--{name.replace('_', '-')} must be finite")
    if args.arm_pick_lateral_m <= 0.0:
        parser.error("--arm-pick-lateral-m must be positive")
    if args.commissioning_skip_arm_pick and args.resume_lying_arm_pick is not None:
        parser.error("commissioning skip cannot be combined with resume-arm-pick")
    if args.commissioning_fallback_after_pick and (
        args.commissioning_skip_arm_pick or not args.auto_arm_pick
    ):
        parser.error("commissioning fallback requires a real automatic pick attempt")
    if args.base_only_fixed_arm and (not args.commissioning_skip_arm_pick
                                    or args.commissioning_fallback_after_pick
                                    or args.resume_lying_arm_pick is not None):
        parser.error("fixed-arm base-only requires skip-arm-pick and forbids real pick/resume")
    if args.base_only_fixed_arm:
        args.auto_arm_pick = False
    if args.fixed_wrist_demo and not args.base_only_fixed_arm:
        parser.error("fixed-wrist demo requires explicit synthetic empty transport")
    if args.piper_pick_handoff_file and (args.resume_lying_arm_pick or args.auto_arm_pick
            or args.commissioning_skip_arm_pick or args.commissioning_fallback_after_pick
            or args.auto_piper_pick):
        parser.error("PiPER pickup handoff requires the normal pickup checkpoint without D1 auto-pick")
    if args.resume_stationary_piper_pick:
        target,side=args.resume_stationary_piper_pick
        if not args.piper_pick_handoff_file or target not in ("yellow_cube","bowl","zucchini") or side not in ("left","right"):
            parser.error("stationary PiPER resume requires a handoff file, supported object and left/right")
    if args.auto_piper_pick:
        if args.piper_pick_confirm != "ATTENDED_GO2_PIPER":
            parser.error("--auto-piper-pick requires --piper-pick-confirm ATTENDED_GO2_PIPER")
        if (args.auto_arm_pick or args.resume_lying_arm_pick or args.commissioning_skip_arm_pick
                or args.commissioning_fallback_after_pick or args.base_only_fixed_arm
                or args.fixed_wrist_demo or args.piper_pick_handoff_file
                or args.resume_stationary_piper_pick):
            parser.error("--auto-piper-pick cannot be combined with D1 auto-pick, base-only, or manual handoff modes")
    if not math.isfinite(args.lying_hold_seconds) or not 0 <= args.lying_hold_seconds <= 60:
        parser.error("lying hold must be finite and between 0 and 60 seconds")
    return args, ros_args


def compute_adaptive_final_forward_distance(
    configured_distance_m: float,
    target_body_x_m: float | None,
    min_turn_clearance_x_m: float | None,
) -> float:
    """Cap final forward advance so the base stays at least min_turn_clearance_x_m
    behind the target center before turning in place."""
    configured = max(0.0, float(configured_distance_m))
    if (
        min_turn_clearance_x_m is None
        or not math.isfinite(min_turn_clearance_x_m)
        or min_turn_clearance_x_m <= 0.0
    ):
        return configured
    if target_body_x_m is None or not math.isfinite(target_body_x_m):
        return configured
    needed = float(target_body_x_m) - float(min_turn_clearance_x_m)
    if needed <= 0.01:
        return 0.0
    return min(configured, needed)


class VisualFollowGateway(Node):
    ALLOWED_STATES = {
        "search",
        "align",
        "approach",
        "approach_rgb_only",
        "reacquire",
    }

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("go2_visual_follow_gateway")
        self.args = args
        self.publisher = self.create_publisher(Request, "/api/sport/request", 10)
        self.state_subscription = self.create_subscription(
            SportModeState,
            "/lf/sportmodestate",
            self._state_callback,
            10,
        )
        arm_qos = QoSProfile(depth=1)
        arm_qos.reliability = ReliabilityPolicy.RELIABLE
        arm_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.arm_status_subscription = self.create_subscription(
            ArmTaskStatus,
            "/arm/task_status",
            self._arm_status_callback,
            arm_qos,
        )
        self.arm_pick_client = (
            ActionClient(self, PickObject, args.arm_pick_action)
            if args.arm_pick_transport == "native"
            else None
        )
        self.arm_joint_subscription = self.create_subscription(
            JointState,
            args.arm_joint_topic,
            lambda message: self._arm_joint_callback(message, args.arm_joint_topic),
            qos_profile_sensor_data,
        )
        self.arm_legacy_joint_subscription = None
        if args.arm_legacy_joint_topic != args.arm_joint_topic:
            self.arm_legacy_joint_subscription = self.create_subscription(
                JointState,
                args.arm_legacy_joint_topic,
                lambda message: self._arm_joint_callback(
                    message, args.arm_legacy_joint_topic
                ),
                qos_profile_sensor_data,
            )
        self.lidar_subscription = self.create_subscription(
            PointCloud2,
            args.lidar_topic,
            self._lidar_callback,
            qos_profile_sensor_data,
        )
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.socket.bind((args.bind_host, args.port))
        self.timer = self.create_timer(0.05, self._tick)
        self.last_packet_time: float | None = None
        self.last_sequence = -1
        self.motion_started_time: float | None = None
        self.latched_reason: str | None = None
        self.last_report_time = 0.0
        self.latest_position: tuple[float, float] | None = None
        self.latest_position_z: float | None = None
        self.latest_yaw: float | None = None
        self.latest_horizontal_speed: float | None = None
        self.latest_heading_rate: float | None = None
        self.motion_start_position: tuple[float, float] | None = None
        self.holding = False
        self.last_hold_stop_time = 0.0
        self.centered_since: float | None = None
        self.confirming_target_id: int | None = None
        self.confirming_target_class: str | None = None
        self.locked_target_class: str | None = None
        self.final_forward_start_position: tuple[float, float] | None = None
        self.final_forward_start_yaw: float | None = None
        self.final_forward_progress_m = 0.0
        self.final_forward_target_distance_m = self.args.post_center_forward_distance
        self.post_turn_lateral_start_position: tuple[float, float] | None = None
        self.post_turn_lateral_start_yaw: float | None = None
        self.post_turn_lateral_progress_m = 0.0
        self.post_turn_lateral_forward_error_m = 0.0
        self.post_turn_lateral_yaw_error_rad = 0.0
        self.post_turn_lateral_command = (0.0, 0.0, 0.0)
        self.post_turn_lateral_last_log = 0.0
        self.post_turn_lateral_completion_guard = None
        self.post_turn_lateral_policy = None
        self.post_lateral_forward_start_position: tuple[float, float] | None = None
        self.post_lateral_forward_start_yaw: float | None = None
        self.post_lateral_forward_progress_m = 0.0
        self.post_lateral_forward_cross_track_m = 0.0
        self.post_lateral_forward_yaw_error_rad = 0.0
        self.post_lateral_forward_command = (0.0, 0.0, 0.0)
        self.post_lateral_forward_last_log = 0.0
        self.task_phase = "follow"
        self.task_phase_started = 0.0
        self.side_turn_start_position: tuple[float, float] | None = None
        self.side_turn_start_yaw: float | None = None
        self.side_turn_progress_rad = 0.0
        self.side_turn_last_log = 0.0
        self.side_turn_sign = 0.0
        self.target_side_after_turn: str | None = None
        self.latest_visible_clearance: tuple[float | None, float | None] = (None, None)
        self.latest_clearance_time: float | None = None
        self.latest_left_clearance_time: float | None = None
        self.latest_right_clearance_time: float | None = None
        self.stage_settle_since: float | None = None
        self.final_forward_last_log = 0.0
        self.last_standup_resend_time = 0.0
        self.last_balance_resend_time = 0.0
        self.latest_arm_state: int | None = None
        self.latest_arm_payload: int | None = None
        self.latest_arm_status_time: float | None = None
        self.latest_arm_pose: int | None = None
        self.latest_arm_joints: tuple[float, ...] | None = None
        self.latest_arm_joint_time: float | None = None
        self.latest_arm_joint_source: str | None = None
        self.latest_lidar_points_odom = None
        self.latest_lidar_time: float | None = None
        self.latest_lidar_frame: str | None = None
        self.latest_state_time = None
        self.latest_lidar_stamp = None
        self.latest_lidar_receive_pose = None
        self.arm_pick_seen = False
        self.arm_pick_started_time: float | None = None
        self.arm_pick_goal_requested = False
        self.arm_pick_goal_handle = None
        self.arm_pick_result_received = False
        self.arm_pick_action_succeeded = False
        self.arm_pick_failed_fallback_pending = False
        self.synthetic_no_payload_transport = False
        self.arm_pick_feedback_state: str | None = None
        self.arm_pick_target_y: float | None = None
        self.arm_pick_target_source: str | None = None
        self.latest_visual_target_odom: tuple[float, float, float] | None = None
        self.latest_visual_target_time: float | None = None
        self.locked_visual_target_odom: tuple[float, float, float] | None = None
        self.arm_pick_worker: subprocess.Popen | None = None
        self.fixed_wrist_worker: subprocess.Popen | None = None
        self.piper_pick_worker: subprocess.Popen | None = None
        self.piper_pick_started_mono: float | None = None
        self.piper_pick_started_wall_s: float | None = None
        self.piper_pick_lying_steady_since: float | None = None
        self.piper_pick_result_file: Path | None = None
        self.piper_pick_handoff_file: Path | None = None
        self.piper_pick_log_handle = None
        self.piper_pick_verified = False
        self.latest_forward_velocity: float | None = None
        self.latest_sport_gait: int | None = None
        self.latest_abs_gyro_yz: tuple[float, float] = (0.0, 0.0)
        self._piper_stop_phase_key: str | None = None
        self._piper_stop_stage: str = "idle"
        self._piper_stop_stage_at: float = 0.0
        self._piper_stop_last_bal_at: float = 0.0
        self.reset_epoch = 0
        if args.resume_lying_arm_pick is not None:
            if not args.auto_arm_pick:
                raise ValueError("--resume-lying-arm-pick requires --auto-arm-pick")
            self.task_phase = "waiting_arm_pick"
            self.task_phase_started = time.monotonic()
            self.target_side_after_turn = args.resume_lying_arm_pick
        if args.resume_stationary_piper_pick:
            self.locked_target_class,self.target_side_after_turn=args.resume_stationary_piper_pick
            self.task_phase="waiting_arm_pick"
            self.task_phase_started=time.monotonic()
        self.get_logger().warn(
            "LIVE direct-Sport gateway armed on %s:%d; mode=%s, vx<=%.2f m/s, "
            "|wz|<=%.2f rad/s, "
            "timeout=%.2f s, session<=%.1f s"
            % (
                args.bind_host,
                args.port,
                args.motion_mode,
                args.max_forward,
                args.max_yaw_rate,
                args.packet_timeout,
                args.max_motion_time,
            )
        )
        if args.auto_arm_pick:
            self.get_logger().warn(
                "AUTOMATIC D1 PICK ENABLED: one GRASP_AND_CARRY goal will be sent "
                "after Go2 is lying and the arm reports READY_STOWED/PAYLOAD_EMPTY"
            )
        if args.auto_piper_pick:
            self.get_logger().warn(
                "AUTOMATIC PIPER-L PICK ENABLED: transport=%s; will dispatch "
                "verified carry-held PiPER-L grasp after Go2 settles in lying mode 7, "
                "and stand up ONLY after PICK_LIFT_CARRY_HELD is verified"
                % args.piper_transport
            )
        if args.commissioning_skip_arm_pick:
            self.get_logger().warn(
                "COMMISSIONING NO-PAYLOAD MODE: D1 pick will not be sent; "
                "payload transport state is synthetic and must not trigger release"
            )
        if args.fixed_wrist_demo:
            self.get_logger().warn(
                "FIXED WRIST EMPTY DEMO ENABLED: Joint5 held fixed; side gesture "
                "must return folded before Go2 stands; no gripper action"
            )
        if args.commissioning_fallback_after_pick:
            self.get_logger().warn(
                "COMMISSIONING PICK FALLBACK ARMED: one real D1 pick will be attempted; "
                "failed pick may continue only after verified empty STOWED recovery"
            )
        if args.resume_lying_arm_pick is not None:
            self.get_logger().warn(
                "RESUMING FROM OPERATOR-VERIFIED LYING HANDOFF: D1 target side=%s; "
                "live READY_STOWED and physical joint checks remain mandatory"
                % args.resume_lying_arm_pick
            )

    @staticmethod
    def _clip(value: float, limit: float) -> float:
        if not math.isfinite(value) or limit <= 0.0:
            return 0.0
        return max(-limit, min(limit, value))

    def _state_callback(self, state: SportModeState) -> None:
        self.latest_position = (float(state.position[0]), float(state.position[1]))
        self.latest_position_z = float(state.position[2])
        self.latest_yaw = yaw_from_unitree_quaternion(state.imu_state.quaternion)
        self.latest_forward_velocity = float(state.velocity[0])
        self.latest_horizontal_speed = math.hypot(*state.velocity[:2])
        self.latest_sport_mode = getattr(state, "mode", None)
        self.latest_sport_gait = int(getattr(state, "gait_type", 0))
        self.latest_sport_error = getattr(state, "error_code", None)
        roll, pitch = state.imu_state.rpy[:2]
        gy, gz = state.imu_state.gyroscope[1:3]
        self.latest_abs_gyro_yz = (abs(float(gy)), abs(float(gz)))
        self.latest_heading_rate = ((math.sin(roll)*gy + math.cos(roll)*gz)/math.cos(pitch)
                                    if abs(math.cos(pitch)) > .1 else math.nan)
        self.latest_state_time = time.monotonic()

    def _lidar_callback(self, cloud: PointCloud2) -> None:
        try:
            points = point_cloud2.read_points_numpy(
                cloud, field_names=("x", "y", "z"), skip_nans=True
            )
        except (AssertionError, KeyError, TypeError, ValueError):
            return
        # Downsampling bounds callback cost while retaining dense obstacle surfaces.
        self.latest_lidar_points_odom = points[::4].copy()
        self.latest_lidar_time = time.monotonic()
        self.latest_lidar_frame = str(cloud.header.frame_id)
        self.latest_lidar_stamp = (int(cloud.header.stamp.sec), int(cloud.header.stamp.nanosec))
        self.latest_lidar_receive_pose = (
            None if self.latest_position is None or self.latest_yaw is None else
            (*self.latest_position, self.latest_position_z, self.latest_yaw)
        )

    def _record_turn_lidar_fault(self, clearance, remaining_degrees):
        try:
            if self.latest_lidar_points_odom is None or self.latest_position is None:
                return
            now = time.monotonic()
            path = write_lidar_record(
                self.latest_lidar_points_odom,
                body_pose=(*self.latest_position, self.latest_position_z, self.latest_yaw),
                cloud_pose=self.latest_lidar_receive_pose,
                metadata={"reason": "lidar_obstacle_entered_turn_sweep",
                          "frame_id": self.latest_lidar_frame,
                          "cloud_stamp": self.latest_lidar_stamp,
                          "cloud_age_s": None if self.latest_lidar_time is None else now-self.latest_lidar_time,
                          "state_age_s": None if self.latest_state_time is None else now-self.latest_state_time,
                          "clearance_m": clearance, "turn_sign": self.side_turn_sign,
                          "remaining_degrees": remaining_degrees,
                          "half_length_m": self.args.go2_footprint_half_length,
                          "half_width_m": self.args.go2_footprint_half_width})
            self.get_logger().error(f"TURN LIDAR EVIDENCE: {path}")
        except Exception as error:
            self.get_logger().error(f"Lidar evidence save failed (STOP remains latched): {error}")

    def _lidar_sweep_clearance(self, turn_sign: float, turn_degrees: float) -> float | None:
        # Temporary real-robot bring-up mode:
        # bypass LiDAR swept-footprint clearance while preserving all other
        # turn state-machine checks. Enabled only via environment variable.
        if __import__("os").environ.get("BRINGUP_IGNORE_TURN_LIDAR") == "1":
            return float("inf")
        if (
            self.latest_lidar_points_odom is None
            or self.latest_position is None
            or self.latest_position_z is None
            or self.latest_yaw is None
            or self.latest_lidar_frame != "odom"
        ):
            return None
        points_body = odom_points_to_body(
            self.latest_lidar_points_odom,
            robot_x_m=self.latest_position[0],
            robot_y_m=self.latest_position[1],
            robot_z_m=self.latest_position_z,
            robot_yaw_rad=self.latest_yaw,
        )
        return swept_footprint_clearance(
            points_body,
            turn_sign=turn_sign,
            turn_degrees=turn_degrees,
            half_length_m=self.args.go2_footprint_half_length,
            half_width_m=self.args.go2_footprint_half_width,
        )

    def _lidar_forward_clearance(self, forward_distance_m: float) -> float | None:
        if (
            self.latest_lidar_points_odom is None
            or self.latest_position is None
            or self.latest_position_z is None
            or self.latest_yaw is None
            or self.latest_lidar_frame != "odom"
        ):
            return None
        points_body = odom_points_to_body(
            self.latest_lidar_points_odom,
            robot_x_m=self.latest_position[0],
            robot_y_m=self.latest_position[1],
            robot_z_m=self.latest_position_z,
            robot_yaw_rad=self.latest_yaw,
        )
        return translated_footprint_clearance(
            points_body,
            forward_distance_m=forward_distance_m,
            half_length_m=self.args.go2_footprint_half_length,
            half_width_m=self.args.go2_footprint_half_width,
        )

    def _arm_status_callback(self, status: ArmTaskStatus) -> None:
        self.latest_arm_state = int(status.state)
        self.latest_arm_payload = int(status.payload_state)
        self.latest_arm_pose = int(status.canonical_pose)
        self.latest_arm_status_time = time.monotonic()
        if self.task_phase == "waiting_arm_pick" and status.state == status.PICKING:
            if not self.arm_pick_seen:
                self.get_logger().warn("Arm PICKING observed; Go2 remains lying")
                self.arm_pick_started_time = self.latest_arm_status_time
            self.arm_pick_seen = True
        if (
            self.task_phase == "waiting_arm_pick"
            and status.state == status.READY_CARRY
            and status.payload_state == status.PAYLOAD_HELD
        ):
            # PICKING can be shorter than a cross-machine DDS discovery/update
            # interval.  READY_CARRY + HELD is itself definitive evidence that
            # this handoff completed, so do not require observing the transient
            # intermediate state.
            if not self.arm_pick_seen:
                self.get_logger().warn(
                    "Arm READY_CARRY/PAYLOAD_HELD observed; treating pick as started"
                )
                self.arm_pick_started_time = self.latest_arm_status_time
            self.arm_pick_seen = True
        if self.task_phase == "waiting_arm_pick" and status.state == status.FAULTED:
            self._latch_stop("arm_faulted_while_go2_lying")

    def _arm_joint_callback(self, message: JointState, source_topic: str) -> None:
        positions = []
        for index in range(6):
            name = f"Joint{index}"
            try:
                offset = message.name.index(name)
                value = float(message.position[offset])
            except (ValueError, IndexError, TypeError):
                return
            if not math.isfinite(value):
                return
            positions.append(value)
        now = time.monotonic()
        if (
            source_topic == self.args.arm_legacy_joint_topic
            and self.latest_arm_joint_source == self.args.arm_joint_topic
            and self.latest_arm_joint_time is not None
            and now - self.latest_arm_joint_time
            <= self.args.arm_joint_feedback_timeout
        ):
            # Prefer the isolated D1 stream whenever it is healthy.  The legacy
            # subscription is only a startup-compatibility fallback.
            return
        previous_source = self.latest_arm_joint_source
        self.latest_arm_joints = tuple(positions)
        self.latest_arm_joint_time = now
        self.latest_arm_joint_source = source_topic
        if previous_source != source_topic:
            if source_topic == self.args.arm_joint_topic:
                self.get_logger().info(
                    f"D1 physical joint feedback acquired from {source_topic}"
                )
            else:
                self.get_logger().warn(
                    "D1 physical joint feedback acquired from legacy topic %s; "
                    "the exact Joint0..Joint5 filter is active, but restart the "
                    "D1 stack after deployment before a real grasp" % source_topic
                )

    def _physical_stowed_error(self, now: float) -> str | None:
        if self.latest_arm_joints is None or self.latest_arm_joint_time is None:
            return "arm_joint_feedback_unavailable"
        age = now - self.latest_arm_joint_time
        if age > self.args.arm_joint_feedback_timeout:
            return f"arm_joint_feedback_stale:{age:.2f}s"
        try:
            maximum_delta = stowed_maximum_delta(self.latest_arm_joints)
        except ValueError:
            return "arm_joint_feedback_invalid"
        if maximum_delta > self.args.arm_stowed_tolerance_rad:
            return f"arm_not_physically_stowed:max_delta={maximum_delta:.4f}rad"
        return None

    def _arm_pick_feedback_callback(self, feedback_message) -> None:
        state = str(feedback_message.feedback.current_state)
        if state == self.arm_pick_feedback_state:
            return
        self.arm_pick_feedback_state = state
        self.get_logger().warn(f"Automatic D1 pick phase: {state}")

    def _arm_pick_goal_response_callback(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as error:  # ROS future transports exceptions here.
            self.get_logger().error(f"Automatic D1 pick dispatch failed: {error}")
            self._latch_stop("automatic_arm_pick_dispatch_failed")
            return
        if goal_handle is None or not goal_handle.accepted:
            self._latch_stop("automatic_arm_pick_goal_rejected")
            return
        self.arm_pick_goal_handle = goal_handle
        self.get_logger().warn("Automatic D1 full-pick goal accepted")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._arm_pick_result_callback)

    def _arm_pick_result_callback(self, future) -> None:
        self.arm_pick_result_received = True
        try:
            wrapped = future.result()
            result = wrapped.result
        except Exception as error:  # ROS future transports exceptions here.
            self.get_logger().error(f"Automatic D1 pick result unavailable: {error}")
            self._latch_stop("automatic_arm_pick_result_unavailable")
            return
        error = pick_result_error(
            action_status=int(wrapped.status),
            action_succeeded_status=GoalStatus.STATUS_SUCCEEDED,
            success=bool(result.success),
            final_task_state=int(result.final_task_state),
            ready_carry_state=ArmTaskStatus.READY_CARRY,
            payload_state=int(result.payload_state),
            payload_held_state=ArmTaskStatus.PAYLOAD_HELD,
        )
        if error is not None:
            self.get_logger().error(
                "Automatic D1 pick failed: %s; state=%s category=%s detail=%s"
                % (
                    error,
                    result.failed_state,
                    result.failure_category,
                    result.detail,
                )
            )
            if self.args.commissioning_fallback_after_pick and self.arm_pick_goal_requested:
                self.arm_pick_failed_fallback_pending = True
                self.get_logger().warn(
                    "Commissioning real pick failed; waiting for live empty STOWED "
                    "and physical joint verification before standing Go2"
                )
            else:
                self._latch_stop(f"automatic_arm_pick_failed:{error}")
            return
        self.arm_pick_action_succeeded = True
        self.get_logger().warn(
            "Automatic D1 pick succeeded; payload remains held in CARRY"
        )

    def _start_fastrtps_pick_worker(
        self, x: float, y: float, z: float, expected_class: str
    ) -> None:
        worker = Path(__file__).with_name("d1_pick_action_worker.py")
        environment = os.environ.copy()
        environment["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        environment["ROS_LOCALHOST_ONLY"] = "0"
        environment.pop("CYCLONEDDS_URI", None)
        command = [
            sys.executable,
            str(worker),
            "--action",
            self.args.arm_pick_action,
            "--frame",
            self.args.arm_pick_target_frame,
            "--x",
            repr(x),
            "--y",
            repr(y),
            "--z",
            repr(z),
            "--expected-class",
            expected_class,
            "--server-timeout",
            repr(self.args.arm_pick_start_timeout),
            "--result-timeout",
            repr(self.args.arm_pick_finish_timeout),
        ]
        try:
            self.arm_pick_worker = subprocess.Popen(
                command,
                env=environment,
                start_new_session=True,
            )
        except OSError as error:
            self.get_logger().error(f"Could not start FastDDS D1 worker: {error}")
            self._latch_stop("automatic_arm_pick_worker_start_failed")

    def _poll_fastrtps_pick_worker(self) -> None:
        if self.arm_pick_worker is None or self.arm_pick_result_received:
            return
        return_code = self.arm_pick_worker.poll()
        if return_code is None:
            return
        self.arm_pick_result_received = True
        if return_code != 0:
            if self.args.commissioning_fallback_after_pick and self.arm_pick_goal_requested:
                self.arm_pick_failed_fallback_pending = True
                self.get_logger().warn(
                    "Commissioning real pick worker failed; waiting for live "
                    "empty STOWED and physical joint verification before standing Go2"
                )
            else:
                self._latch_stop(
                    f"automatic_arm_pick_worker_failed:exit_code={return_code}"
                )
            return
        self.arm_pick_action_succeeded = True
        self.get_logger().warn(
            "FastDDS D1 worker confirmed full-pick success"
        )

    def _request_automatic_arm_pick(self, now: float) -> None:
        if not self.args.auto_arm_pick or self.arm_pick_goal_requested:
            return
        if self.locked_target_class not in ("yellow_cube", "zucchini", "bowl"):
            self._latch_stop("automatic_arm_pick_target_class_unknown")
            return
        if self.target_side_after_turn not in ("left", "right"):
            self._latch_stop("automatic_arm_pick_target_side_unknown")
            return
        if (
            self.latest_arm_state != ArmTaskStatus.READY_STOWED
            or self.latest_arm_payload != ArmTaskStatus.PAYLOAD_EMPTY
        ):
            if self.latest_arm_state is None or self.latest_arm_payload is None:
                if now - self.task_phase_started > self.args.arm_pick_start_timeout:
                    self._latch_stop("automatic_arm_pick_status_unavailable")
                return
            self._latch_stop(
                "automatic_arm_pick_precondition_failed:state=%s,payload=%s"
                % (self.latest_arm_state, self.latest_arm_payload)
            )
            return
        stowed_error = self._physical_stowed_error(now)
        if stowed_error is not None:
            if stowed_error.startswith(("arm_joint_feedback_unavailable", "arm_joint_feedback_stale")):
                if now - self.task_phase_started <= self.args.arm_pick_start_timeout:
                    return
            self._latch_stop(f"automatic_arm_pick_{stowed_error}")
            return
        if (
            self.args.arm_pick_transport == "native"
            and not self.arm_pick_client.server_is_ready()
        ):
            if now - self.task_phase_started > self.args.arm_pick_start_timeout:
                self._latch_stop("automatic_arm_pick_action_server_timeout")
            return
        try:
            fallback = arm_pick_seed(
                self.target_side_after_turn,
                forward_m=self.args.arm_pick_forward_m,
                lateral_m=self.args.arm_pick_lateral_m,
                height_m=self.args.arm_pick_height_m,
            )
            seed = fallback
            seed_source = "fixed_fallback:no_locked_front_rgbd_target"
            target_body = None
            if (
                self.locked_visual_target_odom is not None
                and self.latest_position is not None
                and self.latest_yaw is not None
            ):
                target_body = odom_point_to_body(
                    self.locked_visual_target_odom,
                    robot_x_m=self.latest_position[0],
                    robot_y_m=self.latest_position[1],
                    robot_yaw_rad=self.latest_yaw,
                )
                seed, seed_source = dynamic_lateral_pick_seed(
                    self.target_side_after_turn,
                    target_body,
                    fallback_forward_m=self.args.arm_pick_forward_m,
                    fallback_lateral_m=self.args.arm_pick_lateral_m,
                    height_m=self.args.arm_pick_height_m,
                )
                self.get_logger().warn(
                    "Front RGB-D target after staging: body=(%.3f, %+.3f, %.3f)m; "
                    "D1 seed decision=%s"
                    % (target_body[0], target_body[1], target_body[2], seed_source)
                )
            x, y, z = seed
        except ValueError as error:
            self.get_logger().error(f"Automatic D1 pick seed is invalid: {error}")
            self._latch_stop("automatic_arm_pick_seed_invalid")
            return
        goal = PickObject.Goal()
        goal.target.header.frame_id = self.args.arm_pick_target_frame
        goal.target.point.x = x
        goal.target.point.y = y
        goal.target.point.z = z
        goal.stop_after = PickObject.Goal.GRASP_AND_CARRY
        goal.expected_class = self.locked_target_class
        self.arm_pick_goal_requested = True
        self.arm_pick_target_y = y
        self.arm_pick_target_source = seed_source
        self.get_logger().warn(
            "Automatically sending D1 full-pick goal: frame=%s target=(%.2f, %+.2f, %.2f) "
            "side=%s class=%s seed_source=%s stop_after=GRASP_AND_CARRY"
            % (
                self.args.arm_pick_target_frame,
                x,
                y,
                z,
                self.target_side_after_turn,
                self.locked_target_class,
                seed_source,
            )
        )
        if self.args.arm_pick_transport == "subprocess-fastrtps":
            self._start_fastrtps_pick_worker(x, y, z, self.locked_target_class)
            return
        future = self.arm_pick_client.send_goal_async(
            goal, feedback_callback=self._arm_pick_feedback_callback
        )
        future.add_done_callback(self._arm_pick_goal_response_callback)

    def _is_piper_rig(self) -> bool:
        return bool(
            getattr(self.args, "auto_piper_pick", False)
            or getattr(self.args, "piper_pick_handoff_file", None)
        )

    def _publish_raw_stop(self) -> None:
        request = Request()
        request.header.identity.api_id = STOPMOVE_API_ID
        request.parameter = "{}"
        self.publisher.publish(request)

    def _publish_move(
        self, x: float = 0.0, y: float = 0.0, wz: float = 0.0
    ) -> None:
        self._piper_stop_phase_key = None
        self._piper_stop_stage = "idle"
        cmd_x, cmd_y, cmd_wz = float(x), float(y), float(wz)
        now = time.monotonic()
        fresh_state = (
            self.latest_state_time is not None
            and (now - self.latest_state_time) <= 0.6
        )
        if self._is_piper_rig() and fresh_state:
            mvx = self.latest_forward_velocity
            # 1) 纯原地转向（视觉 search/align/reacquire 或 90° 侧转）：叠加防前溜阻尼并抬出踏步死区
            if abs(cmd_x) <= 1e-4 and abs(cmd_y) <= 1e-4 and abs(cmd_wz) > 1e-4:
                if mvx is not None and math.isfinite(mvx):
                    cmd_x = compute_anti_creep_reverse_trim(mvx, 0.0)
                if self.task_phase == "follow" and abs(cmd_wz) < 0.14:
                    cmd_wz = math.copysign(0.14, cmd_wz)
            # 2) 前向靠近地面物体或终段前移：50Hz 闭环压制背臂前倾零偏超速
            elif cmd_x > 1e-4 and abs(cmd_y) <= 0.035:
                cmd_x = clamp_piper_walk_speed(
                    cmd_x, mvx, self.latest_sport_mode
                )

        request = Request()
        request.header.identity.api_id = MOVE_API_ID
        request.parameter = json.dumps(
            {"x": float(cmd_x), "y": float(cmd_y), "z": float(cmd_wz)},
            separators=(",", ":"),
        )
        self.publisher.publish(request)

    def _publish_stop(self) -> None:
        settle_phases = (
            "wait_final_forward_settle",
            "wait_turn_clearance",
            "wait_post_turn_settle",
            "wait_pre_lie_settle",
        )
        now = time.monotonic()
        fresh_state = (
            self.latest_state_time is not None
            and (now - self.latest_state_time) <= 0.6
        )
        if (
            self.latched_reason is None
            and self._is_piper_rig()
            and self.task_phase in settle_phases
            and fresh_state
            and self.latest_sport_mode not in (None, 5, 7)
        ):
            if self._piper_stop_phase_key != self.task_phase:
                self._piper_stop_phase_key = self.task_phase
                spd = self.latest_horizontal_speed or 0.0
                if self.latest_sport_mode == 3 or spd > 0.030:
                    self._piper_stop_stage = "touchdown"
                    self._piper_stop_stage_at = now
                else:
                    self._piper_stop_stage = "done"

            elapsed = now - self._piper_stop_stage_at
            spd = self.latest_horizontal_speed or 0.0
            gy, gz = self.latest_abs_gyro_yz
            if self._piper_stop_stage == "touchdown":
                self._publish_raw_stop()
                if spd <= 0.065 or elapsed >= 0.18:
                    if (self.latest_sport_error or 0) == 0:
                        self._piper_stop_stage = "joint_lock"
                        self._piper_stop_stage_at = now
                        self._publish_posture(STANDUP_API_ID)
                    else:
                        self._piper_stop_stage = "balance_stand"
                        self._piper_stop_stage_at = now
                return
            if self._piper_stop_stage == "joint_lock":
                if elapsed < 0.06 and self.latest_sport_mode != 6:
                    self._publish_posture(STANDUP_API_ID)
                if (elapsed >= 0.22 and spd <= 0.020 and gy <= 0.08 and gz <= 0.08) or elapsed >= 0.45:
                    self._piper_stop_stage = "balance_stand"
                    self._piper_stop_stage_at = now
                    self._piper_stop_last_bal_at = now
                    self._publish_posture(BALANCESTAND_API_ID)
                return
            if self._piper_stop_stage == "balance_stand":
                if self.latest_sport_mode != 1 and (now - self._piper_stop_last_bal_at) >= 0.16:
                    self._publish_posture(BALANCESTAND_API_ID)
                    self._piper_stop_last_bal_at = now
                else:
                    self._publish_raw_stop()
                if (
                    self.latest_sport_mode == 1
                    and (self.latest_sport_gait or 0) == 0
                    and spd <= 0.030
                ) or elapsed >= 1.0:
                    if self.latest_sport_mode == 6:
                        self._publish_posture(BALANCESTAND_API_ID)
                    self._publish_raw_stop()
                    self._piper_stop_stage = "done"
                return

        self._publish_raw_stop()

    def _publish_posture(self, api_id: int) -> None:
        request = Request()
        request.header.identity.api_id = int(api_id)
        request.parameter = "{}"
        self.publisher.publish(request)

    def _latch_stop(self, reason: str) -> None:
        if self.latched_reason is None:
            self.latched_reason = reason
            self.get_logger().error(f"Visual follow STOP latched: {reason}")
            self._expire_piper_handoff()
        for _ in range(3):
            self._publish_stop()

    def _expire_piper_handoff(self) -> None:
        if hasattr(self,"last_piper_handoff_time"):
            try:
                self.args.piper_pick_handoff_file.unlink(missing_ok=True)
            except OSError as error:
                self.get_logger().warn(f"PiPER handoff removal failed; the checkpoint expires: {error}")

    def _receive_latest(self):
        latest = None
        while True:
            try:
                data, peer = self.socket.recvfrom(8192)
            except BlockingIOError:
                return latest
            if peer[0] not in ("127.0.0.1", "::1"):
                continue
            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._latch_stop("invalid_udp_packet")
                continue
            latest = (payload, peer)

    def _tick(self) -> None:
        now = time.monotonic()
        received = self._receive_latest()
        if received is not None:
            payload, peer = received
            sequence = int(payload.get("sequence", -1))
            if sequence > self.last_sequence:
                self.last_sequence = sequence
                self.last_packet_time = now
                if (
                    not payload.get("stop_requested", False)
                    and payload.get("active_target_id") is not None
                    and self.publisher.get_subscription_count() < 1
                ):
                    self._latch_stop("unitree_sport_subscriber_unavailable")
                else:
                    self._handle_packet(payload, now)
            self._send_ack(peer, sequence)

        if self.latched_reason is not None:
            return
        self._advance_task(now)
        if self.latched_reason is not None:
            return
        ignore_visual_packet_timeout = (
            getattr(self.args, "auto_piper_pick", False)
            and self.task_phase
            in ("lying_down", "waiting_arm_pick", "standing", "balance_standing", "payload_transport_ready")
        )
        if self.last_packet_time is not None and not ignore_visual_packet_timeout:
            age = now - self.last_packet_time
            if age > self.args.packet_timeout:
                self._latch_stop(f"command_packet_timeout:{age:.2f}s")
                return
        if self.motion_started_time is not None and self.args.max_motion_time > 0.0:
            elapsed = now - self.motion_started_time
            if elapsed > self.args.max_motion_time:
                self._latch_stop(f"maximum_motion_time:{elapsed:.1f}s")
                return
        if (
            self.args.motion_mode == "rotate-only"
            and self.motion_start_position is not None
            and self.latest_position is not None
        ):
            drift = math.hypot(
                self.latest_position[0] - self.motion_start_position[0],
                self.latest_position[1] - self.motion_start_position[1],
            )
            if drift > self.args.max_translation_drift:
                self._latch_stop(f"translation_drift:{drift:.2f}m")

    def _send_ack(self, peer, sequence: int) -> None:
        payload = {
            "version": 1,
            "gateway": "ok",
            "sequence": sequence,
            "sport_subscribers": self.publisher.get_subscription_count(),
            "latched_reason": self.latched_reason,
            "task_phase": self.task_phase,
            "arm_handoff_ready": self.task_phase == "waiting_arm_pick",
            "automatic_arm_pick_enabled": self.args.auto_arm_pick,
            "arm_pick_goal_requested": self.arm_pick_goal_requested,
            "arm_pick_action_succeeded": self.arm_pick_action_succeeded,
            "arm_pick_target_y": self.arm_pick_target_y,
            "arm_pick_target_source": self.arm_pick_target_source,
            "arm_joint_feedback_age_s": (
                None
                if self.latest_arm_joint_time is None
                else max(0.0, time.monotonic() - self.latest_arm_joint_time)
            ),
            "arm_joint_feedback_source": self.latest_arm_joint_source,
            "payload_transport_ready": self.task_phase == "payload_transport_ready",
            "target_side_after_turn": self.target_side_after_turn,
            "side_turn_progress_degrees": math.degrees(self.side_turn_progress_rad),
            "final_forward_progress_m": self.final_forward_progress_m,
            "post_turn_lateral_progress_m": self.post_turn_lateral_progress_m,
            "post_turn_lateral_forward_error_m": self.post_turn_lateral_forward_error_m,
            "post_turn_lateral_yaw_error_degrees": math.degrees(self.post_turn_lateral_yaw_error_rad),
            "post_turn_lateral_command": self.post_turn_lateral_command,
            "post_lateral_forward_progress_m": self.post_lateral_forward_progress_m,
            "post_lateral_forward_cross_track_m": self.post_lateral_forward_cross_track_m,
            "post_lateral_forward_yaw_error_degrees": math.degrees(self.post_lateral_forward_yaw_error_rad),
            "post_lateral_forward_command": self.post_lateral_forward_command,
            "lidar_frame": self.latest_lidar_frame,
            "reset_epoch": self.reset_epoch,
        }
        self.socket.sendto(
            json.dumps(payload, separators=(",", ":")).encode("utf-8"), peer
        )

    def _handle_packet(self, payload: dict, now: float) -> None:
        if self.latched_reason is not None:
            return
        if payload.get("stop_requested", False):
            stop_reason = str(payload.get("stop_reason") or "upstream_stop")
            operator_abort = (
                "operator_quit" in stop_reason or "keyboard_interrupt" in stop_reason
            )
            if (
                not operator_abort
                and getattr(self.args, "auto_piper_pick", False)
                and self.task_phase
                in (
                    "lying_down",
                    "waiting_arm_pick",
                    "standing",
                    "balance_standing",
                    "payload_transport_ready",
                )
            ):
                self.get_logger().warn(
                    "Ignoring non-operator front-camera stop (%s) during phase %s"
                    % (stop_reason, self.task_phase)
                )
                return
            self._latch_stop(stop_reason)
            return
        clearance = payload.get("visible_turn_clearance")
        if isinstance(clearance, dict):
            raw_left = clearance.get("left_m")
            raw_right = clearance.get("right_m")
            try:
                left = float(raw_left) if raw_left is not None else None
            except (TypeError, ValueError):
                left = None
            try:
                right = float(raw_right) if raw_right is not None else None
            except (TypeError, ValueError):
                right = None
            left_ok = left is not None and math.isfinite(left) and left > 0.0
            right_ok = right is not None and math.isfinite(right) and right > 0.0
            if left_ok or right_ok:
                self.latest_visible_clearance = (
                    left if left_ok else 0.0,
                    right if right_ok else 0.0,
                )
                self.latest_clearance_time = now
                if left_ok:
                    self.latest_left_clearance_time = now
                if right_ok:
                    self.latest_right_clearance_time = now
        visual_target = payload.get("active_target_position_body_m")
        if (
            isinstance(visual_target, (list, tuple))
            and self.latest_position is not None
            and self.latest_yaw is not None
        ):
            try:
                self.latest_visual_target_odom = body_point_to_odom(
                    visual_target,
                    robot_x_m=self.latest_position[0],
                    robot_y_m=self.latest_position[1],
                    robot_yaw_rad=self.latest_yaw,
                )
                self.latest_visual_target_time = now
            except (TypeError, ValueError):
                pass
        state = str(payload.get("navigation_state") or "")
        if state not in self.ALLOWED_STATES:
            self._latch_stop(f"invalid_navigation_state:{state or 'unknown'}")
            return
        if state != "search" and payload.get("active_target_id") is None:
            self._latch_stop(f"missing_target_for_state:{state}")
            return
        if self.task_phase != "follow":
            if self.publisher.get_subscription_count() < 1:
                self._latch_stop("unitree_sport_subscriber_unavailable_during_task")
                return
            return
        try:
            x = float(payload["forward_mps"])
            y = float(payload["lateral_mps"])
            wz = float(payload["yaw_rate_rps"])
        except (KeyError, TypeError, ValueError):
            self._latch_stop("invalid_velocity_fields")
            return
        if not all(math.isfinite(value) for value in (x, y, wz)):
            self._latch_stop("non_finite_velocity")
            return
        x = self._clip(x, self.args.max_forward)
        y = self._clip(y, self.args.max_lateral)
        wz = self._clip(wz, self.args.max_yaw_rate)
        if self.args.motion_mode == "rotate-only":
            x = 0.0
            y = 0.0
        elif self.args.motion_mode == "forward-only":
            y = 0.0
            wz = 0.0
        if state == "search":
            # Searching without a target may rotate, but must never translate.
            x = 0.0
            y = 0.0
        if state == "reacquire":
            x = 0.0
            y = 0.0
        if not any(abs(value) > 1.0e-3 for value in (x, y, wz)):
            if state == "approach" and payload.get("active_target_id") is not None:
                target_id = int(payload["active_target_id"])
                if (
                    self.centered_since is None
                    or self.confirming_target_id != target_id
                    or self.confirming_target_class != payload.get("active_target_class")
                ):
                    self.centered_since = now
                    self.confirming_target_id = target_id
                    self.confirming_target_class = payload.get("active_target_class")
                    self.center_confirm_frame = payload.get("camera_timestamp_ms", payload.get("frame_index"))
                    self.center_confirm_count = 1
                    self.get_logger().info(
                        ("Target %d centered; confirming %d distinct camera frames"
                         % (target_id, self.args.center_confirm_frames))
                        if self.args.center_confirm_frames else
                        "Target %d centered; confirming continuously for %.1f s"
                        % (target_id, self.args.center_confirm_time)
                    )
                else:
                    frame = payload.get("camera_timestamp_ms", payload.get("frame_index"))
                    if frame is not None and frame != getattr(self, "center_confirm_frame", None):
                        self.center_confirm_frame = frame
                        self.center_confirm_count = getattr(self, "center_confirm_count", 0) + 1
                    required_frames = getattr(self.args, "center_confirm_frames", 0)
                    confirmed = (getattr(self, "center_confirm_count", 0) >= required_frames
                                 if required_frames else now - self.centered_since >= self.args.center_confirm_time)
                    if confirmed:
                        self._begin_final_forward(now)
                        return
            else:
                if self.centered_since is not None:
                    self.get_logger().info("Center confirmation canceled")
                self.centered_since = None
                self.confirming_target_id = None
                self.confirming_target_class = None
            # A zero Sport MOVE can leave the quadruped stepping and drifting.
            # STOPMOVE here is a reversible near-target hold, not a latched
            # safety stop; a later non-zero MOVE resumes the same session.
            if not self.holding or now - self.last_hold_stop_time >= 1.0:
                for _ in range(3):
                    self._publish_stop()
                self.last_hold_stop_time = now
            self.holding = True
            return
        if self.centered_since is not None:
            self.get_logger().info("Center confirmation canceled")
        self.centered_since = None
        self.confirming_target_id = None
        self.confirming_target_class = None
        self.holding = False
        if self.motion_started_time is None and any(abs(v) > 1.0e-3 for v in (x, y, wz)):
            if self.latest_position is None:
                self._latch_stop("sport_state_unavailable")
                return
            self.motion_started_time = now
            self.motion_start_position = self.latest_position
        self._publish_move(x, y, wz)
        if now - self.last_report_time >= 1.0:
            self.last_report_time = now
            self.get_logger().info(
                "target=%s state=%s cmd=(%+.3f, %+.3f, %+.3f)"
                % (payload.get("active_target_class"), state, x, y, wz)
            )

    def _begin_final_forward(self, now: float) -> None:
        """Lock the staged target and advance a measured 0.20 m before turning."""

        if self.confirming_target_class not in ("yellow_cube", "zucchini", "bowl"):
            self._latch_stop("target_class_unverified_before_final_forward")
            return
        self.locked_target_class = self.confirming_target_class
        self.get_logger().warn("Pickup target class locked: %s" % self.locked_target_class)

        if self.latest_position is None or self.latest_yaw is None:
            self._latch_stop("sport_state_unavailable_for_final_forward")
            return

        skip_d1_arm_checks = bool(
            getattr(self.args, "base_only_fixed_arm", False)
            or getattr(self.args, "auto_piper_pick", False)
            or getattr(self.args, "piper_pick_handoff_file", None)
        )
        if not skip_d1_arm_checks and self.count_publishers("/arm/task_status") < 1:
            self._latch_stop("arm_task_status_publisher_unavailable_before_final_forward")
            return
        if not skip_d1_arm_checks and self.latest_arm_status_time is None:
            self._latch_stop("arm_task_status_not_received_before_final_forward")
            return
        if (
            not skip_d1_arm_checks and (self.latest_arm_state != ArmTaskStatus.READY_STOWED
            or self.latest_arm_payload != ArmTaskStatus.PAYLOAD_EMPTY
            )
        ):
            self._latch_stop(
                "arm_not_ready_stowed_empty_before_final_forward:state=%s,payload=%s"
                % (self.latest_arm_state, self.latest_arm_payload)
            )
            return
        stowed_error = None if skip_d1_arm_checks else self._physical_stowed_error(now)
        if stowed_error is not None:
            self._latch_stop(f"{stowed_error}_before_final_forward")
            return

        for _ in range(3):
            self._publish_stop()

        self.final_forward_start_position = self.latest_position
        self.final_forward_start_yaw = self.latest_yaw
        self.final_forward_progress_m = 0.0
        self.final_forward_last_log = 0.0
        if (
            self.latest_visual_target_odom is not None
            and self.latest_visual_target_time is not None
            and now - self.latest_visual_target_time <= 2.0
        ):
            self.locked_visual_target_odom = self.latest_visual_target_odom
            self.get_logger().warn(
                "Locked front RGB-D target in odom for dynamic D1 coarse handoff"
            )
        else:
            self.locked_visual_target_odom = None
            self.get_logger().warn(
                "Fresh front RGB-D target point unavailable at lock; D1 handoff "
                "will use the commissioned fixed fallback"
            )

        measured_body_x = None
        if self.locked_visual_target_odom is not None:
            dx_t = self.locked_visual_target_odom[0] - self.latest_position[0]
            dy_t = self.locked_visual_target_odom[1] - self.latest_position[1]
            measured_body_x = (
                math.cos(self.latest_yaw) * dx_t + math.sin(self.latest_yaw) * dy_t
            )
        self.final_forward_target_distance_m = compute_adaptive_final_forward_distance(
            self.args.post_center_forward_distance,
            measured_body_x,
            getattr(self.args, "post_center_min_turn_clearance_x", 0.38),
        )

        if getattr(self.args, "settle_between_stages", False):
            self.task_phase = "wait_final_forward_settle"
            self.task_phase_started = now
            self.stage_settle_since = None
        elif self.final_forward_target_distance_m <= 0.0:
            self.task_phase = "wait_turn_clearance"
            self.task_phase_started = now
            self.turn_clearance_settled_since = None
        else:
            self.task_phase = "final_forward"
            self.task_phase_started = now

        self.centered_since = None
        self.confirming_target_id = None
        self.holding = False

        self.get_logger().warn(
            "Target final-approach locked (body_x=%s m); adaptive forward %.3f m "
            "(max %.2f m, min turn clearance %.2f m) by Sport odometry at %.2f m/s"
            % (
                f"{measured_body_x:.3f}" if measured_body_x is not None else "n/a",
                self.final_forward_target_distance_m,
                self.args.post_center_forward_distance,
                getattr(self.args, "post_center_min_turn_clearance_x", 0.38),
                self.args.post_center_forward_speed,
            )
        )

    def _begin_post_center_task(self, now: float) -> None:
        if self.latest_position is None or self.latest_yaw is None:
            self._latch_stop("sport_state_unavailable_for_post_center_turn")
            return
        if (
            self.latest_clearance_time is None
            or now - self.latest_clearance_time > self.args.turn_clearance_max_age
        ):
            self._latch_stop("fresh_visible_turn_clearance_unavailable")
            return
        left_clearance, right_clearance = self.latest_visible_clearance
        assert left_clearance is not None and right_clearance is not None
        left_age_time = getattr(self, "latest_left_clearance_time", self.latest_clearance_time)
        right_age_time = getattr(self, "latest_right_clearance_time", self.latest_clearance_time)
        if left_age_time is None or now - left_age_time > self.args.turn_clearance_max_age:
            left_clearance = 0.0
        if right_age_time is None or now - right_age_time > self.args.turn_clearance_max_age:
            right_clearance = 0.0
        if (
            self.latest_lidar_time is None
            or now - self.latest_lidar_time > self.args.lidar_max_age
        ):
            self._latch_stop("fresh_lidar_cloud_unavailable_for_turn")
            return
        lidar_left = self._lidar_sweep_clearance(
            1.0, self.args.post_center_turn_degrees
        )
        lidar_right = self._lidar_sweep_clearance(
            -1.0, self.args.post_center_turn_degrees
        )
        if lidar_left is None or lidar_right is None:
            self._latch_stop(
                "lidar_turn_check_failed:expected_odom_frame,got_%s"
                % (self.latest_lidar_frame or "none")
            )
            return
        candidates = []
        for visible, lidar, sign, direction, target_side in (
            (left_clearance, lidar_left, 1.0, "left", "right"),
            (right_clearance, lidar_right, -1.0, "right", "left"),
        ):
            if (
                visible >= self.args.minimum_visible_turn_clearance
                and lidar >= self.args.minimum_lidar_sweep_clearance
            ):
                candidates.append((lidar, visible, sign, direction, target_side))
        if getattr(self.args, "fixed_wrist_demo", False):
            # Only the right-side ground-facing EMPTY gesture was physically
            # accepted. A left robot turn leaves the object on its right.
            # Never mirror unverified arm targets or fall back to old +/-60deg.
            candidates = [item for item in candidates if item[4] == "right"]
            if not candidates:
                self._latch_stop("fixed_wrist_ground_facing_requires_clear_left_turn")
                return
        if not candidates:
            self._latch_stop(
                "no_turn_side_clear:visible_left=%.2f,visible_right=%.2f,"
                "lidar_left=%.3f,lidar_right=%.3f"
                % (left_clearance, right_clearance, lidar_left, lidar_right)
            )
            return
        candidates.sort(
            key=lambda item: (round(item[0], 2), round(item[1], 1), item[2]),
            reverse=True,
        )
        (
            chosen_lidar_clearance,
            chosen_visible_clearance,
            self.side_turn_sign,
            direction,
            self.target_side_after_turn,
        ) = candidates[0]
        skip_d1_arm_checks = bool(
            getattr(self.args, "base_only_fixed_arm", False)
            or getattr(self.args, "auto_piper_pick", False)
            or getattr(self.args, "piper_pick_handoff_file", None)
        )
        if not skip_d1_arm_checks and self.count_publishers("/arm/task_status") < 1:
            self._latch_stop("arm_task_status_publisher_unavailable_before_handoff")
            return
        if not skip_d1_arm_checks and self.latest_arm_status_time is None:
            self._latch_stop("arm_task_status_not_received_before_handoff")
            return
        if (
            not skip_d1_arm_checks and (self.latest_arm_state != ArmTaskStatus.READY_STOWED
            or self.latest_arm_payload != ArmTaskStatus.PAYLOAD_EMPTY
            )
        ):
            self._latch_stop(
                "arm_not_ready_stowed_empty:state=%s,payload=%s"
                % (self.latest_arm_state, self.latest_arm_payload)
            )
            return
        for _ in range(3):
            self._publish_stop()
        self.task_phase = f"side_turn_{direction}"
        self.task_phase_started = now
        self.side_turn_start_position = self.latest_position
        self.side_turn_start_yaw = self.latest_yaw
        self.side_turn_progress_rad = 0.0
        self.centered_since = None
        self.confirming_target_id = None
        self.holding = False
        self.side_turn_completion_guard = TurnCompletionGuard(
            now, math.radians(self.args.post_center_turn_degrees),
            self.args.post_center_turn_min_yaw_rate, self.args.post_center_turn_timeout)
        self.get_logger().warn(
            'Turn completion guard: budget=%.1f s; stop after 4 s without 0.5 deg progress; '
            'side-staging tolerance=%.1f deg; obstacle/drift checks retained'
            % (self.side_turn_completion_guard.timeout,
               self.args.post_center_turn_tolerance_degrees))
        self.get_logger().warn(
            "Post-forward target staging complete; visible clearance left=%.2f m, "
            "right=%.2f m, lidar sweeps left=%.3f m right=%.3f m; choosing %s "
            "turn %.1f deg (visible %.2f m, lidar %.3f m)"
            % (
                left_clearance,
                right_clearance,
                lidar_left,
                lidar_right,
                direction,
                self.args.post_center_turn_degrees,
                chosen_visible_clearance,
                chosen_lidar_clearance,
            )
        )

    def _advance_task(self, now: float) -> None:
        if self.task_phase == "follow":
            return

        if self.task_phase == "wait_final_forward_settle":
            self._publish_stop()
            state_max_age = getattr(self.args, "sport_state_max_age", 0.5)
            if now - self.task_phase_started > 2.5:
                self._latch_stop("pre_final_forward_settle_timeout")
                return
            settled = (
                self.latest_state_time is not None
                and 0.0 <= now - self.latest_state_time <= state_max_age
                and self.latest_position is not None
                and self.latest_yaw is not None
                and self.latest_horizontal_speed is not None
                and self.latest_heading_rate is not None
                and math.isfinite(self.latest_horizontal_speed)
                and math.isfinite(self.latest_heading_rate)
                and self.latest_horizontal_speed <= 0.03
                and abs(self.latest_heading_rate) <= 0.08
                and getattr(self, "latest_sport_mode", None) in (None, 1)
            )
            if not settled:
                self.stage_settle_since = None
                return
            if getattr(self, "stage_settle_since", None) is None:
                self.stage_settle_since = now
                return
            if now - self.stage_settle_since < 0.3:
                return
            target_odom = getattr(self, "locked_visual_target_odom", None)
            measured_body_x = None
            if (
                target_odom is not None
                and self.latest_position is not None
                and self.latest_yaw is not None
            ):
                dx_t = target_odom[0] - self.latest_position[0]
                dy_t = target_odom[1] - self.latest_position[1]
                measured_body_x = (
                    math.cos(self.latest_yaw) * dx_t
                    + math.sin(self.latest_yaw) * dy_t
                )
            adaptive_dist = compute_adaptive_final_forward_distance(
                self.args.post_center_forward_distance,
                measured_body_x,
                getattr(self.args, "post_center_min_turn_clearance_x", 0.38),
            )
            self.final_forward_target_distance_m = adaptive_dist
            if adaptive_dist <= 0.0:
                self.final_forward_progress_m = 0.0
                self.task_phase = "wait_turn_clearance"
                self.task_phase_started = now
                self.turn_clearance_settled_since = None
                self.get_logger().warn(
                    "Pre-forward base settled with target body_x=%.3f m within turn clearance %.2f m; "
                    "skipping final forward and waiting for turn clearance"
                    % (
                        measured_body_x if measured_body_x is not None else float("nan"),
                        getattr(self.args, "post_center_min_turn_clearance_x", 0.38),
                    )
                )
                return
            self.final_forward_start_position = self.latest_position
            self.final_forward_start_yaw = self.latest_yaw
            self.final_forward_progress_m = 0.0
            self.final_forward_last_log = 0.0
            self.task_phase = "final_forward"
            self.task_phase_started = now
            self.get_logger().warn(
                "Pre-forward base settled stationary (target body_x=%s m); "
                "starting measured %.3f m forward advance (configured max %.2f m)"
                % (
                    f"{measured_body_x:.3f}" if measured_body_x is not None else "n/a",
                    adaptive_dist,
                    self.args.post_center_forward_distance,
                )
            )
            return

        if self.task_phase == "wait_turn_clearance":
            # Keep issuing STOPMOVE until the base actually decelerates and settles
            # from final_forward before re-entering MOVE for the 90-degree turn.
            self._publish_stop()
            state_max_age = getattr(self.args, "sport_state_max_age", 0.5)

            wait_timeout = max(4.5, 3.5 * self.args.packet_timeout)
            if now - self.task_phase_started > wait_timeout:
                self._latch_stop("fresh_turn_clearance_wait_timeout")
                return

            settled = (
                self.latest_state_time is not None
                and 0.0 <= now - self.latest_state_time <= state_max_age
                and self.latest_horizontal_speed is not None
                and self.latest_heading_rate is not None
                and math.isfinite(self.latest_horizontal_speed)
                and math.isfinite(self.latest_heading_rate)
                and self.latest_horizontal_speed <= 0.025
                and abs(self.latest_heading_rate) <= 0.08
                and getattr(self, "latest_sport_mode", None) in (None, 1)
            )
            if not settled:
                self.turn_clearance_settled_since = None
                return
            if getattr(self, "turn_clearance_settled_since", None) is None:
                self.turn_clearance_settled_since = now
                return
            if now - self.turn_clearance_settled_since < 0.6:
                return

            # Require a visual clearance observation generated strictly after
            # the base settled stationary and still within normal freshness.
            if (
                self.latest_clearance_time is None
                or self.latest_clearance_time <= self.turn_clearance_settled_since
                or now - self.latest_clearance_time
                > self.args.turn_clearance_max_age
            ):
                return

            # Likewise wait for a currently fresh LiDAR cloud after settling.
            if (
                self.latest_lidar_time is None
                or self.latest_lidar_time <= self.turn_clearance_settled_since
                or now - self.latest_lidar_time > self.args.lidar_max_age
            ):
                return

            self.get_logger().warn(
                "Post-forward base settled stationary; fresh visual clearance and LiDAR "
                "received; evaluating side turn"
            )
            self._begin_post_center_task(now)
            return

        if self.task_phase == "final_forward":
            if (
                self.final_forward_start_position is None
                or self.final_forward_start_yaw is None
                or self.latest_position is None
                or self.latest_yaw is None
            ):
                self._latch_stop("sport_state_lost_during_final_forward")
                return

            elapsed = now - self.task_phase_started
            if elapsed > self.args.post_center_forward_timeout:
                self._latch_stop(
                    "final_forward_timeout:%.3fm"
                    % self.final_forward_progress_m
                )
                return

            dx = (
                self.latest_position[0]
                - self.final_forward_start_position[0]
            )
            dy = (
                self.latest_position[1]
                - self.final_forward_start_position[1]
            )

            start_yaw = self.final_forward_start_yaw
            forward_progress = (
                math.cos(start_yaw) * dx
                + math.sin(start_yaw) * dy
            )
            cross_track = (
                -math.sin(start_yaw) * dx
                + math.cos(start_yaw) * dy
            )
            yaw_error = angle_delta(self.latest_yaw, start_yaw)
            yaw_drift = abs(yaw_error)

            self.final_forward_progress_m = forward_progress

            if forward_progress < -0.02:
                self._latch_stop(
                    "final_forward_wrong_direction:%.3fm"
                    % forward_progress
                )
                return

            if (
                abs(cross_track)
                > self.args.post_center_forward_max_cross_track
            ):
                self._latch_stop(
                    "final_forward_cross_track_drift:%.3fm"
                    % cross_track
                )
                return

            if (
                math.degrees(yaw_drift)
                > self.args.post_center_forward_max_yaw_drift_degrees
            ):
                self._latch_stop(
                    "final_forward_yaw_drift:%.1fdeg"
                    % math.degrees(yaw_drift)
                )
                return

            target_forward_m = getattr(
                self,
                "final_forward_target_distance_m",
                self.args.post_center_forward_distance,
            )
            if forward_progress >= target_forward_m:
                for _ in range(3):
                    self._publish_stop()

                self.get_logger().warn(
                    "Final forward complete: %.3f m, cross-track %.3f m, "
                    "yaw drift %.1f deg; stopping to wait for fresh turn clearance"
                    % (
                        forward_progress,
                        cross_track,
                        math.degrees(yaw_drift),
                    )
                )

                self.task_phase = "wait_turn_clearance"
                self.task_phase_started = now
                self.turn_clearance_settled_since = None
                return

            ct_gain = getattr(self.args, "post_center_forward_cross_track_gain", 0.0)
            max_lat = getattr(self.args, "post_center_forward_correction_max_lateral", 0.0)
            yaw_gain = getattr(self.args, "post_center_forward_yaw_gain", 0.0)
            max_wz = getattr(self.args, "post_center_forward_correction_max_yaw_rate", 0.0)
            cmd_vx = self.args.post_center_forward_speed
            cmd_vy = 0.0
            cmd_wz = 0.0
            if (ct_gain > 0.0 and max_lat > 0.0) or (yaw_gain > 0.0 and max_wz > 0.0):
                ct_dead = math.copysign(max(0.0, abs(cross_track) - 0.005), cross_track)
                lat_anchor = (
                    max(-max_lat, min(max_lat, -ct_gain * ct_dead))
                    if (ct_gain > 0.0 and max_lat > 0.0)
                    else 0.0
                )
                c_y, s_y = math.cos(yaw_error), math.sin(yaw_error)
                cmd_vx = max(0.0, min(self.args.post_center_forward_speed, c_y * self.args.post_center_forward_speed + s_y * lat_anchor))
                if max_lat > 0.0:
                    cmd_vy = max(-max_lat, min(max_lat, -s_y * self.args.post_center_forward_speed + c_y * lat_anchor))
                if yaw_gain > 0.0 and max_wz > 0.0:
                    yaw_dead = math.copysign(max(0.0, yaw_drift - math.radians(0.5)), yaw_error)
                    cmd_wz = max(-max_wz, min(max_wz, -yaw_gain * yaw_dead))
                if now - getattr(self, "final_forward_last_log", 0.0) >= 0.3:
                    self.final_forward_last_log = now
                    self.get_logger().info(
                        "FINAL_FORWARD_CONTROL progress=%.3fm cross_track=%+.3fm yaw_err=%+.2fdeg cmd=(%+.3f,%+.3f,%+.3f)"
                        % (forward_progress, cross_track, math.degrees(yaw_error), cmd_vx, cmd_vy, cmd_wz)
                    )
            self._publish_move(cmd_vx, cmd_vy, cmd_wz)
            return

        if self.task_phase in ("side_turn_left", "side_turn_right"):
            if (
                self.side_turn_start_position is None
                or self.side_turn_start_yaw is None
                or self.latest_position is None
                or self.latest_yaw is None
            ):
                self._latch_stop("sport_state_lost_during_post_center_turn")
                return
            side_clearance_time = (
                getattr(self, "latest_left_clearance_time", None)
                if self.side_turn_sign > 0.0
                else getattr(self, "latest_right_clearance_time", None)
            )
            if side_clearance_time is None:
                side_clearance_time = self.latest_clearance_time
            if (
                side_clearance_time is None
                or now - side_clearance_time > self.args.turn_clearance_max_age
            ):
                self._latch_stop("visible_turn_clearance_lost_during_turn")
                return
            live_clearance = self.latest_visible_clearance[
                0 if self.side_turn_sign > 0.0 else 1
            ]
            if (
                live_clearance is None
                or live_clearance < self.args.turn_emergency_clearance
            ):
                self._latch_stop(
                    "obstacle_entered_selected_turn_sector:%.3fm"
                    % (live_clearance or 0.0)
                )
                return
            if (
                self.latest_lidar_time is None
                or now - self.latest_lidar_time > self.args.lidar_max_age
            ):
                self._latch_stop("lidar_cloud_lost_during_turn")
                return
            self.side_turn_progress_rad = self.side_turn_sign * angle_delta(
                self.latest_yaw, self.side_turn_start_yaw
            )
            target = math.radians(self.args.post_center_turn_degrees)
            remaining_rad = max(0.0, target - self.side_turn_progress_rad)
            lidar_clearance = self._lidar_sweep_clearance(
                self.side_turn_sign, math.degrees(remaining_rad)
            )
            if (
                lidar_clearance is None
                or lidar_clearance < self.args.lidar_emergency_clearance
            ):
                self._latch_stop(
                    "lidar_obstacle_entered_turn_sweep:%.3fm"
                    % (lidar_clearance or 0.0)
                )
                self._record_turn_lidar_fault(lidar_clearance, math.degrees(remaining_rad))
                return
            drift = math.hypot(
                self.latest_position[0] - self.side_turn_start_position[0],
                self.latest_position[1] - self.side_turn_start_position[1],
            )
            if drift > self.args.post_center_max_drift:
                direction = "left" if self.side_turn_sign > 0.0 else "right"
                self._latch_stop(
                    "post_center_%s_turn_translation_drift:%.3fm"
                    % (direction, drift)
                )
                return
            tolerance = math.radians(self.args.post_center_turn_tolerance_degrees)
            remaining = target - self.side_turn_progress_rad
            if remaining <= tolerance:
                for _ in range(3):
                    self._publish_stop()

                turn_name = "Left" if self.side_turn_sign > 0.0 else "Right"
                shift_name = "right" if self.side_turn_sign > 0.0 else "left"

                if getattr(self.args, "settle_between_stages", False):
                    self.task_phase = "wait_post_turn_settle"
                    self.task_phase_started = now
                    self.stage_settle_since = None
                    self.motion_started_time = None
                    self.motion_start_position = None
                    self.get_logger().warn(
                        "%s turn target reached: %.1f deg, drift %.3f m; "
                        "settling stationary before %s lateral shift %.2f m"
                        % (
                            turn_name,
                            math.degrees(self.side_turn_progress_rad),
                            drift,
                            shift_name,
                            self.args.post_turn_lateral_distance,
                        )
                    )
                    return

                self.task_phase = "post_turn_lateral"
                self.task_phase_started = now
                self.post_turn_lateral_start_position = self.latest_position
                self.post_turn_lateral_start_yaw = self.latest_yaw
                self.post_turn_lateral_progress_m = 0.0
                self.post_turn_lateral_completion_guard = LateralCompletionGuard(
                    0.0, self.args.post_turn_lateral_distance,
                    self.args.post_turn_lateral_speed, self.args.post_turn_lateral_timeout)
                self.post_turn_lateral_policy = SegmentedLateralPolicy(
                    now, self.args.post_turn_lateral_distance)
                self.motion_started_time = None
                self.motion_start_position = None

                self.get_logger().warn(
                    "%s turn complete: %.1f deg, drift %.3f m; "
                    "starting post-turn %s lateral shift %.2f m"
                    % (
                        turn_name,
                        math.degrees(self.side_turn_progress_rad),
                        drift,
                        shift_name,
                        self.args.post_turn_lateral_distance,
                    )
                )
                self.get_logger().warn(
                    "Continuous lateral: active-shift budget=%.1f s; "
                    "stop after 4 active-shift seconds without 0.005 m net progress; "
                    "no routine distance/time pauses; settle/align separately bounded; "
                    "arrival rebound allowance=0.01m after target observed; hard drift guards retained"
                    % self.post_turn_lateral_completion_guard.timeout)
                return
            if self.side_turn_progress_rad < -math.radians(3.0):
                self._latch_stop(
                    "post_center_turn_wrong_direction:%.1fdeg"
                    % math.degrees(self.side_turn_progress_rad)
                )
                return
            turn_stop = self.side_turn_completion_guard.stop_reason(now, self.side_turn_progress_rad)
            if turn_stop is not None:
                self._latch_stop(
                    "post_center_turn_%s:%.1fdeg"
                    % (turn_stop, math.degrees(self.side_turn_progress_rad))
                )
                return
            commanded_rate = turn_command_rate(
                remaining, self.args.post_center_turn_min_yaw_rate,
                self.args.post_center_turn_yaw_rate)
            dx_turn = self.latest_position[0] - self.side_turn_start_position[0]
            dy_turn = self.latest_position[1] - self.side_turn_start_position[1]
            body_err_x = (
                math.cos(self.latest_yaw) * dx_turn
                + math.sin(self.latest_yaw) * dy_turn
            )
            body_err_y = (
                -math.sin(self.latest_yaw) * dx_turn
                + math.cos(self.latest_yaw) * dy_turn
            )
            drift_gain = getattr(self.args, "post_center_turn_drift_gain", 0.0)
            max_corr = getattr(self.args, "post_center_turn_max_correction_speed", 0.0)
            corr_vx = 0.0
            corr_vy = 0.0
            if drift_gain > 0.0 and max_corr > 0.0 and drift > 0.015:
                corr_vx = max(-max_corr, min(max_corr, -drift_gain * body_err_x))
                corr_vy = max(-max_corr, min(max_corr, -drift_gain * body_err_y))
            if now-self.side_turn_last_log >= .3:
                self.side_turn_last_log = now
                self.get_logger().info(
                    'TURN_CONTROL progress=%.2fdeg remaining=%.2fdeg drift=%.3fm '
                    'body_err=(%+.3f,%+.3f)m cmd=(%+.3f,%+.3f,%+.3f) no_net_progress=%.2fs'
                    % (math.degrees(self.side_turn_progress_rad), math.degrees(remaining),
                       drift, body_err_x, body_err_y,
                       corr_vx, corr_vy, self.side_turn_sign*commanded_rate,
                       now-self.side_turn_completion_guard.last_progress_at))
            self._publish_move(corr_vx, corr_vy, self.side_turn_sign * commanded_rate)
            return
        if self.task_phase == "wait_post_turn_settle":
            self._publish_stop()
            state_max_age = getattr(self.args, "sport_state_max_age", 0.5)
            if now - self.task_phase_started > 6.0:
                self._latch_stop("post_turn_settle_timeout")
                return
            settled = (
                self.latest_state_time is not None
                and 0.0 <= now - self.latest_state_time <= state_max_age
                and self.latest_position is not None
                and self.latest_yaw is not None
                and self.latest_horizontal_speed is not None
                and self.latest_heading_rate is not None
                and math.isfinite(self.latest_horizontal_speed)
                and math.isfinite(self.latest_heading_rate)
                and self.latest_horizontal_speed <= 0.025
                and abs(self.latest_heading_rate) <= 0.06
                and getattr(self, "latest_sport_mode", None) in (None, 1)
            )
            if not settled:
                self.stage_settle_since = None
                return
            if getattr(self, "stage_settle_since", None) is None:
                self.stage_settle_since = now
                return
            if now - self.stage_settle_since < 0.4:
                return
            turn_name = "Left" if self.side_turn_sign > 0.0 else "Right"
            shift_name = "right" if self.side_turn_sign > 0.0 else "left"
            settled_turn_deg = math.degrees(
                self.side_turn_sign * angle_delta(self.latest_yaw, self.side_turn_start_yaw)
            )
            if getattr(self.args, "skip_post_turn_staging", False):
                self.get_logger().warn(
                    "%s turn settled at %.1f deg; skipping D1 lateral/forward staging and entering lying posture"
                    % (turn_name, settled_turn_deg)
                )
                for _ in range(3):
                    self._publish_posture(STANDDOWN_API_ID)
                self.task_phase = "lying_down"
                self.task_phase_started = now
                return
            self.task_phase = "post_turn_lateral"
            self.task_phase_started = now
            self.post_turn_lateral_start_position = self.latest_position
            self.post_turn_lateral_start_yaw = self.latest_yaw
            self.post_turn_lateral_progress_m = 0.0
            self.post_turn_lateral_completion_guard = LateralCompletionGuard(
                0.0,
                self.args.post_turn_lateral_distance,
                self.args.post_turn_lateral_speed,
                self.args.post_turn_lateral_timeout,
            )
            self.post_turn_lateral_policy = SegmentedLateralPolicy(
                now, self.args.post_turn_lateral_distance
            )
            self.get_logger().warn(
                "%s turn settled at %.1f deg; starting post-turn %s lateral shift %.2f m"
                % (turn_name, settled_turn_deg, shift_name, self.args.post_turn_lateral_distance)
            )
            return

        if self.task_phase == "post_turn_lateral":
            state_max_age = getattr(self.args, "sport_state_max_age", 0.5)
            if self.latest_state_time is None or now - self.latest_state_time > state_max_age:
                self._latch_stop("sport_state_stale_during_post_turn_lateral")
                return
            if (
                self.post_turn_lateral_start_position is None
                or self.post_turn_lateral_start_yaw is None
                or self.latest_position is None
                or self.latest_yaw is None
            ):
                self._latch_stop("sport_state_lost_during_post_turn_lateral")
                return

            dx = (
                self.latest_position[0]
                - self.post_turn_lateral_start_position[0]
            )
            dy = (
                self.latest_position[1]
                - self.post_turn_lateral_start_position[1]
            )

            start_yaw = self.post_turn_lateral_start_yaw

            # Express odometry displacement in the Go2 body frame
            # fixed at the end of the configured side turn.
            forward_drift = (
                math.cos(start_yaw) * dx
                + math.sin(start_yaw) * dy
            )
            lateral_displacement = (
                -math.sin(start_yaw) * dx
                + math.cos(start_yaw) * dy
            )

            # Unitree Sport:
            #   +Y = body-left
            #   -Y = body-right
            #
            # Deliberately move slightly toward the side target to improve D1
            # reach after the operator-commissioned staging turn.
            # Left turn  -> target is on body-right -> shift body-right
            # Right turn -> target is on body-left  -> shift body-left
            desired_sign = -1.0 if self.side_turn_sign > 0.0 else 1.0

            progress = desired_sign * lateral_displacement
            yaw_error = angle_delta(self.latest_yaw, start_yaw)
            yaw_drift = abs(yaw_error)
            if not all(math.isfinite(v) for v in (progress, forward_drift, yaw_error)):
                self._latch_stop("invalid_sport_pose_during_post_turn_lateral")
                return

            self.post_turn_lateral_progress_m = progress
            self.post_turn_lateral_forward_error_m = forward_drift
            self.post_turn_lateral_yaw_error_rad = yaw_error

            if progress < -0.02:
                self._latch_stop(
                    "post_turn_lateral_wrong_direction:%.3fm"
                    % progress
                )
                return

            if (
                abs(forward_drift)
                > self.args.post_turn_lateral_max_forward_drift
            ):
                self._latch_stop(
                    "post_turn_lateral_forward_drift:%.3fm"
                    % forward_drift
                )
                return

            if (
                math.degrees(yaw_drift)
                > self.args.post_turn_lateral_max_yaw_drift_degrees
            ):
                self._latch_stop(
                    "post_turn_lateral_yaw_drift:%.1fdeg"
                    % math.degrees(yaw_drift)
                )
                return

            policy = self.post_turn_lateral_policy
            if (policy is None or self.latest_horizontal_speed is None
                    or self.latest_heading_rate is None):
                self._latch_stop("post_turn_lateral_policy_feedback_missing")
                return
            previous_phase = policy.phase
            decision = policy.step(now, progress, yaw_error, self.latest_horizontal_speed,
                                   self.latest_heading_rate,
                                   self.args.post_turn_lateral_correction_max_yaw_rate)
            guard = self.post_turn_lateral_completion_guard
            lateral_stop = (decision.stop_reason or
                            (guard.stop_reason(policy.translation_time, progress)
                             if guard else "guard_missing"))
            if lateral_stop is not None:
                self._latch_stop("post_turn_lateral_%s:%.3fm" % (lateral_stop, progress))
                return
            if policy.phase != previous_phase:
                self.get_logger().info(
                    'LATERAL_SEGMENT phase=%s segment=%d progress=%.3fm yaw_error=%+.2fdeg active_shift=%.2fs'
                    % (policy.phase, policy.segments, progress, math.degrees(yaw_error),
                       policy.translation_time))

            if decision.phase == 'done':
                for _ in range(3):
                    self._publish_stop()

                shift_name = "right" if desired_sign < 0.0 else "left"

                if getattr(self.args, "skip_post_lateral_forward", False):
                    self.get_logger().warn(
                        "Post-turn %s lateral shift complete: %.3f m, "
                        "forward drift %.3f m, yaw drift %.1f deg; "
                        "skipping post-lateral forward and entering lying posture"
                        % (
                            shift_name,
                            progress,
                            forward_drift,
                            math.degrees(yaw_drift),
                        )
                    )
                    for _ in range(3):
                        self._publish_posture(STANDDOWN_API_ID)
                    self.task_phase = "lying_down"
                    self.task_phase_started = now
                    return

                self.get_logger().warn(
                    "Post-turn %s lateral shift complete: %.3f m, "
                    "forward drift %.3f m, yaw drift %.1f deg; "
                    "starting final forward %.2f m"
                    % (
                        shift_name,
                        progress,
                        forward_drift,
                        math.degrees(yaw_drift),
                        self.args.post_lateral_forward_distance,
                    )
                )
                self.task_phase = "post_lateral_forward"
                self.task_phase_started = now
                self.post_lateral_forward_start_position = self.latest_position
                self.post_lateral_forward_start_yaw = self.latest_yaw
                self.post_lateral_forward_progress_m = 0.0
                self.post_lateral_forward_cross_track_m = 0.0
                self.post_lateral_forward_yaw_error_rad = 0.0
                self.post_lateral_forward_command = (0.0, 0.0, 0.0)
                self.post_lateral_forward_last_log = 0.0
                self.motion_started_time = None
                self.motion_start_position = None
                return

            if decision.phase != 'shift':
                self.post_turn_lateral_command = (0.0, 0.0, decision.yaw_rate)
                if decision.yaw_rate == 0.0:
                    self._publish_stop()
                    return
                # Never use the optional bring-up LiDAR bypass for a new correction turn.
                if (os.environ.get('BRINGUP_IGNORE_TURN_LIDAR') == '1'
                        or self.latest_lidar_time is None
                        or now-self.latest_lidar_time > self.args.lidar_max_age):
                    self._latch_stop('post_turn_lateral_align_lidar_unavailable')
                    return
                clearance = self._lidar_sweep_clearance(
                    math.copysign(1.0, decision.yaw_rate), math.degrees(yaw_drift))
                if (clearance is None or math.isnan(clearance)
                        or clearance < self.args.minimum_lidar_sweep_clearance):
                    self._latch_stop('post_turn_lateral_align_sweep_blocked')
                    return
                if now-self.post_turn_lateral_last_log >= .25:
                    self.post_turn_lateral_last_log = now
                    self.get_logger().info(
                        'LATERAL_ALIGN_CONTROL progress=%.3fm yaw_error=%+.2fdeg '
                        'heading_rate=%+.3frad/s speed=%.3fm/s cmd=(0,0,%+.3f)'
                        % (progress, math.degrees(yaw_error), self.latest_heading_rate,
                           self.latest_horizontal_speed, decision.yaw_rate))
                self._publish_move(0.0, 0.0, decision.yaw_rate)
                return

            command = lateral_command(
                forward_drift, yaw_error, desired_sign, self.args.post_turn_lateral_speed,
                self.args.post_turn_lateral_forward_gain, self.args.post_turn_lateral_yaw_gain,
                self.args.post_turn_lateral_correction_max_forward,
                self.args.post_turn_lateral_correction_max_yaw_rate)
            # Separate translation from rotation; the original anchor is preserved.
            command = (command[0], command[1], 0.0)
            self.post_turn_lateral_command = command
            if now - self.post_turn_lateral_last_log >= .25:
                self.post_turn_lateral_last_log = now
                self.get_logger().info(
                    'LATERAL_CONTROL progress=%.3fm forward_error=%+.3fm yaw_error=%+.2fdeg '
                    'heading_rate=%+.3frad/s speed=%.3fm/s cmd=(%+.3f,%+.3f,%+.3f)'
                    % (progress, forward_drift, math.degrees(yaw_error),
                       self.latest_heading_rate, self.latest_horizontal_speed, *command))
            self._publish_move(*command)
            return

        if self.task_phase == "post_lateral_forward":
            if (
                self.post_lateral_forward_start_position is None
                or self.post_lateral_forward_start_yaw is None
                or self.latest_position is None
                or self.latest_yaw is None
            ):
                self._latch_stop("sport_state_lost_during_post_lateral_forward")
                return

            elapsed = now - self.task_phase_started
            if elapsed > self.args.post_lateral_forward_timeout:
                self._latch_stop(
                    "post_lateral_forward_timeout:%.3fm"
                    % self.post_lateral_forward_progress_m
                )
                return
            if (
                self.latest_lidar_time is None
                or now - self.latest_lidar_time > self.args.lidar_max_age
            ):
                self._latch_stop("lidar_cloud_lost_during_post_lateral_forward")
                return

            dx = self.latest_position[0] - self.post_lateral_forward_start_position[0]
            dy = self.latest_position[1] - self.post_lateral_forward_start_position[1]
            start_yaw = self.post_lateral_forward_start_yaw
            if not all(math.isfinite(v) for v in (dx,dy,start_yaw,self.latest_yaw)):
                self._latch_stop('invalid_sport_pose_during_post_lateral_forward')
                return
            forward_progress = math.cos(start_yaw) * dx + math.sin(start_yaw) * dy
            cross_track = -math.sin(start_yaw) * dx + math.cos(start_yaw) * dy
            yaw_error = angle_delta(self.latest_yaw, start_yaw)
            yaw_drift = abs(yaw_error)
            self.post_lateral_forward_progress_m = forward_progress
            self.post_lateral_forward_cross_track_m = cross_track
            self.post_lateral_forward_yaw_error_rad = yaw_error

            if forward_progress < -0.02:
                self._latch_stop(
                    "post_lateral_forward_wrong_direction:%.3fm" % forward_progress
                )
                return
            if abs(cross_track) > self.args.post_lateral_forward_max_cross_track:
                self._latch_stop(
                    "post_lateral_forward_cross_track_drift:%.3fm" % cross_track
                )
                return
            if (
                math.degrees(yaw_drift)
                > self.args.post_lateral_forward_max_yaw_drift_degrees
            ):
                self._latch_stop(
                    "post_lateral_forward_yaw_drift:%.1fdeg"
                    % math.degrees(yaw_drift)
                )
                return

            remaining = max(
                0.0, self.args.post_lateral_forward_distance - forward_progress
            )
            lidar_clearance = self._lidar_forward_clearance(remaining)
            if (
                lidar_clearance is None
                or lidar_clearance < self.args.lidar_emergency_clearance
            ):
                self._latch_stop(
                    "lidar_obstacle_in_post_lateral_forward_sweep:%.3fm"
                    % (lidar_clearance or 0.0)
                )
                return

            if forward_progress >= self.args.post_lateral_forward_distance:
                for _ in range(3):
                    self._publish_stop()
                self.motion_started_time = None
                self.motion_start_position = None
                if getattr(self.args, "settle_between_stages", False):
                    self.get_logger().warn(
                        "Post-lateral forward complete: %.3f m, cross-track %.3f m, "
                        "yaw drift %.1f deg; settling stationary before lying down"
                        % (forward_progress, cross_track, math.degrees(yaw_drift))
                    )
                    self.task_phase = "wait_pre_lie_settle"
                    self.task_phase_started = now
                    self.stage_settle_since = None
                    return
                self.get_logger().warn(
                    "Post-lateral forward complete: %.3f m, cross-track %.3f m, "
                    "yaw drift %.1f deg; entering lying posture"
                    % (forward_progress, cross_track, math.degrees(yaw_drift))
                )
                self._publish_posture(STANDDOWN_API_ID)
                self.task_phase = "lying_down"
                self.task_phase_started = now
                return

            command = forward_heading_command(
                yaw_error, self.args.post_lateral_forward_speed,
                self.args.post_lateral_forward_yaw_gain,
                self.args.post_lateral_forward_correction_max_yaw_rate)
            if abs(command[2]) > 1e-6:
                turn_clearance = self._lidar_sweep_clearance(
                    1.0 if command[2] > 0 else -1.0, math.degrees(yaw_drift))
                if turn_clearance is None or turn_clearance < self.args.lidar_emergency_clearance:
                    self._latch_stop('lidar_obstacle_in_post_lateral_heading_sweep:%.3fm'
                                     % (turn_clearance or 0.0))
                    return
            self.post_lateral_forward_command = command
            if now-self.post_lateral_forward_last_log >= .25:
                self.post_lateral_forward_last_log = now
                self.get_logger().info(
                    'FORWARD_CONTROL progress=%.3fm cross_track=%+.3fm yaw_error=%+.2fdeg '
                    'cmd=(%+.3f,%+.3f,%+.3f)'
                    % (forward_progress,cross_track,math.degrees(yaw_error),*command))
            self._publish_move(*command)
            return

        if self.task_phase == "wait_pre_lie_settle":
            self._publish_stop()
            state_max_age = getattr(self.args, "sport_state_max_age", 0.5)
            if now - self.task_phase_started > 3.0:
                self._latch_stop("pre_lie_settle_timeout")
                return
            settled = (
                self.latest_state_time is not None
                and 0.0 <= now - self.latest_state_time <= state_max_age
                and self.latest_horizontal_speed is not None
                and self.latest_heading_rate is not None
                and math.isfinite(self.latest_horizontal_speed)
                and math.isfinite(self.latest_heading_rate)
                and self.latest_horizontal_speed <= 0.025
                and abs(self.latest_heading_rate) <= 0.06
                and getattr(self, "latest_sport_mode", None) in (None, 1)
            )
            if not settled:
                self.stage_settle_since = None
                return
            if getattr(self, "stage_settle_since", None) is None:
                self.stage_settle_since = now
                return
            if now - self.stage_settle_since < 0.4:
                return
            self.get_logger().warn("Base settled stationary; entering lying posture")
            for _ in range(3):
                self._publish_posture(STANDDOWN_API_ID)
            self.task_phase = "lying_down"
            self.task_phase_started = now
            return

        if self.task_phase == "lying_down":
            hold = self.args.lying_hold_seconds if self.args.base_only_fixed_arm else 0.0
            if getattr(self.args, "fixed_wrist_demo", False):
                hold = 0.0
            if now - self.task_phase_started >= self.args.lie_transition_time + hold:
                if getattr(self.args, "fixed_wrist_demo", False):
                    if self.target_side_after_turn != "right":
                        self._latch_stop("fixed_wrist_ground_facing_target_not_on_right")
                        return
                    try:
                        self.fixed_wrist_worker = subprocess.Popen([
                            "bash", str(Path(__file__).with_name("run_fixed_wrist_demo.sh")),
                            "--gesture", "right", "--side-reach-profile", "ground-facing", "--execute",
                            "--confirm", "FIXED_WRIST_EMPTY_DEMO"], start_new_session=True)
                    except OSError as error:
                        self._latch_stop("fixed_wrist_worker_start_failed:" + str(error))
                        return
                    self.task_phase = "fixed_wrist_gesture"
                    self.task_phase_started = now
                    self.get_logger().warn("FIXED WRIST: Go2 remains lying during verified right ground-facing EMPTY gesture")
                    return
                if self.args.commissioning_skip_arm_pick:
                    self._publish_posture(STANDUP_API_ID)
                    self.task_phase = "standing"
                    self.task_phase_started = now
                    self.get_logger().error(
                        "COMMISSIONING NO-PAYLOAD: lying checkpoint reached; "
                        "skipping D1 pick and standing Go2 up"
                    )
                    return
                self.task_phase = "waiting_arm_pick"
                self.task_phase_started = now
                self.arm_pick_seen = False
                self.arm_pick_started_time = None
                self.arm_pick_goal_requested = False
                self.arm_pick_goal_handle = None
                self.arm_pick_result_received = False
                self.arm_pick_action_succeeded = False
                self.arm_pick_failed_fallback_pending = False
                self.synthetic_no_payload_transport = False
                self.arm_pick_feedback_state = None
                self.arm_pick_target_y = None
                self.arm_pick_target_source = None
                self.get_logger().warn(
                    "Lying posture settled; ARM HANDOFF READY, %s"
                    % (
                        "automatic PiPER-L pick dispatch armed"
                        if getattr(self.args, "auto_piper_pick", False)
                        else (
                            "automatic full-pick dispatch armed"
                            if self.args.auto_arm_pick
                            else "waiting for external PickObject"
                        )
                    )
                )
            return
        if self.task_phase == "fixed_wrist_gesture":
            return_code = self.fixed_wrist_worker.poll()
            if return_code is None:
                return
            if return_code != 0:
                self._latch_stop("fixed_wrist_demo_failed_no_standup")
                return
            self.get_logger().warn("FIXED WRIST PICK SIMULATED: EMPTY FOLDED VERIFIED")
            self._publish_posture(STANDUP_API_ID)
            self.task_phase = "standing"
            self.task_phase_started = now
            return

        if self.task_phase == "waiting_arm_pick":
            if now - self.last_hold_stop_time >= 1.0:
                self._publish_stop()
                self.last_hold_stop_time = now
            if getattr(self.args, "auto_piper_pick", False):
                self._advance_auto_piper_pick(now)
                return
            handoff_file = getattr(self.args, "piper_pick_handoff_file", None)
            if handoff_file:
                from piper_pick_handoff import publish
                if self.latest_state_time is None or not 0<=now-self.latest_state_time<=.5:
                    if self.latest_state_time is None and now-self.task_phase_started<=self.args.arm_task_status_discovery_timeout:
                        return
                    self._latch_stop("piper_pick_handoff_go2_feedback_stale")
                    return
                if not (getattr(self,"latest_sport_mode",None)==7 and
                        getattr(self,"latest_sport_error",None)==0 and
                        self.latest_horizontal_speed<=.03 and abs(self.latest_heading_rate)<=.08):
                    self._latch_stop("piper_pick_handoff_go2_not_stationary")
                    return
                if now-getattr(self,"last_piper_handoff_time",-math.inf)<1.:
                    return
                try:
                    publish(handoff_file,self.locked_target_class,self.target_side_after_turn)
                except (OSError,ValueError):
                    self._latch_stop("piper_pick_handoff_export_failed")
                else:
                    self.last_piper_handoff_time=now
                return
            if self.count_publishers("/arm/task_status") < 1:
                # A newly-created CycloneDDS participant needs a short discovery
                # interval before it can see the FastDDS D1 status publisher.
                # During that interval the Go2 remains lying and receives stop
                # commands; no arm goal is dispatched.
                if (
                    self.latest_arm_status_time is None
                    and now - self.task_phase_started
                    <= self.args.arm_task_status_discovery_timeout
                ):
                    return
                self._latch_stop("arm_task_status_publisher_lost_while_go2_lying")
                return
            self._request_automatic_arm_pick(now)
            if self.args.arm_pick_transport == "subprocess-fastrtps":
                self._poll_fastrtps_pick_worker()
            if self.latched_reason is not None:
                return
            if (
                self.arm_pick_seen
                and self.latest_arm_state == ArmTaskStatus.READY_CARRY
                and self.latest_arm_payload == ArmTaskStatus.PAYLOAD_HELD
                and (
                    not self.args.auto_arm_pick
                    or self.arm_pick_action_succeeded
                )
            ):
                self._publish_posture(STANDUP_API_ID)
                self.task_phase = "standing"
                self.task_phase_started = now
                self.get_logger().warn(
                    "Arm pick success confirmed; standing Go2 up"
                )
                return
            if (
                (self.arm_pick_seen or self.arm_pick_failed_fallback_pending)
                and self.latest_arm_state == ArmTaskStatus.READY_STOWED
            ):
                if self.args.commissioning_fallback_after_pick:
                    if not self.arm_pick_result_received:
                        # The D1 action can finish a few DDS cycles after the
                        # task status reports recovered STOWED. Stay lying.
                        if now - (self.arm_pick_started_time or self.task_phase_started) > self.args.arm_pick_finish_timeout:
                            self._latch_stop("failed_pick_result_timeout_after_recovery")
                        return
                    if not self.arm_pick_failed_fallback_pending:
                        self._latch_stop("arm_pick_finished_without_payload")
                        return
                    if (
                        self.latest_arm_payload != ArmTaskStatus.PAYLOAD_EMPTY
                        or self.latest_arm_pose != ArmTaskStatus.POSE_STOWED
                        or self.latest_arm_status_time is None
                        or now - self.latest_arm_status_time > 1.0
                    ):
                        self._latch_stop("failed_pick_recovery_status_not_safe")
                        return
                    stowed_error = self._physical_stowed_error(now)
                    if stowed_error is not None:
                        self._latch_stop(
                            f"failed_pick_recovery_joint_check:{stowed_error}"
                        )
                        return
                    self.synthetic_no_payload_transport = True
                    self._publish_posture(STANDUP_API_ID)
                    self.task_phase = "standing"
                    self.task_phase_started = now
                    self.get_logger().warn(
                        "COMMISSIONING PICK FAILED SAFELY: D1 empty STOWED verified; "
                        "standing Go2 with synthetic no-payload transport"
                    )
                    return
                self._latch_stop("arm_pick_finished_without_payload")
                return
            timeout = (
                self.args.arm_pick_finish_timeout
                if self.arm_pick_seen
                else self.args.arm_pick_start_timeout
            )
            reference = self.arm_pick_started_time or self.task_phase_started
            if now - reference > timeout:
                self._latch_stop(
                    "arm_pick_finish_timeout" if self.arm_pick_seen else "arm_pick_start_timeout"
                )
            return
        if self.task_phase == "standing":
            if getattr(self.args, "auto_piper_pick", False):
                err = getattr(self, "latest_sport_error", None)
                if err not in (None, 0):
                    since = getattr(self, "posture_sport_error_since", None)
                    if since is None:
                        self.posture_sport_error_since = now
                        self.get_logger().warn(
                            f"Transient Go2 sport error during standup: {err}; debouncing 0.8s"
                        )
                    elif now - since >= 0.8:
                        self._latch_stop(f"go2_sport_error_during_standup:{err}")
                        return
                else:
                    self.posture_sport_error_since = None
                if (
                    now - self.task_phase_started >= 1.2
                    and getattr(self, "latest_sport_mode", None) == 7
                    and now - getattr(self, "last_standup_resend_time", 0.0) >= 1.0
                ):
                    self.last_standup_resend_time = now
                    self._publish_posture(STANDUP_API_ID)
            if now - self.task_phase_started >= self.args.stand_recovery_time:
                for _ in range(3):
                    self._publish_posture(BALANCESTAND_API_ID)
                self.last_balance_resend_time = now
                self.posture_sport_error_since = None
                self.task_phase = "balance_standing"
                self.task_phase_started = now
                self.get_logger().warn("Stand-up complete; entering BalanceStand")
            return
        if self.task_phase == "balance_standing":
            if getattr(self.args, "auto_piper_pick", False):
                err = getattr(self, "latest_sport_error", None)
                if err not in (None, 0):
                    since = getattr(self, "posture_sport_error_since", None)
                    if since is None:
                        self.posture_sport_error_since = now
                        self.get_logger().warn(
                            f"Transient Go2 sport error during BalanceStand transition: {err}; debouncing 0.8s"
                        )
                    elif now - since >= 0.8:
                        self._latch_stop(f"go2_sport_error_during_balance_stand:{err}")
                        return
                else:
                    self.posture_sport_error_since = None
                if (
                    getattr(self, "latest_sport_mode", None) == 6
                    and now - getattr(self, "last_balance_resend_time", 0.0) >= 0.5
                ):
                    self.last_balance_resend_time = now
                    self._publish_posture(BALANCESTAND_API_ID)
                elif getattr(self, "latest_sport_mode", None) == 1:
                    self._publish_stop()
            if now - self.task_phase_started >= self.args.balance_settle_time:
                if getattr(self.args, "auto_piper_pick", False):
                    state_max_age = getattr(self.args, "sport_state_max_age", 0.5)
                    if (self.latest_state_time is None
                            or not 0 <= now - self.latest_state_time <= state_max_age):
                        self._latch_stop("go2_balance_stand_feedback_stale")
                        return
                    if (
                        getattr(self, "latest_sport_mode", None) == 6
                        and getattr(self, "latest_sport_error", None) == 0
                        and now - self.task_phase_started < max(self.args.balance_settle_time, 4.0)
                    ):
                        return
                    if (getattr(self, "latest_sport_mode", None) != 1
                            or getattr(self, "latest_sport_error", None) != 0):
                        self._latch_stop(
                            "go2_balance_stand_not_verified:mode=%s,err=%s"
                            % (
                                getattr(self, "latest_sport_mode", None),
                                getattr(self, "latest_sport_error", None),
                            )
                        )
                        return
                self.task_phase = "payload_transport_ready"
                self.task_phase_started = now
                self.get_logger().warn(
                    "BalanceStand settled; PAYLOAD TRANSPORT READY%s"
                    % (
                        " [COMMISSIONING NO-PAYLOAD]"
                        if (self.args.commissioning_skip_arm_pick
                            or self.synthetic_no_payload_transport)
                        else ""
                    )
                )
            return
        if self.task_phase == "payload_transport_ready":
            if now - self.last_hold_stop_time >= 1.0:
                self._publish_stop()
                self.last_hold_stop_time = now
            return

    def _stop_piper_pick_worker(self) -> None:
        worker = getattr(self, "piper_pick_worker", None)
        if worker is not None and worker.poll() is None:
            try:
                os.killpg(worker.pid, signal.SIGINT)
            except OSError:
                pass
        handle = getattr(self, "piper_pick_log_handle", None)
        if handle is not None:
            try:
                handle.close()
            except OSError:
                pass
            self.piper_pick_log_handle = None

    def _advance_auto_piper_pick(self, now: float) -> None:
        from piper_pick_handoff import publish, validate_verified_result_file

        state_max_age = getattr(self.args, "sport_state_max_age", 0.5)
        if self.latest_state_time is None or not 0 <= now - self.latest_state_time <= state_max_age:
            if (self.latest_state_time is None
                    and self.piper_pick_worker is None
                    and now - self.task_phase_started <= self.args.arm_task_status_discovery_timeout):
                return
            self._latch_stop("auto_piper_pick_go2_feedback_stale")
            self._stop_piper_pick_worker()
            return

        lying_stationary = (
            getattr(self, "latest_sport_mode", None) == 7
            and getattr(self, "latest_sport_error", None) == 0
            and self.latest_horizontal_speed is not None
            and self.latest_heading_rate is not None
            and math.isfinite(self.latest_horizontal_speed)
            and math.isfinite(self.latest_heading_rate)
            and self.latest_horizontal_speed <= 0.03
            and abs(self.latest_heading_rate) <= 0.08
        )

        if self.piper_pick_worker is None:
            if not lying_stationary:
                self.piper_pick_lying_steady_since = None
                if now - self.task_phase_started > 10.0:
                    self._latch_stop(
                        "auto_piper_pick_go2_not_lying_settled:mode=%s,err=%s"
                        % (
                            getattr(self, "latest_sport_mode", None),
                            getattr(self, "latest_sport_error", None),
                        )
                    )
                return
            if self.piper_pick_lying_steady_since is None:
                self.piper_pick_lying_steady_since = now
                return
            if now - self.piper_pick_lying_steady_since < 1.0:
                return
            if self.locked_target_class not in ("yellow_cube", "zucchini", "bowl"):
                self._latch_stop("auto_piper_pick_target_class_unknown")
                return
            if self.target_side_after_turn not in ("left", "right"):
                self._latch_stop("auto_piper_pick_target_side_unknown")
                return
            result_dir = (
                Path(self.args.piper_pick_result_dir)
                if getattr(self.args, "piper_pick_result_dir", None) is not None
                else Path(f"/tmp/go2_piper_pick_{os.getpid()}")
            )
            result_dir.mkdir(parents=True, exist_ok=True)
            checkpoint_file = result_dir / "handoff_checkpoint.json"
            result_file = result_dir / "verified_pick_result.json"
            log_file = result_dir / "piper_pick.log"
            result_file.unlink(missing_ok=True)
            try:
                publish(checkpoint_file, self.locked_target_class, self.target_side_after_turn)
                log_handle = log_file.open("w", encoding="utf-8", buffering=1)
                cmd = [
                    sys.executable,
                    str(Path(__file__).with_name("piper_pick_handoff.py")),
                    str(checkpoint_file),
                    "--transport",
                    self.args.piper_transport,
                    "--execute",
                    "--confirm",
                    self.args.piper_pick_confirm,
                    "--result-file",
                    str(result_file),
                ]
                self.piper_pick_worker = subprocess.Popen(
                    cmd,
                    stdin=subprocess.DEVNULL,
                    stdout=log_handle,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            except (OSError, ValueError) as exc:
                self._latch_stop(f"auto_piper_pick_start_failed:{exc}")
                return
            self.piper_pick_log_handle = log_handle
            self.piper_pick_handoff_file = checkpoint_file
            self.piper_pick_result_file = result_file
            self.piper_pick_started_mono = now
            self.piper_pick_started_wall_s = time.time()
            self.arm_pick_goal_requested = True
            self.arm_pick_seen = True
            self.arm_pick_started_time = now
            self.get_logger().warn(
                "AUTO PIPER-L PICK STARTED: object=%s side=%s transport=%s log=%s"
                % (
                    self.locked_target_class,
                    self.target_side_after_turn,
                    self.args.piper_transport,
                    log_file,
                )
            )
            return

        if not lying_stationary:
            self._latch_stop(
                "auto_piper_pick_go2_not_stationary_during_pick:mode=%s,err=%s"
                % (
                    getattr(self, "latest_sport_mode", None),
                    getattr(self, "latest_sport_error", None),
                )
            )
            self._stop_piper_pick_worker()
            return

        return_code = self.piper_pick_worker.poll()
        if return_code is None:
            if now - self.piper_pick_started_mono > self.args.arm_pick_finish_timeout:
                self._latch_stop("auto_piper_pick_timeout")
                self._stop_piper_pick_worker()
            return

        if self.piper_pick_log_handle is not None:
            try:
                self.piper_pick_log_handle.close()
            except OSError:
                pass
            self.piper_pick_log_handle = None
        self.arm_pick_result_received = True
        if return_code != 0:
            self._latch_stop(f"auto_piper_pick_failed:exit_code={return_code}")
            return
        try:
            verified = validate_verified_result_file(
                self.piper_pick_result_file,
                expected_object=self.locked_target_class,
                expected_side=self.target_side_after_turn,
                not_before_wall_s=self.piper_pick_started_wall_s,
            )
        except (OSError, ValueError) as exc:
            self._latch_stop(f"auto_piper_pick_result_unverified:{exc}")
            return
        self.arm_pick_action_succeeded = True
        self.piper_pick_verified = True
        self.get_logger().warn(
            "PiPER-L pick verified (status=%s object=%s side=%s board_dir=%s); standing Go2 up"
            % (
                verified["status"],
                verified["object"],
                verified["side"],
                verified.get("board_run_dir"),
            )
        )
        for _ in range(3):
            self._publish_posture(STANDUP_API_ID)
        self.last_standup_resend_time = now
        self.task_phase = "standing"
        self.task_phase_started = now

    def close(self) -> None:
        self._expire_piper_handoff()
        if getattr(self, "piper_pick_worker", None) is not None and self.piper_pick_worker.poll() is None:
            self.get_logger().warn(
                "Gateway closing while PiPER-L pick worker is active; requesting "
                "bounded lease abort (SIGINT) and preserving physical arm inspection"
            )
            self._stop_piper_pick_worker()
        elif getattr(self, "piper_pick_log_handle", None) is not None:
            self._stop_piper_pick_worker()
        if self.fixed_wrist_worker is not None and self.fixed_wrist_worker.poll() is None:
            self.get_logger().warn(
                "Fixed-wrist demo worker remains active; base STOP is not an arm "
                "emergency stop. No automatic cancel/recovery command issued."
            )
        if self.arm_pick_goal_handle is not None and not self.arm_pick_result_received:
            self.get_logger().warn(
                "Gateway is closing while the D1 goal is active; the goal remains "
                "owned by the D1 task server and is not canceled automatically"
            )
        if self.arm_pick_worker is not None and self.arm_pick_worker.poll() is None:
            self.get_logger().warn(
                "Gateway is closing while the FastDDS D1 worker is active; "
                "the worker and accepted D1 goal are not canceled automatically"
            )
        if rclpy.ok():
            for _ in range(3):
                self._publish_stop()
                rclpy.spin_once(self, timeout_sec=0.03)
        self.socket.close()


def main() -> int:
    args, ros_args = parse_args()
    rclpy.init(args=ros_args)
    node = VisualFollowGateway(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, ROSInterruptException):
        if rclpy.ok():
            node._latch_stop("operator_interrupt")
    except _rclpy.RCLError:
        # SIGINT can invalidate the wait set before spin observes shutdown.
        # Suppress only that shutdown race; active-context errors remain fatal.
        if rclpy.ok():
            raise
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
