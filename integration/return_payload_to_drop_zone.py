#!/usr/bin/env python3
"""Return a verified held payload to the fixed map-frame basket staging pose."""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
from transport_boundary_policy import within_transport_boundary, EMPTY_ENTRY_TOLERANCE_M
import time
from pathlib import Path
try:
    from watch_camera_health import camera_ready
except ImportError:
    from integration.watch_camera_health import camera_ready
try:
    from return_velocity_limits import entry_heading
except ImportError:
    from integration.return_velocity_limits import entry_heading
try:
    from pickup_entry_handoff import confirmed_target
except ImportError:
    from integration.pickup_entry_handoff import confirmed_target

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from d1_interfaces.msg import ArmTaskStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
try:
    from unitree_api.msg import Request as UnitreeSportRequest
    from unitree_go.msg import SportModeState as UnitreeSportModeState
except ImportError:  # pragma: no cover - allow pure-Python unit tests without Unitree ROS msgs
    UnitreeSportRequest = None
    UnitreeSportModeState = None
try:
    from return_arrival_policy import basket_arrival_verified, validated_xy_tolerance
except ImportError:
    from integration.return_arrival_policy import basket_arrival_verified, validated_xy_tolerance

try:
    from basket_visual_handoff import BasketWatcher, HandoffConfig
except ImportError:
    from integration.basket_visual_handoff import BasketWatcher, HandoffConfig

try:
    from basket_approach_zone import (
        BasketZoneConfig,
        load_basket_zone_config,
        select_approach_pose,
        within_basket_approach_zone,
    )
except ImportError:
    from integration.basket_approach_zone import (
        BasketZoneConfig,
        load_basket_zone_config,
        select_approach_pose,
        within_basket_approach_zone,
    )

try:
    from return_maneuver_policy import (
        REAR_BACKUP_CLEAR_M,
        choose_start_maneuver,
        usable_scan_range,
    )
except ImportError:  # Support importing this script as integration.* in tests.
    from integration.return_maneuver_policy import (
        REAR_BACKUP_CLEAR_M,
        choose_start_maneuver,
        usable_scan_range,
    )

try:
    from return_path_quality import holonomic_forward_samples, pose_samples, profile_route, reverse_start_clearance_ok
except ImportError:
    from integration.return_path_quality import holonomic_forward_samples, pose_samples, profile_route, reverse_start_clearance_ok

try:
    from piper_return_guard import evaluate_piper_carry_state, fetch_piper_monitor_state
except ImportError:
    from integration.piper_return_guard import evaluate_piper_carry_state, fetch_piper_monitor_state

try:
    from go2_piper_chassis_control import lock_legs_then_balance_stand
except ImportError:
    from integration.go2_piper_chassis_control import lock_legs_then_balance_stand


def load_goal_pose(
    config_path: Path, goal_name: str, allow_commissioning_candidate: bool = False
) -> tuple[float, float, float]:
    document = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    if goal_name == "drop":
        pose = document["drop_zone"]["staging_pose"]
        required_validation = "front_approach_nav_verified"
    elif goal_name == "patrol-entry":
        pose = document["patrol"]["entry_pose"]
        required_validation = "inside_pickup_and_transport_boundaries"
    else:
        raise ValueError(f"unknown navigation goal: {goal_name}")
    if pose.get("frame_id") != "map":
        raise ValueError(f"{goal_name} pose must use the map frame")
    values = (float(pose["x_m"]), float(pose["y_m"]), float(pose["yaw_deg"]))
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{goal_name} pose contains a non-finite value")
    candidate_only = (
        goal_name == "drop"
        and allow_commissioning_candidate
        and pose.get("validation") == "front_approach_candidate_pending_nav_verification"
    )
    if pose.get("validation") != required_validation and not candidate_only:
        raise ValueError(f"{goal_name} pose has not passed its required validation")
    return values


def load_staging_pose(config_path: Path) -> tuple[float, float, float]:
    """Backward-compatible loader used by existing checks and documentation."""
    return load_goal_pose(config_path, "drop")


def load_transport_boundary(path: Path) -> list[tuple[float, float]]:
    document = json.loads(path.read_text(encoding="utf-8"))
    if document.get("frame_id") != "map":
        raise ValueError("transport boundary must use the map frame")
    raw_points = document.get("points")
    if not isinstance(raw_points, list) or len(raw_points) < 3:
        raise ValueError("transport boundary must contain at least three points")
    points: list[tuple[float, float]] = []
    for raw in raw_points:
        if not isinstance(raw, list) or len(raw) != 2:
            raise ValueError("transport boundary point is malformed")
        point = (float(raw[0]), float(raw[1]))
        if not all(math.isfinite(value) for value in point):
            raise ValueError("transport boundary contains a non-finite value")
        points.append(point)
    return points


def arrival_error(pose, target) -> tuple[float, float]:
    """Return map translation error (m) and wrapped heading error (rad)."""
    if pose is None or not all(math.isfinite(v) for v in (*pose, *target)):
        return math.inf, math.inf
    distance = math.hypot(pose[0] - target[0], pose[1] - target[1])
    delta = pose[2] - math.radians(target[2])
    return distance, abs(math.atan2(math.sin(delta), math.cos(delta)))



def rl_bridge_state_is_stationary(
    state: dict | None,
    now_wall: float,
    *,
    max_age_s: float = 0.50,
    max_linear_mps: float = 0.06,
    max_yaw_rps: float = 0.10,
) -> bool:
    """Return True when RL bridge telemetry is fresh and base velocity is settled."""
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

class PayloadReturnClient(Node):
    def __init__(
        self,
        target: tuple[float, float, float],
        commissioning_no_payload: bool,
        adaptive_start_maneuver: bool,
        transport_boundary: list[tuple[float, float]] | None = None,
        post_drop_empty: bool = False,
        patrol_entry_radius_m: float | None = None,
        base_only_fixed_arm: bool = False,
        basket_arrival_tolerance_m: float = .25,
        piper_payload_held: bool = False,
        basket_zone: BasketZoneConfig | None = None,
    ) -> None:
        super().__init__("go2_payload_return_client")
        self.target = target
        self.commissioning_no_payload = commissioning_no_payload
        self.post_drop_empty = post_drop_empty
        self.base_only_fixed_arm = base_only_fixed_arm
        self.piper_payload_held = piper_payload_held
        self.basket_zone = basket_zone
        self.basket_zone_ready_since: float | None = None
        self._last_piper_check_at = 0.0
        self._piper_carry_ok = True
        self._piper_carry_detail = ""
        self.adaptive_start_maneuver_enabled = adaptive_start_maneuver
        self.transport_boundary = transport_boundary
        # Patrol entry stays coarse; only the return-only launcher tightens
        # basket acceptance. Early visual handoff remains independent.
        self.basket_arrival_tolerance_m = validated_xy_tolerance(basket_arrival_tolerance_m)
        self.patrol_entry_radius_m = patrol_entry_radius_m
        self.patrol_entry_ready_since: float | None = None
        self.arm_status: ArmTaskStatus | None = None
        self.latest_scan: LaserScan | None = None
        self.scan_received_at: float | None = None
        self.costmap_snapshots = deque(maxlen=4)
        self.nav2_active_at: float | None = None
        self.nav2_active_ros_ns: int | None = None
        self.sent = False
        self.final_state: str | None = None
        self.final_detail = ""
        self.active_goal_handle = None
        self.basket_watcher: BasketWatcher | None = None
        arm_qos = QoSProfile(depth=1)
        arm_qos.reliability = ReliabilityPolicy.RELIABLE
        arm_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            ArmTaskStatus, "/arm/task_status", self._arm_callback, arm_qos
        )
        # pointcloud_to_laserscan publishes SensorDataQoS (best effort). A
        # default reliable subscription is DDS-incompatible and silently sees
        # no scan on the real Go2.
        self.create_subscription(
            LaserScan,
            "/scan",
            self._scan_callback,
            qos_profile_sensor_data,
        )
        # Nav2 can expose its action servers just before the newly activated
        # costmap has published a usable grid. Keep only arrival-stamped
        # snapshots so the first route check can require fresh post-activation
        # data at the robot's current map cell.
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._costmap_callback, 10
        )
        self.pause_client = self.create_client(
            Trigger, "/return_navigation/confirm_explorer_idle"
        )
        self.path_client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.navigate_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.backup_client = ActionClient(self, BackUp, "/backup")
        self.lifecycle_clients = {
            name: self.create_client(GetState, f"/{name}/get_state")
            for name in (
                "planner_server",
                "controller_server",
                "behavior_server",
                "bt_navigator",
                "waypoint_follower",
                "velocity_smoother",
                "smoother_server",
            )
        }
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(NavPath, "/plan", self._plan_callback, 10)
        self.create_timer(0.20, self._boundary_watchdog)
        # 仅用于在 Nav2 取消/退出确认后毫秒级发送 STOPMOVE (API 1003)，严禁发布 MOVE
        self._sport_stop_pub = (
            self.create_publisher(UnitreeSportRequest, "/api/sport/request", 10)
            if UnitreeSportRequest is not None
            else None
        )
        self._latest_sport_state = None
        self._latest_sport_state_at = 0.0
        if UnitreeSportModeState is not None:
            self.create_subscription(
                UnitreeSportModeState,
                "/lf/sportmodestate",
                self._sport_state_callback,
                10,
            )

    def _sport_state_callback(self, msg) -> None:
        self._latest_sport_state = msg
        self._latest_sport_state_at = time.monotonic()

    def instant_stop_until_stationary(self, timeout_s: float = 1.8) -> bool:
        """取消 Nav2 后在同一进程内执行停稳；RL 后端发 /cmd_vel=0 并核验桥接遥测速度归零。"""
        import os as _os
        if _os.environ.get("GO2_MOTION_BACKEND", "").strip().lower() == "rl":
            from geometry_msgs.msg import Twist as _Twist
            from pathlib import Path as _Path

            if not hasattr(self, "_rl_stop_pub") or self._rl_stop_pub is None:
                self._rl_stop_pub = self.create_publisher(_Twist, "/cmd_vel", 10)
            state_path = _Path(
                _os.environ.get("GO2_RL_BRIDGE_STATE_FILE", "/tmp/go2_rl_bridge_state.json")
            )
            zero = _Twist()
            deadline = time.monotonic() + max(0.8, float(timeout_s))
            steady_since = 0.0
            while time.monotonic() < deadline:
                self._rl_stop_pub.publish(zero)
                rclpy.spin_once(self, timeout_sec=0.05)
                state = None
                if state_path.is_file():
                    try:
                        state = json.loads(state_path.read_text(encoding="utf-8"))
                    except Exception:
                        state = None
                now_m = time.monotonic()
                if rl_bridge_state_is_stationary(state, time.time()):
                    if steady_since == 0.0:
                        steady_since = now_m
                    if now_m - steady_since >= 0.30:
                        return True
                else:
                    steady_since = 0.0
            return False
        if self._sport_stop_pub is None or UnitreeSportRequest is None:
            return False

        def _pub_posture_or_stop(api_id: int, payload: dict[str, float]) -> None:
            req = UnitreeSportRequest()
            req.header.identity.api_id = int(api_id)
            req.parameter = json.dumps(payload, separators=(",", ":"))
            self._sport_stop_pub.publish(req)

        info = lock_legs_then_balance_stand(
            _pub_posture_or_stop,
            lambda: (self._latest_sport_state, time.monotonic() - self._latest_sport_state_at),
            lambda dt: rclpy.spin_once(self, timeout_sec=dt),
            allow_active_brake=False,
            balance_timeout_s=max(0.8, float(timeout_s)),
        )
        return bool(info.get("stationary", False))

    def _plan_callback(self, path: NavPath) -> None:
        """Reject a Nav2 replan that leaves the recorded transport area."""
        if not self.sent or self.final_state is not None:
            return
        if path.header.frame_id != "map" or not path.poses:
            self.final_state = "unsafe_replan"
            self.final_detail = "Nav2 replan has no usable map-frame path"
        else:
            for index, pose in enumerate(path.poses):
                x_m = float(pose.pose.position.x)
                y_m = float(pose.pose.position.y)
                if not self._transport_point_allowed(x_m, y_m):
                    self.final_state = "unsafe_replan"
                    self.final_detail = (
                        "Nav2 replanned outside transport boundary: "
                        f"sample {index}/{len(path.poses)} "
                        f"map=({x_m:.3f},{y_m:.3f})"
                    )
                    break
        if self.final_state == "unsafe_replan":
            self.cancel()
            self.get_logger().error(self.final_detail)

    def _arm_callback(self, message: ArmTaskStatus) -> None:
        self.arm_status = message
        if self.sent and not self.required_arm_ready():
            self.get_logger().error(
                "D1 task state changed during navigation; canceling navigation"
            )
            self.cancel()
            self.final_state = "arm_state_changed"
            self.final_detail = "D1 no longer reports the required carry/empty state"

    def _scan_callback(self, message: LaserScan) -> None:
        self.latest_scan = message
        self.scan_received_at = time.monotonic()

    def _costmap_callback(self, message: OccupancyGrid) -> None:
        self.costmap_snapshots.append(
            (
                time.monotonic(),
                Time.from_msg(message.header.stamp).nanoseconds,
                message,
            )
        )

    def payload_ready(self) -> bool:
        return self.arm_status is not None and (
            self.arm_status.state == ArmTaskStatus.READY_CARRY
            and self.arm_status.payload_state == ArmTaskStatus.PAYLOAD_HELD
            and self.arm_status.canonical_pose == ArmTaskStatus.POSE_CARRY
        )

    def empty_ready(self) -> bool:
        return self.arm_status is not None and (
            self.arm_status.state == ArmTaskStatus.READY_STOWED
            and self.arm_status.payload_state == ArmTaskStatus.PAYLOAD_EMPTY
            and self.arm_status.canonical_pose == ArmTaskStatus.POSE_STOWED
        )

    def piper_ready(self) -> bool:
        now = time.monotonic()
        if now - self._last_piper_check_at >= 0.5:
            self._last_piper_check_at = now
            data = fetch_piper_monitor_state(timeout_s=0.4)
            ok, detail, _ = evaluate_piper_carry_state(data, require_payload=True)
            self._piper_carry_ok = ok
            self._piper_carry_detail = detail
            if not ok and self.sent and self.final_state is None:
                self.final_state = "arm_state_changed"
                self.final_detail = detail
                self.cancel()
                self.get_logger().error(detail)
        return self._piper_carry_ok

    def required_arm_ready(self) -> bool:
        if self.base_only_fixed_arm:
            return True  # Explicit supervised empty mode; arm secured by operator.
        if self.piper_payload_held:
            return self.piper_ready()
        if self.post_drop_empty:
            return self.empty_ready()
        if self.commissioning_no_payload:
            return True
        return self.payload_ready()

    def scan_fresh(self) -> bool:
        return (
            self.count_publishers("/scan") == 1
            and self.scan_received_at is not None
            and time.monotonic() - self.scan_received_at <= 1.5
        )

    def localization_fresh(self) -> bool:
        """A cached TF is not proof that scan-matched localization is live."""
        self.localization_issue = ""
        now_ns = self.get_clock().now().nanoseconds
        for parent, child in (("map", "odom"), ("odom", "base")):
            try:
                transform = self.tf_buffer.lookup_transform(
                    parent,
                    child,
                    Time(),
                    timeout=Duration(seconds=0.05),
                )
            except Exception as error:
                self.localization_issue = f"TF {parent}->{child}: {type(error).__name__}: {error}"
                return False
            stamp = Time.from_msg(transform.header.stamp).nanoseconds
            age_s = (now_ns - stamp) / 1.0e9
            if stamp <= 0 or age_s < -0.5 or age_s > 2.0:
                self.localization_issue = f"TF {parent}->{child} stamp={stamp} age={age_s:.3f}s"
                return False
        return True

    def dependencies_ready(self) -> bool:
        arm_ready = (
            self.base_only_fixed_arm
            or self.piper_payload_held
            or (self.commissioning_no_payload and not self.post_drop_empty)
            or (self.count_publishers("/arm/task_status") > 0)
        )
        return (
            arm_ready
            and self.pause_client.service_is_ready()
            and self.path_client.server_is_ready()
            and self.navigate_client.server_is_ready()
            and (
                not self.adaptive_start_maneuver_enabled
                or self.backup_client.server_is_ready()
            )
            and all(
                client.service_is_ready()
                for client in self.lifecycle_clients.values()
            )
            and self.localization_fresh()
            and self.scan_fresh()
        )

    def nav2_lifecycle_active(self, timeout_s: float) -> bool:
        """Require all motion-critical Nav2 lifecycle nodes to be ACTIVE."""
        deadline = time.monotonic() + timeout_s
        last_states: dict[str, tuple[int, str]] = {}
        while rclpy.ok() and time.monotonic() < deadline:
            all_active = True
            for name, client in self.lifecycle_clients.items():
                future = client.call_async(GetState.Request())
                while (
                    rclpy.ok()
                    and time.monotonic() < deadline
                    and not future.done()
                ):
                    rclpy.spin_once(self, timeout_sec=0.1)
                if not future.done():
                    self.get_logger().error(
                        f"Timed out reading lifecycle state for {name}"
                    )
                    return False
                try:
                    state = future.result().current_state
                except Exception as error:
                    self.get_logger().error(
                        f"Could not read lifecycle state for {name}: {error}"
                    )
                    return False
                state_value = (int(state.id), str(state.label))
                if last_states.get(name) != state_value:
                    self.get_logger().info(
                        f"Nav2 lifecycle {name}: id={state.id} label={state.label}"
                    )
                    last_states[name] = state_value
                if state_value[0] != int(State.PRIMARY_STATE_ACTIVE):
                    all_active = False
            if all_active:
                self.nav2_active_at = time.monotonic()
                self.nav2_active_ros_ns = self.get_clock().now().nanoseconds
                return True
            rclpy.spin_once(self, timeout_sec=0.2)
        self.get_logger().error(
            "Timed out waiting for every Nav2 lifecycle node to become ACTIVE"
        )
        return False

    def settle_navigation_stack(self, duration_s: float) -> bool:
        """Wait for stable post-activation costmap data at the robot start."""
        started = time.monotonic()
        deadline = started + max(duration_s, 5.0)
        last_reason = "waiting for two post-activation costmap updates"
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            if now - started < duration_s:
                continue
            ready, reason = self.start_costmap_ready(now)
            if ready and self.localization_fresh() and self.scan_fresh():
                self.get_logger().info(reason)
                return True
            last_reason = reason
        self.get_logger().error(
            "Nav2 startup handoff refused: " + last_reason
        )
        return False

    def start_costmap_ready(self, now: float | None = None) -> tuple[bool, str]:
        """Require two recent, post-ACTIVE grids with a free start cell."""
        current = time.monotonic() if now is None else now
        active_at = self.nav2_active_at
        active_ros_ns = self.nav2_active_ros_ns
        if active_at is None or active_ros_ns is None:
            return False, "Nav2 lifecycle ACTIVE timestamp is unavailable"
        snapshots = [
            (received_at, stamp_ns, grid)
            for received_at, stamp_ns, grid in self.costmap_snapshots
            if received_at >= active_at and stamp_ns > active_ros_ns
        ]
        if len(snapshots) < 2:
            return False, (
                "waiting for two costmap updates after lifecycle ACTIVE "
                f"(received {len(snapshots)}/2)"
            )
        first_at, first_stamp_ns, first_grid = snapshots[-2]
        latest_at, latest_stamp_ns, latest_grid = snapshots[-1]
        if current - latest_at > 1.5:
            return False, f"global costmap is stale ({current-latest_at:.2f}s old)"
        if latest_at - first_at < 0.8:
            return False, "post-activation costmap updates are not yet time-separated"
        ros_now_ns = self.get_clock().now().nanoseconds
        latest_age_s = (ros_now_ns - latest_stamp_ns) / 1.0e9
        first_age_s = (ros_now_ns - first_stamp_ns) / 1.0e9
        if latest_age_s < -0.5 or latest_age_s > 1.5:
            return False, f"global costmap header stamp is stale or future ({latest_age_s:.2f}s)"
        if first_age_s <= latest_age_s:
            return False, "costmap header stamps did not advance after activation"
        pose = self._map_pose()
        if pose is None:
            return False, "fresh map-to-base pose or /scan is unavailable"
        if any(grid.header.frame_id != "map" for grid in (first_grid, latest_grid)):
            return False, "global costmap frame is not map"
        if not all(math.isfinite(value) for value in pose):
            return False, "current map pose contains a non-finite value"

        def start_cell_cost(grid: OccupancyGrid) -> int | None:
            info = grid.info
            if (info.resolution <= 0.0 or info.width <= 0 or info.height <= 0
                    or not math.isfinite(info.resolution)
                    or not math.isfinite(info.origin.position.x)
                    or not math.isfinite(info.origin.position.y)):
                return None
            x_index = math.floor((pose[0] - info.origin.position.x) / info.resolution)
            y_index = math.floor((pose[1] - info.origin.position.y) / info.resolution)
            if not (0 <= x_index < info.width and 0 <= y_index < info.height):
                return None
            index = y_index * info.width + x_index
            if index >= len(grid.data):
                return None
            return int(grid.data[index])

        old_cost = start_cell_cost(first_grid)
        cost = start_cell_cost(latest_grid)
        if old_cost is None or cost is None:
            return False, "robot start cell is outside or invalid in global costmap"
        # Nav2's OccupancyGrid uses 0..100 and -1 for unknown. Keep the same
        # traversability threshold as the existing read-only costmap check.
        if old_cost < 0 or old_cost >= 65 or cost < 0 or cost >= 65:
            return False, (
                "robot start cell is not traversable in two fresh costmaps "
                f"(cost={old_cost},{cost}; threshold<65)"
            )
        if not self.localization_fresh() or not self.scan_fresh():
            return False, "map localization or /scan became stale during startup handoff"
        return True, (
            "NAV2 START HANDOFF READY: lifecycle ACTIVE; two fresh costmaps "
            f"span={latest_at-first_at:.2f}s; start-cell cost={old_cost},{cost}; "
            "map TF and /scan fresh"
        )

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _sector_clearance(
        self, center_rad: float, half_width_rad: float
    ) -> float | None:
        scan = self.latest_scan
        if scan is None or not scan.ranges or scan.angle_increment <= 0.0:
            return None
        values = []
        for index, raw_range in enumerate(scan.ranges):
            value = usable_scan_range(
                raw_range, float(scan.range_min), float(scan.range_max)
            )
            if value is None:
                continue
            angle = float(scan.angle_min) + index * float(scan.angle_increment)
            error = self._normalize_angle(angle - center_rad)
            if abs(error) <= half_width_rad:
                values.append(value)
        # No valid sample is unknown space, not permission to move.  This is
        # especially important for rear clearance when the active scan topic
        # does not actually provide full 360-degree coverage.
        return min(values) if values else None

    def _target_heading_error(self) -> float | None:
        pose = self._map_pose()
        if pose is None:
            return None
        x_m, y_m, yaw = pose
        target_yaw = math.atan2(self.target[1] - y_m, self.target[0] - x_m)
        return self._normalize_angle(target_yaw - yaw)

    def _map_pose(self) -> tuple[float, float, float] | None:
        if not self.localization_fresh():
            return None
        if not self.scan_fresh():
            age = None if self.scan_received_at is None else time.monotonic()-self.scan_received_at
            self.localization_issue = f"/scan publishers={self.count_publishers('/scan')} age={age}s"
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                "map",
                "base",
                Time(),
                timeout=Duration(seconds=0.25),
            )
        except Exception as error:
            self.localization_issue = f"TF map->base: {type(error).__name__}: {error}"
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return float(translation.x), float(translation.y), yaw

    @staticmethod
    def _point_inside_polygon(
        x_m: float, y_m: float, polygon: list[tuple[float, float]]
    ) -> bool:
        inside = False
        previous = len(polygon) - 1
        for current, (x_i, y_i) in enumerate(polygon):
            x_j, y_j = polygon[previous]
            intersects = (y_i > y_m) != (y_j > y_m) and x_m < (
                (x_j - x_i) * (y_m - y_i) / (y_j - y_i) + x_i
            )
            if intersects:
                inside = not inside
            previous = current
        return inside

    def _transport_point_allowed(self, x_m, y_m):
        if not self.transport_boundary:
            return math.isfinite(x_m) and math.isfinite(y_m)
        # Only empty travel towards the approximate patrol-entry region gets
        # one map-cell tolerance. Loaded/basket-return policy is unchanged.
        margin = (EMPTY_ENTRY_TOLERANCE_M if self.post_drop_empty and
                  self.patrol_entry_radius_m is not None else 0.)
        return within_transport_boundary(x_m,y_m,self.transport_boundary,margin)

    def _boundary_watchdog(self) -> None:
        if not self.sent or self.final_state is not None:
            return
        pose = self._map_pose()
        if pose is None:
            self.final_state = "localization_stale"
            self.final_detail = ("fresh /scan or map->odom/odom->base TF disappeared: "
                                 + getattr(self, 'localization_issue', 'unknown'))
            self.cancel()
            self.get_logger().error(self.final_detail)
            return
        if not self._transport_point_allowed(pose[0], pose[1]):
            self.final_state = "boundary_stop"
            self.final_detail = "robot center left the transport boundary"
            self.cancel()
            self.get_logger().error(self.final_detail)

    def _run_behavior(self, client, goal, label: str, timeout_s: float) -> bool:
        send_future = client.send_goal_async(goal)
        if not spin_until(self, send_future.done, 3.0):
            print(f"Adaptive start refused: {label} was not acknowledged.", flush=True)
            return False
        try:
            handle = send_future.result()
        except Exception as error:
            print(f"Adaptive start {label} error: {error}", flush=True)
            return False
        if not handle.accepted:
            print(f"Adaptive start refused: {label} was rejected.", flush=True)
            return False
        result_future = handle.get_result_async()
        if not spin_until(self, result_future.done, timeout_s):
            handle.cancel_goal_async()
            print(f"Adaptive start refused: {label} timed out.", flush=True)
            return False
        try:
            status = int(result_future.result().status)
        except Exception as error:
            print(f"Adaptive start {label} result error: {error}", flush=True)
            return False
        if status != int(GoalStatus.STATUS_SUCCEEDED):
            print(
                f"Adaptive start {label} ended safely with status {status}.",
                flush=True,
            )
            return False
        print(f"Adaptive start {label} completed.", flush=True)
        return True

    def _fresh_clearances(self) -> dict[str, float] | None:
        if (
            self.scan_received_at is None
            or time.monotonic() - self.scan_received_at > 1.0
        ):
            return None
        sectors = {
            "front": self._sector_clearance(0.0, math.radians(35.0)),
            "left": self._sector_clearance(math.pi / 2.0, math.radians(35.0)),
            "right": self._sector_clearance(-math.pi / 2.0, math.radians(35.0)),
            "rear": self._sector_clearance(math.pi, math.radians(45.0)),
        }
        if any(value is None for value in sectors.values()):
            return None
        return {name: float(value) for name, value in sectors.items()}

    def _wait_for_fresh_clearances(
        self, timeout_s: float
    ) -> dict[str, float] | None:
        """Wait out startup-old pointcloud frames without authorizing motion."""
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            clearances = self._fresh_clearances()
            if clearances is not None:
                return clearances
            rclpy.spin_once(self, timeout_sec=0.1)
        return None

    def adaptive_start_maneuver(self) -> bool:
        """Select one collision-checked start maneuver, or make no movement."""
        if not self.adaptive_start_maneuver_enabled:
            return True
        clearances = self._wait_for_fresh_clearances(8.0)
        if clearances is None:
            print(
                "Adaptive start refused: fresh 360-degree LiDAR clearance is "
                "unavailable.",
                flush=True,
            )
            return False
        print(
            "Adaptive start clearance: "
            + ", ".join(
                f"{name}={value:.2f} m" for name, value in clearances.items()
            ),
            flush=True,
        )
        heading_error = self._target_heading_error()
        if heading_error is None:
            print(
                "Adaptive start refused: map-to-base heading is unavailable.",
                flush=True,
            )
            return False
        decision = choose_start_maneuver(clearances, heading_error)
        heading_text = f"{math.degrees(heading_error):+.1f} deg"
        print(
            f"Adaptive start heading error={heading_text}; decision={decision}",
            flush=True,
        )
        if decision == "none":
            print("Adaptive start: forward sector is clear; no escape needed.", flush=True)
            return True

        if (
            decision == "backup"
            and clearances is not None
            and clearances["rear"] >= REAR_BACKUP_CLEAR_M
        ):
            backup_goal = BackUp.Goal()
            backup_goal.target.x = -0.20
            backup_goal.speed = 0.04
            backup_goal.time_allowance.sec = 10
            return self._run_behavior(
                self.backup_client,
                backup_goal,
                "collision-checked 0.20 m backup",
                12.0,
            )

        print(
            "Adaptive start refused: front is blocked and a short checked "
            "backup is not safe. Reposition Go2 manually, then retry.",
            flush=True,
        )
        return False

    def _goal_pose(self, relax_patrol_heading: bool = False) -> PoseStamped:
        x_m, y_m, yaw_deg = self.target
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x_m
        goal.pose.position.y = y_m
        yaw = math.radians(yaw_deg)
        if relax_patrol_heading:
            start = self._map_pose()
            if start is not None:
                yaw = entry_heading(start, self.target)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def execute_navigation(self, timeout_s: float) -> bool:
        """Validate an initial route, then let Nav2 replan to the map goal."""
        pickup_path = getattr(self, "pickup_watch_result", None)
        if confirmed_target(pickup_path) and self.required_arm_ready() and self._map_pose() is not None:
            self.final_state = "pickup_handoff"
            return True
        if self.basket_zone is not None:
            start_pose = self._map_pose()
            latest_grid = self.costmap_snapshots[-1][2] if self.costmap_snapshots else None
            if start_pose is not None:
                chosen, reason = select_approach_pose(
                    (start_pose[0], start_pose[1]),
                    self.basket_zone,
                    self.target,
                    costmap=latest_grid,
                    point_allowed=self._transport_point_allowed,
                )
                self.target = chosen
                print(
                    f"Basket approach zone target selected ({reason}): "
                    f"map=({chosen[0]:.3f}, {chosen[1]:.3f}, {chosen[2]:.1f}deg) "
                    f"for basket_center=({self.basket_zone.center_x_m:.3f}, {self.basket_zone.center_y_m:.3f})",
                    flush=True,
                )
                in_zone, dist_c, dist_t = within_basket_approach_zone(
                    (start_pose[0], start_pose[1]),
                    (chosen[0], chosen[1]),
                    self.basket_zone,
                )
                if in_zone:
                    self.final_state = "zone_handoff"
                    self.final_detail = (
                        f"already inside basket approach zone before Nav2 start "
                        f"(dist_center={dist_c:.2f}m, dist_target={dist_t:.2f}m)"
                    )
                    print("BASKET ZONE HANDOFF READY: " + self.final_detail, flush=True)
                    return True
        path_goal = ComputePathToPose.Goal()
        # Only empty outbound travel to the coarse patrol entrance may choose
        # its approach heading. Basket docking keeps the calibrated final yaw.
        path_goal.goal = self._goal_pose(
            relax_patrol_heading=(self.post_drop_empty and
                                  self.patrol_entry_radius_m is not None))
        path_goal.planner_id = "GridBased"
        path_goal.use_start = False
        send_future = self.path_client.send_goal_async(path_goal)
        if not spin_until(self, send_future.done, 5.0):
            self.final_state = "failed"
            self.final_detail = "Smac path request was not acknowledged"
            return False
        try:
            path_handle = send_future.result()
        except Exception as error:
            self.final_state = "failed"
            self.final_detail = f"Smac path request failed: {error}"
            return False
        if not path_handle.accepted:
            self.final_state = "rejected"
            self.final_detail = "Smac planner rejected the path request"
            return False
        path_result_future = path_handle.get_result_async()
        if not spin_until(self, path_result_future.done, 10.0):
            path_handle.cancel_goal_async()
            self.final_state = "failed"
            self.final_detail = "Smac path planning timed out"
            return False
        try:
            wrapped_path = path_result_future.result()
        except Exception as error:
            self.final_state = "failed"
            self.final_detail = f"Smac path result failed: {error}"
            return False
        if (
            int(wrapped_path.status) != int(GoalStatus.STATUS_SUCCEEDED)
            or not wrapped_path.result.path.poses
        ):
            self.final_state = "failed"
            self.final_detail = "Smac could not compute a curvature-feasible return path"
            return False
        path = wrapped_path.result.path
        for index, pose in enumerate(path.poses):
            if not self._transport_point_allowed(
                float(pose.pose.position.x),
                float(pose.pose.position.y),
            ):
                self.final_state = "rejected"
                self.final_detail = (
                    "computed Smac path leaves the transport boundary at "
                    f"sample {index}: x={float(pose.pose.position.x):.3f}, "
                    f"y={float(pose.pose.position.y):.3f}"
                )
                return False

        route = profile_route(holonomic_forward_samples(path))
        print(
            "Initial return path: "
            f"length={route.length_m:.2f}m reverse={route.reverse_m:.2f}m "
            f"switches={route.direction_switches} first={route.first_direction}",
            flush=True,
        )
        if route.first_direction == "reverse":
            if not self.scan_fresh():
                self.final_state = "rear_clearance_unavailable"
                self.final_detail = "initial return path reverses, but fresh 360-degree /scan is unavailable"
                return False
            rear = self._sector_clearance(math.pi, math.radians(45.0))
            if not reverse_start_clearance_ok(route, rear, REAR_BACKUP_CLEAR_M):
                self.final_state = "rear_clearance_insufficient"
                self.final_detail = (
                    f"initial return path reverses; rear LiDAR clearance={rear}m "
                    f"requires >= {REAR_BACKUP_CLEAR_M:.2f}m"
                )
                return False
            print(f"Initial reverse start: fresh rear LiDAR clearance={rear:.2f}m", flush=True)

        if not self.required_arm_ready():
            self.final_state = "arm_state_changed" if self.post_drop_empty else "payload_lost"
            self.final_detail = (
                "D1 lost READY_STOWED/PAYLOAD_EMPTY before path execution"
                if self.post_drop_empty else
                "D1 lost READY_CARRY/PAYLOAD_HELD before path execution"
            )
            return False

        navigate_goal = NavigateToPose.Goal()
        # Execute the same goal checked above, not a second heading estimate.
        navigate_goal.pose = path_goal.goal
        follow_future = self.navigate_client.send_goal_async(navigate_goal)
        if not spin_until(self, follow_future.done, 5.0):
            self.final_state = "failed"
            self.final_detail = "Nav2 map goal was not acknowledged"
            return False
        try:
            self.active_goal_handle = follow_future.result()
        except Exception as error:
            self.final_state = "failed"
            self.final_detail = f"Nav2 map goal request failed: {error}"
            return False
        if not self.active_goal_handle.accepted:
            self.active_goal_handle = None
            self.final_state = "rejected"
            self.final_detail = "Nav2 rejected the map goal"
            return False
        self.sent = True
        print(
            f"Nav2 return goal accepted after initial {len(path.poses)}-pose path check; "
            f"goal map x={self.target[0]:.3f}, y={self.target[1]:.3f}, "
            f"yaw={math.degrees(2 * math.atan2(navigate_goal.pose.pose.orientation.z, navigate_goal.pose.pose.orientation.w)):.2f} deg",
            flush=True,
        )
        result_future = self.active_goal_handle.get_result_async()
        handoff_requested = False
        zone_handoff_requested = False
        patrol_handoff_requested = False
        pickup_handoff_requested = False

        def navigation_done_or_visual_ready() -> bool:
            nonlocal handoff_requested, zone_handoff_requested, patrol_handoff_requested, pickup_handoff_requested
            if self.final_state is not None:
                return True
            if result_future.done():
                return True
            if confirmed_target(pickup_path) and self.required_arm_ready() and self._map_pose() is not None:
                pickup_handoff_requested = True
                return True
            if pickup_path and not camera_ready(pickup_path):
                self.final_state = 'camera_lost'
                self.final_detail = 'Target watcher has no fresh RGB-D; canceling entry navigation'
                return True
            if self._patrol_entry_handoff_ready():
                patrol_handoff_requested = True
                return True
            if self.basket_watcher is not None and self.basket_watcher.error is not None:
                self.final_state = "camera_lost"
                self.final_detail = self.basket_watcher.error
                return True
            pose = self._map_pose()
            if self.basket_watcher is not None and pose is not None:
                if self.basket_zone is not None:
                    dist_center = math.hypot(
                        pose[0] - self.basket_zone.center_x_m,
                        pose[1] - self.basket_zone.center_y_m,
                    )
                    if self.basket_watcher.ready(
                        dist_center,
                        0.0,
                        allow_any_approach_heading=True,
                        custom_map_radius_m=self.basket_zone.visual_zone_radius_m,
                    ):
                        handoff_requested = True
                        return True
                else:
                    distance, heading = arrival_error(pose, self.target)
                    if self.basket_watcher.ready(distance, heading):
                        handoff_requested = True
                        return True
            if self._basket_zone_handoff_ready(pose):
                zone_handoff_requested = True
                return True
            return False

        if not spin_until(self, navigation_done_or_visual_ready, timeout_s):
            self.cancel()
            self.final_state = "failed"
            self.final_detail = "Nav2 map goal timed out"
            return False
        if self.final_state is not None:
            self.cancel()
            return False
        if handoff_requested or zone_handoff_requested or patrol_handoff_requested or pickup_handoff_requested:
            if pickup_handoff_requested:
                print("PICKUP SEEN EN ROUTE: canceling Nav2 before visual pickup", flush=True)
            elif patrol_handoff_requested:
                distance, heading = arrival_error(self._map_pose(), self.target)
                print(
                    f"PATROL ENTRY HANDOFF: distance={distance:.3f}m "
                    f"radius={self.patrol_entry_radius_m:.2f}m "
                    f"yaw_error={math.degrees(heading):.1f}deg (not required); "
                    "canceling entry navigation before coverage starts", flush=True,
                )
            elif zone_handoff_requested:
                pose = self._map_pose()
                _, dist_c, dist_t = within_basket_approach_zone(
                    (pose[0], pose[1]), (self.target[0], self.target[1]), self.basket_zone
                ) if pose is not None else (False, math.inf, math.inf)
                print(
                    f"BASKET APPROACH ZONE REACHED: dist_center={dist_c:.2f}m dist_target={dist_t:.2f}m; "
                    "canceling Nav2 cleanly before drift-compensated basket facing & visual docking",
                    flush=True,
                )
            else:
                print(
                    "VISUAL HANDOFF CANDIDATE: " + self.basket_watcher.detail()
                    + "; canceling Nav2 before direct-Sport visual docking",
                    flush=True,
                )
            cancel_future = self.active_goal_handle.cancel_goal_async()
            if not spin_until(self, cancel_future.done, 5.0) or not spin_until(
                self, result_future.done, 5.0
            ):
                self.final_state = "handoff_cancel_failed"
                self.final_detail = "Nav2 goal cancellation was not confirmed"
                return False
            if int(result_future.result().status) not in (
                int(GoalStatus.STATUS_CANCELED),
                int(GoalStatus.STATUS_SUCCEEDED),
            ):
                self.final_state = "handoff_cancel_failed"
                self.final_detail = "Nav2 goal did not finish safely during visual handoff"
                return False
            self.active_goal_handle = None
            stopped = self.instant_stop_until_stationary(timeout_s=1.8)
            print(f"INSTANT STOPMOVE AFTER NAV2 CANCEL: stationary={stopped}", flush=True)
            if pickup_handoff_requested:
                if (not self.required_arm_ready() or self.final_state is not None
                        or self._map_pose() is None):
                    return False
                self.final_state = "pickup_handoff"
                return True
            if patrol_handoff_requested:
                # Confirm fresh location and empty arm AFTER cancellation. A
                # little braking travel is acceptable, but failure is not.
                distance, _ = arrival_error(self._map_pose(), self.target)
                if (self.final_state is not None or not self.required_arm_ready()
                        or distance > self.patrol_entry_radius_m + 0.10):
                    if self.final_state is not None:
                        return False
                    self.final_state = "arrival_unverified"
                    self.final_detail = "patrol handoff lost live arm/localization or left arrival area"
                    return False
                self.final_state = "succeeded"
                self.final_detail = f"coarse patrol entry reached: distance={distance:.3f}m; yaw not required"
                return True
            if zone_handoff_requested:
                self.final_state = "zone_handoff"
                self.final_detail = "Nav2 canceled on basket approach zone entry; ready for closed-loop facing & visual dock"
                return True
            self.final_state = "visual_handoff"
            self.final_detail = "Nav2 canceled after bounded map/RGB-D basket verification"
            return True
        try:
            wrapped = result_future.result()
        except Exception as error:
            self.active_goal_handle = None
            self.final_state = "failed"
            self.final_detail = f"Nav2 map goal result failed: {error}"
            return False
        self.active_goal_handle = None
        if int(wrapped.status) != int(GoalStatus.STATUS_SUCCEEDED):
            if self.final_state is None:
                self.final_state = "failed"
                self.final_detail = (
                    "Nav2 map goal ended with action status "
                    f"{int(wrapped.status)}"
                )
            return False
        # Action success alone does not prove the recorded basket pose was
        # reached. Recheck live localization against the requested endpoint.
        distance, heading = arrival_error(self._map_pose(), self.target)
        if self.patrol_entry_radius_m is not None:
            arrival_verified = distance <= self.patrol_entry_radius_m + 0.10 and self.required_arm_ready()
        else:
            arrival_verified = basket_arrival_verified(
                distance, heading, self.basket_arrival_tolerance_m)
        if not arrival_verified:
            self.final_state = "arrival_unverified"
            self.final_detail = (
                f"NavigateToPose succeeded but final live pose is not verified: "
                f"position_error={distance:.3f}m yaw_error={math.degrees(heading):.1f}deg"
            )
            return False
        self.final_state = "succeeded"
        if self.patrol_entry_radius_m is not None:
            self.final_detail = f"coarse patrol entry reached: distance={distance:.3f}m; yaw not required"
        else:
            self.final_detail = (
                f"map staging reached: position_error={distance:.3f}m "
                f"xy_tolerance={self.basket_arrival_tolerance_m:.3f}m "
                f"yaw_error={math.degrees(heading):.1f}deg; basket visual confirmation still required"
            )
        print("NAV2 ARRIVAL VERIFIED: " + self.final_detail, flush=True)
        return True

    def _basket_zone_handoff_ready(self, pose) -> bool:
        """Exit Nav2 cleanly once Go2 reaches the basket approach ring, avoiding RPP in-place drift."""
        if self.basket_zone is None or pose is None or not self.required_arm_ready():
            self.basket_zone_ready_since = None
            return False
        in_zone, _, _ = within_basket_approach_zone(
            (pose[0], pose[1]), (self.target[0], self.target[1]), self.basket_zone
        )
        if not in_zone:
            self.basket_zone_ready_since = None
            return False
        now = time.monotonic()
        if self.basket_zone_ready_since is None:
            self.basket_zone_ready_since = now
        return now - self.basket_zone_ready_since >= 0.10

    def _patrol_entry_handoff_ready(self) -> bool:
        """Coarse patrol arrival ignores yaw; no change to basket arrival."""
        radius = self.patrol_entry_radius_m
        if radius is None:
            return False
        distance, _ = arrival_error(self._map_pose(), self.target)
        if not self.required_arm_ready() or distance > radius:
            self.patrol_entry_ready_since = None
            return False
        now = time.monotonic()
        if self.patrol_entry_ready_since is None:
            self.patrol_entry_ready_since = now
        return now - self.patrol_entry_ready_since >= 0.30

    def cancel(self) -> None:
        if rclpy.ok() and self.active_goal_handle is not None:
            self.active_goal_handle.cancel_goal_async()


def spin_until(node: Node, predicate, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pickup-watch-result", type=Path,
                        help="current-run vision result; cancel patrol-entry navigation on confirmation")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--preflight-only", action="store_true",
                        help="check Nav2 lifecycle, localization and scan without sending a goal")
    parser.add_argument(
        "--config",
        default=str(Path(__file__).resolve().parent / "config" / "real_mission.local.yaml"),
    )
    parser.add_argument(
        "--transport-boundary",
        default="",
        help="Optional transport polygon JSON; empty or 'none' disables four-point boundary checks.",
    )
    parser.add_argument("--discovery-timeout", type=float, default=45.0)
    parser.add_argument("--result-timeout", type=float, default=240.0)
    parser.add_argument("--settle-time", type=float, default=0.0)
    parser.add_argument(
        "--adaptive-start-maneuver",
        action="store_true",
        help=(
            "allow one collision-checked short backup when front-blocked; "
            "normal return uses the curvature-constrained Smac Hybrid path"
        ),
    )
    parser.add_argument("--goal", choices=("drop", "patrol-entry"), default="drop")
    parser.add_argument("--basket-arrival-tolerance", type=float, default=.25,
                        help="Drop goal only: map XY arrival limit; early visual handoff is unchanged")
    parser.add_argument("--patrol-entry-radius", type=float, default=0.40,
                        help="patrol entry only: coarse handoff radius in metres; no final yaw requirement")
    parser.add_argument(
        "--visual-handoff", action="store_true",
        help="cancel Nav2 near the map goal when front RGB-D verifies the basket; requires an accepted map goal and appropriate payload state",
    )
    parser.add_argument(
        "--commissioning-no-payload",
        action="store_true",
        help="navigate to staging without requiring or claiming a held payload",
    )
    parser.add_argument(
        "--post-drop-empty", action="store_true",
        help="patrol re-entry only: require live D1 READY_STOWED/PAYLOAD_EMPTY throughout navigation",
    )
    parser.add_argument(
        "--commissioning-accept-candidate",
        action="store_true",
        help="allow only the explicitly pending front-basket candidate during attended empty-Go2 commissioning",
    )
    parser.add_argument(
        "--supervised-loaded-candidate",
        action="store_true",
        help=("allow the pending front-basket candidate with a verified held payload "
              "during the explicitly supervised MVP cycle; visual docking remains mandatory"),
    )
    parser.add_argument("--base-only-fixed-arm", action="store_true")
    parser.add_argument(
        "--piper-payload-held",
        action="store_true",
        help="verify live PiPER-L folded carry pose and gripper width via read-only monitor instead of legacy D1 status",
    )
    parser.add_argument(
        "--basket-approach-zone",
        action="store_true",
        help="dynamically approach the nearest free basket-ring pose and exit Nav2 on zone entry for closed-loop facing + visual docking",
    )
    args = parser.parse_args()
    try:
        validated_xy_tolerance(args.basket_arrival_tolerance)
    except ValueError as error:
        parser.error(str(error))
    if args.base_only_fixed_arm and not (args.commissioning_no_payload or args.post_drop_empty):
        parser.error("fixed-arm mode is empty only")
    if args.preflight_only and args.execute:
        parser.error("--preflight-only cannot be combined with --execute")
    if not args.execute and not args.preflight_only:
        parser.error("refusing physical navigation without --execute")
    if args.commissioning_accept_candidate and not args.commissioning_no_payload:
        parser.error("candidate commissioning requires --commissioning-no-payload")
    if args.supervised_loaded_candidate and (
        args.commissioning_no_payload or args.goal != "drop" or not args.visual_handoff
    ):
        parser.error("loaded candidate requires a held-payload drop goal with --visual-handoff")
    if args.commissioning_accept_candidate and args.supervised_loaded_candidate:
        parser.error("choose exactly one candidate override")
    if args.post_drop_empty and (args.commissioning_no_payload or args.goal != "patrol-entry"):
        parser.error("--post-drop-empty requires --goal patrol-entry without commissioning mode")
    if args.visual_handoff and args.goal != "drop":
        parser.error("visual handoff is only valid for the basket drop goal")
    if (
        args.discovery_timeout <= 0.0
        or args.result_timeout <= 0.0
        or args.settle_time < 0.0
        or not math.isfinite(args.patrol_entry_radius)
        or not 0.10 <= args.patrol_entry_radius <= 0.60
    ):
        parser.error("timeouts must be positive; patrol entry radius must be finite and within 0.10..0.60 m")
    return args


def main() -> int:
    args = parse_args()
    try:
        config_doc = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
        target = load_goal_pose(
            Path(args.config), args.goal,
            args.commissioning_accept_candidate or args.supervised_loaded_candidate,
        )
        basket_zone = (
            load_basket_zone_config(config_doc, target)
            if args.basket_approach_zone and args.goal == "drop"
            else None
        )
        boundary_arg = str(args.transport_boundary or "").strip()
        transport_boundary = (
            load_transport_boundary(Path(boundary_arg))
            if boundary_arg and boundary_arg.lower() != "none"
            else []
        )
    except (
        OSError,
        KeyError,
        TypeError,
        ValueError,
        json.JSONDecodeError,
        yaml.YAMLError,
    ) as error:
        print(f"Invalid mission configuration: {error}", flush=True)
        return 2

    rclpy.init()
    node = PayloadReturnClient(
        target,
        args.commissioning_no_payload,
        args.adaptive_start_maneuver,
        transport_boundary,
        args.post_drop_empty,
        args.patrol_entry_radius if args.goal == "patrol-entry" else None,
        args.base_only_fixed_arm,
        args.basket_arrival_tolerance,
        args.piper_payload_held,
        basket_zone,
    )
    if args.pickup_watch_result and not (args.post_drop_empty and args.goal == "patrol-entry"):
        node.destroy_node()
        rclpy.shutdown()
        print("pickup watch is only allowed on empty patrol-entry navigation", flush=True)
        return 2
    node.pickup_watch_result = args.pickup_watch_result
    try:
        print(
            "Waiting for arm/carry state, map localization, bounded navigation "
            "gateway, planner and NavigateToPose actions...",
            flush=True,
        )
        if not spin_until(
            node,
            lambda: node.dependencies_ready()
            and (
                args.base_only_fixed_arm
                or args.commissioning_no_payload
                or args.piper_payload_held
                or node.arm_status is not None
            ),
            args.discovery_timeout,
        ):
            print("Return dependencies were not discovered in time.", flush=True)
            return 3
        if not node.nav2_lifecycle_active(args.discovery_timeout):
            print(
                "Return refused: planner/controller/BT navigator did not all "
                "reach lifecycle ACTIVE.",
                flush=True,
            )
            return 3
        if not node.settle_navigation_stack(args.settle_time):
            print(
                "Return refused: fresh post-ACTIVE global costmaps, a traversable "
                "robot start cell, fresh map TF and /scan were not all verified. "
                "No path or motion goal was sent.",
                flush=True,
            )
            return 3
        if args.preflight_only:
            print("RETURN NAV PREFLIGHT READY: actions/lifecycle/fresh costmap/start cell/localization/scan active; no motion requested", flush=True)
            return 0
        if args.goal != "drop" and not (args.commissioning_no_payload or args.post_drop_empty):
            print("Patrol entry requires empty-after-drop or commissioning mode.", flush=True)
            return 4
        if args.post_drop_empty and not args.base_only_fixed_arm and not node.empty_ready():
            print("Refusing patrol re-entry: D1 is not READY_STOWED/PAYLOAD_EMPTY.", flush=True)
            return 4
        if not args.commissioning_no_payload and not args.post_drop_empty and not node.required_arm_ready():
            print(
                "Refusing return: arm is not in verified held-carry state.",
                flush=True,
            )
            return 4
        if args.visual_handoff:
            watcher_cfg = (
                HandoffConfig(
                    map_radius_m=basket_zone.visual_zone_radius_m,
                    full_max_depth_m=0.90,
                )
                if basket_zone is not None
                else None
            )
            node.basket_watcher = BasketWatcher(config=watcher_cfg)
            try:
                node.basket_watcher.start()
            except (OSError, RuntimeError, ValueError) as error:
                print(f"Return refused: front RGB-D is unavailable: {error}", flush=True)
                return 4
        if not confirmed_target(node.pickup_watch_result) and not node.adaptive_start_maneuver():
            return 4
        if args.post_drop_empty and not args.base_only_fixed_arm and not node.empty_ready():
            print("Refusing patrol re-entry: D1 empty state changed after the start maneuver.", flush=True)
            return 4
        if not args.commissioning_no_payload and not args.post_drop_empty and not node.required_arm_ready():
            print(
                "Refusing return after the start maneuver: arm no longer reports verified held-carry state.",
                flush=True,
            )
            return 4
        if not node.execute_navigation(args.result_timeout):
            print(
                f"Payload return failed: {node.final_state}: {node.final_detail}",
                flush=True,
            )
            return 6
        if node.final_state == "visual_handoff":
            print("VISUAL HANDOFF READY: Nav2 goal canceled; stop its bridge before starting visual Sport", flush=True)
            return 10
        if node.final_state == "zone_handoff":
            print("BASKET ZONE HANDOFF READY: Nav2 goal canceled on approach zone entry; stop bridge before closed-loop basket facing", flush=True)
            return 11
        if node.final_state == "pickup_handoff":
            print("PICKUP HANDOFF READY: entry navigation canceled; stop bridge before visual motion", flush=True)
            return 0
        if node.final_state != "succeeded" or (
            args.post_drop_empty and not args.base_only_fixed_arm and not node.empty_ready()
        ) or (
            not args.commissioning_no_payload and not args.post_drop_empty and not node.required_arm_ready()
        ):
            print(
                f"Payload return failed: {node.final_state}: {node.final_detail}",
                flush=True,
            )
            return 6
        if args.goal == "patrol-entry" and args.post_drop_empty:
            print("PATROL ENTRY READY [REAL DROP]: D1 remains STOWED/EMPTY.", flush=True)
        elif args.goal == "patrol-entry":
            print(
                "PATROL ENTRY READY [COMMISSIONING NO-PAYLOAD]: Nav2 reached "
                "the entry within its goal tolerance; search-area patrol may start.",
                flush=True,
            )
        elif args.commissioning_no_payload:
            print(
                "DROP STAGING READY [COMMISSIONING NO-PAYLOAD]: Go2 reached the "
                "fixed basket pose. No object was claimed and release is disabled.",
                flush=True,
            )
        else:
            print(
                "DROP STAGING READY: Go2 reached the fixed basket pose and D1 still "
                "reports the payload held. Automatic gripper release remains disabled.",
                flush=True,
            )
        return 0
    except KeyboardInterrupt:
        if rclpy.ok():
            node.cancel()
        return 130
    finally:
        if node.basket_watcher is not None:
            node.basket_watcher.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
