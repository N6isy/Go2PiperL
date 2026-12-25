#!/usr/bin/env python3
"""Ask Nav2 for a map path from a saved patrol point; never request motion."""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from transport_boundary_policy import within_transport_boundary, EMPTY_ENTRY_TOLERANCE_M


ROOT = Path(__file__).resolve().parent


def inside_polygon(x: float, y: float, points: list[list[float]]) -> bool:
    inside = False
    previous = len(points) - 1
    for index, (xi, yi) in enumerate(points):
        xj, yj = points[previous]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        previous = index
    return inside


def pose(node: Node, x: float, y: float, yaw_deg: float) -> PoseStamped:
    result = PoseStamped()
    result.header.frame_id = "map"
    result.header.stamp = node.get_clock().now().to_msg()
    result.pose.position.x = x
    result.pose.position.y = y
    yaw = math.radians(yaw_deg)
    result.pose.orientation.z = math.sin(yaw / 2.0)
    result.pose.orientation.w = math.cos(yaw / 2.0)
    return result


def await_future(node: Node, future, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    return future.done()


def _is_unoriented_2d_path(samples) -> bool:
    if len(samples) < 2:
        return False
    return all(
        abs(float(s.pose.orientation.x)) < 1e-6
        and abs(float(s.pose.orientation.y)) < 1e-6
        and abs(float(s.pose.orientation.z)) < 1e-6
        and abs(abs(float(s.pose.orientation.w)) - 1.0) < 1e-6
        for s in samples[:-1]
    )


def reverse_segments(samples, *, minimum_step_m: float = 0.005) -> list[tuple[int, float]]:
    """Return path segments travelling against the orientation at their start."""
    if _is_unoriented_2d_path(samples):
        return []
    reversed_steps = []
    for index, (a, b) in enumerate(zip(samples, samples[1:])):
        dx = b.pose.position.x - a.pose.position.x
        dy = b.pose.position.y - a.pose.position.y
        distance = math.hypot(dx, dy)
        if distance < minimum_step_m:
            continue
        q = a.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        alignment = (dx * math.cos(yaw) + dy * math.sin(yaw)) / distance
        if alignment < -0.2:
            reversed_steps.append((index, alignment))
    return reversed_steps


def direction_stats(samples, *, minimum_step_m: float = 0.005) -> tuple[float, int, str]:
    """Measure reverse travel and direction changes from a Nav2 path."""
    if _is_unoriented_2d_path(samples):
        has_motion = any(
            math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y) >= minimum_step_m
            for a, b in zip(samples, samples[1:])
        )
        return 0.0, 0, ("forward" if has_motion else "unknown")
    reverse_m = 0.0
    switches = 0
    previous = 0
    first = "unknown"
    for a, b in zip(samples, samples[1:]):
        dx = b.pose.position.x - a.pose.position.x
        dy = b.pose.position.y - a.pose.position.y
        distance = math.hypot(dx, dy)
        if distance < minimum_step_m:
            continue
        q = a.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        alignment = (dx * math.cos(yaw) + dy * math.sin(yaw)) / distance
        direction = -1 if alignment < -0.2 else 1 if alignment > 0.2 else 0
        if direction == 0:
            continue
        if first == "unknown":
            first = "reverse" if direction < 0 else "forward"
        if previous and direction != previous:
            switches += 1
        if direction < 0:
            reverse_m += distance
        previous = direction
    return reverse_m, switches, first


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "real_mission.local.yaml")
    parser.add_argument(
        "--boundary",
        type=Path,
        default=None,
        help="Optional transport polygon JSON; omit to allow full-map lab navigation without a four-point fence",
    )
    parser.add_argument("--boundary-tolerance", type=float, default=0.,
                        help="explicit empty-entry check only: maximum one 5 cm map cell")
    parser.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"))
    parser.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                        help="test an alternate map goal without changing the mission config")
    parser.add_argument("--require-forward", action="store_true",
                        help="reject a path containing reverse-oriented segments")
    args = parser.parse_args()
    if not math.isfinite(args.boundary_tolerance) or not 0<=args.boundary_tolerance<=EMPTY_ENTRY_TOLERANCE_M:
        parser.error('boundary tolerance must be between 0 and 0.05 m')
    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    goal_config = config["drop_zone"]["staging_pose"]
    if goal_config["frame_id"] != "map":
        raise ValueError("candidate goal must be in map")
    start_config = config["patrol"]["entry_pose"]
    start = args.start or [start_config["x_m"], start_config["y_m"], start_config["yaw_deg"]]
    goal = args.goal or [goal_config["x_m"], goal_config["y_m"], goal_config["yaw_deg"]]
    boundary = (
        json.loads(args.boundary.read_text(encoding="utf-8"))["points"]
        if args.boundary is not None and str(args.boundary).strip().lower() not in ("", "none")
        else None
    )
    for name, values in (("start", start), ("goal", goal)):
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError(f"{name} contains non-finite coordinates")
        if boundary is not None and not within_transport_boundary(float(values[0]), float(values[1]), boundary,args.boundary_tolerance):
            raise ValueError(f"{name} lies outside transport boundary")

    rclpy.init()
    node = Node("return_plan_only_client")
    client = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    try:
        if not client.wait_for_server(timeout_sec=20.0):
            print("PLAN ONLY FAILED: planner server unavailable", flush=True)
            return 2
        request = ComputePathToPose.Goal()
        request.start = pose(node, *map(float, start))
        request.goal = pose(node, *map(float, goal))
        request.use_start = True
        request.planner_id = "GridBased"
        sent = client.send_goal_async(request)
        if not await_future(node, sent, 5.0) or not sent.result().accepted:
            print("PLAN ONLY FAILED: request not accepted", flush=True)
            return 2
        handle = sent.result()
        completed = handle.get_result_async()
        if not await_future(node, completed, 20.0):
            handle.cancel_goal_async()
            print("PLAN ONLY FAILED: planner timed out", flush=True)
            return 2
        wrapped = completed.result()
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not wrapped.result.path.poses:
            err_code = getattr(wrapped.result, "error_code", "n/a")
            print(f"PLAN ONLY FAILED: status={wrapped.status} error={err_code}", flush=True)
            return 2
        samples = wrapped.result.path.poses
        path_bounds = (
            min(sample.pose.position.x for sample in samples),
            max(sample.pose.position.x for sample in samples),
            min(sample.pose.position.y for sample in samples),
            max(sample.pose.position.y for sample in samples),
        )
        if boundary is not None:
            for index, sample in enumerate(samples):
                x = sample.pose.position.x
                y = sample.pose.position.y
                if not within_transport_boundary(x, y, boundary,args.boundary_tolerance):
                    print(f"PLAN ONLY REJECTED: sample {index} outside transport boundary "
                          f"({x:.3f}, {y:.3f}); bounds={path_bounds}; no motion requested", flush=True)
                    return 2
        length = sum(math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y)
                     for a, b in zip(samples, samples[1:]))
        backwards = reverse_segments(samples)
        reverse_m, switches, first_direction = direction_stats(samples)
        if args.require_forward and backwards:
            print(f"PLAN ONLY REJECTED: {len(backwards)} reverse segments; "
                  f"first={backwards[0]}; no motion requested", flush=True)
            return 2
        direction = "forward-only" if not backwards else f"{len(backwards)} reverse segments"
        direct = math.hypot(float(goal[0]) - float(start[0]),
                            float(goal[1]) - float(start[1]))
        ratio = length / direct if direct > 0.05 else float("nan")
        print(f"PLAN ONLY PASS: {len(samples)} samples, {length:.2f} m, {direction}; "
              f"start={start}; goal={goal}; no motion requested", flush=True)
        print(f"PATH BOUNDS: x=[{path_bounds[0]:.3f},{path_bounds[1]:.3f}] "
              f"y=[{path_bounds[2]:.3f},{path_bounds[3]:.3f}]", flush=True)
        print(f"DIRECTION: first={first_direction}, reverse={reverse_m:.2f} m, "
              f"direction_switches={switches}", flush=True)
        if math.isfinite(ratio) and ratio > 2.0:
            print(f"PLAN ONLY WARNING: path is {ratio:.2f}x the {direct:.2f} m straight-line "
                  "distance; do not treat geometric pass as approval for live travel", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
