#!/usr/bin/env python3
"""Read-only connectivity check for the active Nav2 global costmap."""

from __future__ import annotations

import argparse
from collections import deque
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener


class CostmapDiagnostic(Node):
    def __init__(self) -> None:
        super().__init__("diagnose_return_costmap")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.grid: OccupancyGrid | None = None
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._grid_callback, qos
        )
        self.tf_buffer = Buffer(cache_time=Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _grid_callback(self, message: OccupancyGrid) -> None:
        self.grid = message


def cell_for(grid: OccupancyGrid, x_m: float, y_m: float) -> tuple[int, int]:
    info = grid.info
    return (
        int(math.floor((x_m - info.origin.position.x) / info.resolution)),
        int(math.floor((y_m - info.origin.position.y) / info.resolution)),
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goal-x", type=float, required=True)
    parser.add_argument("--goal-y", type=float, required=True)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    rclpy.init()
    node = CostmapDiagnostic()
    try:
        deadline = time.monotonic() + args.timeout
        transform = None
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = node.tf_buffer.lookup_transform(
                    "map", "base", rclpy.time.Time(), timeout=Duration(seconds=0.05)
                )
            except Exception:
                transform = None
            if node.grid is not None and transform is not None:
                break
        if node.grid is None or transform is None:
            print("diagnostic unavailable: global costmap or map->base TF missing")
            return 2

        grid = node.grid
        width, height = int(grid.info.width), int(grid.info.height)
        start_xy = (
            float(transform.transform.translation.x),
            float(transform.transform.translation.y),
        )
        start = cell_for(grid, *start_xy)
        goal = cell_for(grid, args.goal_x, args.goal_y)
        data = list(grid.data)

        def inside(cell: tuple[int, int]) -> bool:
            return 0 <= cell[0] < width and 0 <= cell[1] < height

        def value(cell: tuple[int, int]) -> int | None:
            if not inside(cell):
                return None
            return int(data[cell[1] * width + cell[0]])

        def traversable(cell: tuple[int, int]) -> bool:
            cost = value(cell)
            return cost is not None and 0 <= cost < 65

        reached = False
        visited: set[tuple[int, int]] = set()
        if traversable(start):
            queue = deque([start])
            visited.add(start)
            while queue:
                current = queue.popleft()
                if current == goal:
                    reached = True
                    break
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    neighbor = (current[0] + dx, current[1] + dy)
                    if neighbor not in visited and traversable(neighbor):
                        visited.add(neighbor)
                        queue.append(neighbor)

        print(
            "costmap frame=%s size=%dx%d resolution=%.3f origin=(%.3f,%.3f)"
            % (
                grid.header.frame_id,
                width,
                height,
                grid.info.resolution,
                grid.info.origin.position.x,
                grid.info.origin.position.y,
            )
        )
        print(
            "start map=(%.3f,%.3f) cell=%s cost=%s traversable=%s"
            % (start_xy[0], start_xy[1], start, value(start), traversable(start))
        )
        print(
            "goal  map=(%.3f,%.3f) cell=%s cost=%s traversable=%s"
            % (args.goal_x, args.goal_y, goal, value(goal), traversable(goal))
        )
        print(
            "four-connected path=%s reachable_cells=%d"
            % ("yes" if reached else "no", len(visited))
        )
        return 0 if reached else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
