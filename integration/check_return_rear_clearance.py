#!/usr/bin/env python3
"""Read-only check of the fresh rear /scan sector before reverse-start return."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from return_maneuver_policy import usable_scan_range


def rear_clearance(scan: LaserScan) -> float | None:
    values = []
    for index, raw in enumerate(scan.ranges):
        angle = float(scan.angle_min) + index * float(scan.angle_increment)
        error = math.atan2(math.sin(angle - math.pi), math.cos(angle - math.pi))
        if abs(error) > math.radians(45.0):
            continue
        value = usable_scan_range(raw, float(scan.range_min), float(scan.range_max))
        if value is not None:
            values.append(value)
    return min(values) if values else None


def main() -> int:
    rclpy.init()
    node = Node("read_only_return_rear_clearance")
    latest = None
    received_at = 0.0

    def on_scan(message):
        nonlocal latest, received_at
        latest = message
        received_at = time.monotonic()

    node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (latest is not None and node.count_publishers("/scan") == 1
                    and time.monotonic() - received_at < 0.5):
                clearance = rear_clearance(latest)
                if clearance is not None:
                    print(f"REAR SCAN: clearance={clearance:.2f}m; "
                          "read-only current-position check, not full-route clearance", flush=True)
                    return 0
        print("REAR SCAN UNAVAILABLE: no single fresh /scan or no valid rear samples", flush=True)
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
