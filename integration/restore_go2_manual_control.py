#!/usr/bin/env python3
"""Restore the Go2 handheld-control feel by explicitly disabling FreeAvoid."""

from __future__ import annotations

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request


FREE_AVOID_API_ID = 2048


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm", required=True)
    # Wi-Fi DDS discovery on the physical Go2 has occasionally taken longer
    # than five seconds after a fresh navigation launch. Waiting is motionless
    # and safer than bypassing the subscriber check.
    parser.add_argument("--discovery-timeout", type=float, default=20.0)
    args = parser.parse_args()
    if args.confirm != "GO2_ATTENDED":
        parser.error(
            "refusing to change the persistent Go2 mode without "
            "--confirm GO2_ATTENDED"
        )
    if args.discovery_timeout <= 0.0:
        parser.error("--discovery-timeout must be positive")
    return args


class ManualControlRestorer(Node):
    def __init__(self) -> None:
        super().__init__("restore_go2_manual_control")
        self.publisher = self.create_publisher(Request, "/api/sport/request", 10)

    def restore(self, discovery_timeout: float) -> None:
        deadline = time.monotonic() + discovery_timeout
        while self.publisher.get_subscription_count() < 1:
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "no Unitree Sport subscriber on /api/sport/request; "
                    "FreeAvoid was not changed"
                )
            rclpy.spin_once(self, timeout_sec=0.1)

        request = Request()
        request.header.identity.api_id = FREE_AVOID_API_ID
        request.parameter = json.dumps({"data": False}, separators=(",", ":"))
        # Repeat only the idempotent mode request.  No MOVE, STOPMOVE, posture,
        # or velocity command is ever emitted by this utility.
        for _ in range(3):
            self.publisher.publish(request)
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(0.1)


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = ManualControlRestorer()
    try:
        node.restore(args.discovery_timeout)
        print(
            "Go2 FreeAvoid OFF requested three times; no motion or posture "
            "command was sent. Verify handheld response while attending the robot."
        )
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
