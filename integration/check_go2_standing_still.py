#!/usr/bin/env python3
"""Read-only, fail-closed Go2 stand/still check before a fixed front drop."""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_go.msg import SportModeState


def stationary_balance_state(state: SportModeState) -> bool:
    velocity = list(state.velocity)
    return (
        int(state.mode) == 1
        and int(state.error_code) == 0
        and len(velocity) >= 3
        and all(math.isfinite(float(value)) for value in velocity[:3])
        and math.isfinite(float(state.yaw_speed))
        and abs(float(velocity[0])) <= 0.02
        and abs(float(velocity[1])) <= 0.02
        and abs(float(velocity[2])) <= 0.05
        and abs(float(state.yaw_speed)) <= 0.05
    )


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("go2_fixed_drop_stillness_check")
    latest = None
    received_at = 0.0

    def callback(message: SportModeState) -> None:
        nonlocal latest, received_at
        latest = message
        received_at = time.monotonic()

    subscription = node.create_subscription(
        SportModeState, "/lf/sportmodestate", callback, qos_profile_sensor_data
    )
    try:
        deadline = time.monotonic() + 6.0
        steady_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.10)
            now = time.monotonic()
            fresh = latest is not None and now - received_at <= 0.5
            if fresh and stationary_balance_state(latest):
                if steady_since is None:
                    steady_since = now
                if now - steady_since >= 2.0:
                    print("GO2 STANDING STILL VERIFIED: 2 s fresh balance feedback; no command sent", flush=True)
                    return 0
            else:
                steady_since = None
        print("GO2 STANDING STILL NOT VERIFIED: fixed drop refused", flush=True)
        return 2
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
