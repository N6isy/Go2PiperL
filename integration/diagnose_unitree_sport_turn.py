#!/usr/bin/env python3
"""Run a short, bounded direct Unitree Sport API move and measure the response."""

from __future__ import annotations

import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState


MOVE_API_ID = 1008
STOPMOVE_API_ID = 1003


def yaw_from_unitree_quaternion(values) -> float:
    w, x, y, z = (float(value) for value in values)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def angle_delta(end: float, start: float) -> float:
    return math.atan2(math.sin(end - start), math.cos(end - start))


class DirectSportTurn(Node):
    def __init__(self) -> None:
        super().__init__("direct_unitree_sport_turn_diagnostic")
        self.publisher = self.create_publisher(Request, "/api/sport/request", 10)
        self.subscription = self.create_subscription(
            SportModeState, "/lf/sportmodestate", self._state_callback, 10
        )
        self.latest_state = None
        self.observed_yaw_speeds: list[float] = []
        self.move_reply_codes: dict[int, int] = {}
        self.move_request_ids: set[int] = set()
        self.latest_state_received = 0.0
        self.create_subscription(
            Response, "/api/sport/response", self._response_callback, qos_profile_sensor_data
        )

    def _response_callback(self, response: Response) -> None:
        if (int(response.header.identity.api_id) == MOVE_API_ID
                and int(response.header.identity.id) in self.move_request_ids):
            code = int(response.header.status.code)
            self.move_reply_codes[code] = self.move_reply_codes.get(code, 0) + 1

    def _state_callback(self, state: SportModeState) -> None:
        self.latest_state = state
        self.latest_state_received = time.monotonic()
        self.observed_yaw_speeds.append(float(state.yaw_speed))

    def publish_request(self, api_id: int, payload: dict) -> None:
        request = Request()
        request.header.identity.id = time.monotonic_ns()
        request.header.identity.api_id = api_id
        if api_id == MOVE_API_ID:
            self.move_request_ids.add(request.header.identity.id)
        request.parameter = json.dumps(payload, separators=(",", ":"))
        self.publisher.publish(request)

    def move(self, forward_speed: float, yaw_rate: float) -> None:
        self.publish_request(
            MOVE_API_ID, {"x": forward_speed, "y": 0.0, "z": yaw_rate}
        )

    def stop(self) -> None:
        for _ in range(5):
            self.publish_request(STOPMOVE_API_ID, {})
            rclpy.spin_once(self, timeout_sec=0.04)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm", default="")
    parser.add_argument("--forward-speed", type=float, default=0.0)
    parser.add_argument("--yaw-rate", type=float, default=-0.20)
    parser.add_argument("--duration", type=float, default=1.0)
    args = parser.parse_args()
    if not args.execute:
        parser.error("refusing to move without explicit --execute")
    if not 0.0 <= args.forward_speed <= 0.10:
        parser.error("--forward-speed must be in 0.0..0.10 m/s")
    if args.forward_speed > 0.04 and args.confirm != "GO2_ATTENDED":
        parser.error("forward diagnostic above 0.04 m/s requires --confirm GO2_ATTENDED")
    if args.yaw_rate != 0.0 and not 0.10 <= abs(args.yaw_rate) <= 0.30:
        parser.error("absolute --yaw-rate must be zero or in 0.10..0.30 rad/s")
    if args.forward_speed == 0.0 and args.yaw_rate == 0.0:
        parser.error("at least one commanded velocity must be non-zero")
    if not 0.5 <= args.duration <= 6.0:
        parser.error("--duration must be in 0.5..6.0 seconds")

    rclpy.init()
    node = DirectSportTurn()
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and (
            node.latest_state is None or node.publisher.get_subscription_count() < 1
        ):
            rclpy.spin_once(node, timeout_sec=0.10)
        if node.latest_state is None:
            print("ERROR: /lf/sportmodestate was not received.")
            return 3
        if node.publisher.get_subscription_count() < 1:
            print("ERROR: Unitree /api/sport/request subscriber was not discovered.")
            return 3

        start_yaw = yaw_from_unitree_quaternion(node.latest_state.imu_state.quaternion)
        start_x = float(node.latest_state.position[0])
        start_y = float(node.latest_state.position[1])
        print(
            "Direct Sport API test: forward=%+.2f m/s yaw_rate=%+.2f rad/s "
            "for %.1f s; keep E-stop ready."
            % (args.forward_speed, args.yaw_rate, args.duration)
        )
        for remaining in (3, 2, 1):
            print(remaining, flush=True)
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)

        if time.monotonic() - node.latest_state_received > 0.5:
            print("ERROR: stale Sport feedback; no MOVE sent.")
            return 3
        start_yaw = yaw_from_unitree_quaternion(node.latest_state.imu_state.quaternion)
        start_x = float(node.latest_state.position[0])
        start_y = float(node.latest_state.position[1])
        node.observed_yaw_speeds.clear()
        end = time.monotonic() + args.duration
        next_send = time.monotonic()
        while time.monotonic() < end:
            now = time.monotonic()
            if now - node.latest_state_received > 0.5:
                print("ERROR: Sport feedback lost; stopping.")
                return 3
            if now >= next_send:
                node.move(args.forward_speed, args.yaw_rate)
                next_send = now + 0.05
            # spin_once can return immediately on a ready callback. It is not
            # a rate limiter; gate sends explicitly to match the visual gateway.
            rclpy.spin_once(node, timeout_sec=min(0.01, max(0.0, end - now)))
        node.stop()
        settle = time.monotonic() + 0.5
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=0.05)

        end_yaw = yaw_from_unitree_quaternion(node.latest_state.imu_state.quaternion)
        yaw_change_deg = math.degrees(angle_delta(end_yaw, start_yaw))
        dx = float(node.latest_state.position[0]) - start_x
        dy = float(node.latest_state.position[1]) - start_y
        forward_change = math.cos(start_yaw) * dx + math.sin(start_yaw) * dy
        cross_track = -math.sin(start_yaw) * dx + math.cos(start_yaw) * dy
        peak = max(node.observed_yaw_speeds, key=abs, default=0.0)
        print(f"measured forward change={forward_change:+.3f} m")
        print(f"measured cross-track change={cross_track:+.3f} m")
        print(f"measured yaw change={yaw_change_deg:+.1f} deg")
        print(f"measured peak yaw speed={peak:+.3f} rad/s")
        print(f"Sent MOVE requests={len(node.move_request_ids)}; own correlated reply codes={node.move_reply_codes}")
        if args.forward_speed > 0.0 and forward_change < 0.02:
            print("RESULT: commanded forward Sport MOVE produced less than 0.02 m measured progress.")
            return 4
        if (
            args.forward_speed == 0.0
            and abs(yaw_change_deg) < 2.0
            and abs(peak) < 0.05
        ):
            print("RESULT: MOVE reached DDS, but the robot did not execute it.")
            return 4
        print("RESULT: direct Unitree Sport MOVE executed.")
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
