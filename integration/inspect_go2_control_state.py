#!/usr/bin/env python3
"""Read-only Unitree RPC audit. No motion, mode selection or switch setters."""
import json
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request, Response

# IDs checked against the vendored official SDK. Service names matter:
# e.g. robot_state/1003 is ServiceList, NOT sport/1003 (StopMove).
QUERIES = {
    "motion_switcher": (1001, "CheckMode"),
    "obstacles_avoid": (1002, "SwitchGet"),
    "robot_state": (1003, "ServiceList"),
}


def main():
    rclpy.init()
    node = rclpy.create_node("go2_read_only_service_audit")
    pending, results, publishers = {}, {}, {}

    def receive(service, message):
        if pending.get(message.header.identity.id) != service:
            return
        if message.header.identity.api_id != QUERIES[service][0]:
            return
        results[service] = {"code": message.header.status.code, "data": message.data}

    try:
        for service in QUERIES:
            publishers[service] = node.create_publisher(Request, f"/api/{service}/request", 10)
            node.create_subscription(
                Response, f"/api/{service}/response",
                lambda message, s=service: receive(s, message), qos_profile_sensor_data,
            )
        started = time.monotonic()
        next_query = started + 3.0  # Allow response endpoints to discover us too.
        while time.monotonic() - started < 12.0 and len(results) < len(QUERIES):
            now = time.monotonic()
            if now >= next_query:
                next_query = now + 2.0
                for service, (api_id, _) in QUERIES.items():
                    if service in results or not publishers[service].get_subscription_count():
                        continue
                    request = Request()
                    request.header.identity.id = time.monotonic_ns()
                    request.header.identity.api_id = api_id
                    request.parameter = "{}"
                    pending[request.header.identity.id] = service
                    publishers[service].publish(request)
            rclpy.spin_once(node, timeout_sec=0.05)
        for service, (_, name) in QUERIES.items():
            print(json.dumps({"service": service, "query": name,
                              "subscribers": publishers[service].get_subscription_count(),
                              "result": results.get(service, "NO_MATCHED_RESPONSE")}, ensure_ascii=False))
        return 0 if len(results) == len(QUERIES) else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
