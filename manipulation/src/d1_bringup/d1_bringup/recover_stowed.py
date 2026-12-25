#!/usr/bin/env python3
"""Operator-confirmed EMPTY recovery via MoveIt-checked native segments only."""
import argparse
import math
import sys
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

SERVICE = "/arm/internal/recover_empty_stowed_checked"


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm", required=True, choices=["STOWED_MOVE"])
    parser.add_argument("--server-timeout", type=float, default=10.0)
    parser.add_argument("--arm-timeout", type=float, default=600.0)
    options, ros_args = parser.parse_known_args(sys.argv[1:] if args is None else args)
    for value in (options.server_timeout, options.arm_timeout):
        if not math.isfinite(value) or value <= 0:
            parser.error("timeouts must be finite and positive")
    rclpy.init(args=ros_args)
    node = Node("d1_recover_stowed")
    client = node.create_client(SetBool, SERVICE)
    dispatched = False

    def cancel():
        if dispatched and rclpy.ok():
            future = client.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
            print("Recovery cancellation requested; inspect feedback before another command.")

    try:
        print("WARNING: physical EMPTY-arm recovery. Support D1, clear cables/path, keep emergency stop ready.")
        if not client.wait_for_service(timeout_sec=options.server_timeout):
            print("ERROR: checked recovery service unavailable; no direct-endpoint fallback.", file=sys.stderr)
            return 2
        print("Planning collision-free STOWED recovery, checking/executing each segment, then opening gripper...")
        future = client.call_async(SetBool.Request(data=True))
        dispatched = True
        rclpy.spin_until_future_complete(node, future, timeout_sec=options.arm_timeout)
        if not future.done():
            cancel()
            print("ERROR: recovery timed out. Do not start the mission.", file=sys.stderr)
            return 1
        result = future.result()
        print(result.message)
        return 0 if result.success else 1
    except KeyboardInterrupt:
        cancel()
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
