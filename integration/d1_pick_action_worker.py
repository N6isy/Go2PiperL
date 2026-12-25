#!/usr/bin/env python3
"""Send one D1 PickObject goal from a dedicated ROS 2 process.

The Go2 motion gateway must use CycloneDDS to receive the robot's native
Sport/LiDAR streams.  The D1 container uses Fast DDS.  Keeping this one-shot
Action client in a separate process lets each side use its required RMW
without bridging or changing the operator workflow.
"""

from __future__ import annotations

import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from d1_interfaces.action import PickObject
from d1_interfaces.msg import ArmTaskStatus
from rclpy.action import ActionClient
from rclpy.node import Node


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--action", default="/arm/tasks/pick_object")
    parser.add_argument("--frame", default="base_link")
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--z", type=float, required=True)
    parser.add_argument("--expected-class", choices=("yellow_cube", "zucchini", "bowl"), required=True)
    parser.add_argument("--server-timeout", type=float, default=30.0)
    parser.add_argument("--result-timeout", type=float, default=180.0)
    args = parser.parse_args()
    if not args.action.startswith("/"):
        parser.error("--action must be absolute")
    if not args.frame:
        parser.error("--frame must not be empty")
    if not all(math.isfinite(value) for value in (args.x, args.y, args.z)):
        parser.error("target coordinates must be finite")
    if args.server_timeout <= 0.0 or args.result_timeout <= 0.0:
        parser.error("timeouts must be positive")
    return args


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = Node("d1_pick_action_worker")
    client = ActionClient(node, PickObject, args.action)

    def feedback_callback(message) -> None:
        feedback = message.feedback
        node.get_logger().warn(
            "D1 pick phase: %s progress=%.3f detail=%s"
            % (feedback.current_state, feedback.progress, feedback.detail)
        )

    try:
        node.get_logger().warn(
            "FastDDS D1 worker waiting for %s" % args.action
        )
        if not client.wait_for_server(timeout_sec=args.server_timeout):
            node.get_logger().error("D1 PickObject Action server unavailable")
            return 2

        goal = PickObject.Goal()
        goal.target.header.frame_id = args.frame
        goal.target.point.x = args.x
        goal.target.point.y = args.y
        goal.target.point.z = args.z
        goal.stop_after = PickObject.Goal.GRASP_AND_CARRY
        goal.expected_class = args.expected_class

        send_future = client.send_goal_async(goal, feedback_callback=feedback_callback)
        rclpy.spin_until_future_complete(
            node, send_future, timeout_sec=args.server_timeout
        )
        if not send_future.done():
            node.get_logger().error("D1 PickObject send_goal response timed out")
            return 3
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            node.get_logger().error("D1 PickObject goal was rejected")
            return 4
        node.get_logger().warn("D1 full-pick goal accepted through Fast DDS")

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + args.result_timeout
        while rclpy.ok() and not result_future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                node.get_logger().error(
                    "D1 PickObject result timed out; goal was not canceled"
                )
                return 5
            rclpy.spin_once(node, timeout_sec=min(0.10, remaining))

        wrapped = result_future.result()
        result = wrapped.result
        if int(wrapped.status) != GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().error(
                "D1 PickObject action status=%d detail=%s"
                % (wrapped.status, result.detail)
            )
            return 6
        if not result.success:
            node.get_logger().error(
                "D1 PickObject failed: state=%s category=%s detail=%s"
                % (result.failed_state, result.failure_category, result.detail)
            )
            return 7
        if (
            int(result.final_task_state) != ArmTaskStatus.READY_CARRY
            or int(result.payload_state) != ArmTaskStatus.PAYLOAD_HELD
        ):
            node.get_logger().error(
                "D1 PickObject returned unsafe final state=%d payload=%d"
                % (result.final_task_state, result.payload_state)
            )
            return 8
        node.get_logger().warn(
            "D1 full-pick succeeded; payload is HELD in canonical CARRY"
        )
        return 0
    except Exception as error:
        node.get_logger().error(f"D1 Action worker exception: {error}")
        return 9
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
