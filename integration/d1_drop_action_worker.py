#!/usr/bin/env python3
"""Send one supervised D1 DropObject goal from a dedicated FastDDS process.

The worker enforces both sides of the manipulation contract:

Before Drop:
    READY_CARRY + PAYLOAD_HELD + POSE_CARRY

After Drop:
    Action SUCCEEDED
    + READY_STOWED
    + PAYLOAD_EMPTY
    + POSE_STOWED

An accepted real-arm goal is never automatically canceled on result timeout,
because doing so could leave the physical arm state ambiguous.
"""

from __future__ import annotations

import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from d1_interfaces.action import DropObject
from d1_interfaces.msg import ArmTaskStatus
from d1_interfaces.srv import PlanDrop
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--action", default="/arm/tasks/drop_object")
    parser.add_argument("--status-topic", default="/arm/task_status")
    parser.add_argument("--plan-service", default="/arm/tasks/plan_drop")
    parser.add_argument("--plan-only-first", action="store_true")
    parser.add_argument("--plan-only-no-action", action="store_true")
    parser.add_argument(
        "--empty-demo", action="store_true",
        help="require empty STOWED, use plan_empty_drop, and execute only an empty-gripper preview",
    )
    parser.add_argument(
        "--require-fixed-front-plan", action="store_true",
        help="reject a plan that is not the one-candidate forward TCP posture",
    )
    parser.add_argument("--frame", default="base_link")

    parser.add_argument("--x", type=float)
    parser.add_argument("--y", type=float)
    parser.add_argument("--z", type=float)

    parser.add_argument("--server-timeout", type=float, default=30.0)
    parser.add_argument("--result-timeout", type=float, default=180.0)
    parser.add_argument("--status-timeout", type=float, default=10.0)

    parser.add_argument(
        "--check-only",
        action="store_true",
        help=(
            "Verify READY_CARRY/PAYLOAD_HELD/POSE_CARRY and exit without "
            "sending a DropObject goal."
        ),
    )

    args = parser.parse_args()
    if args.empty_demo and args.plan_service == "/arm/tasks/plan_drop":
        args.plan_service = "/arm/tasks/plan_empty_drop"
    if args.empty_demo and not args.plan_only_first:
        parser.error("--empty-demo requires --plan-only-first")

    if not args.action.startswith("/"):
        parser.error("--action must be absolute")
    if not args.status_topic.startswith("/"):
        parser.error("--status-topic must be absolute")
    if not args.plan_service.startswith("/"):
        parser.error("--plan-service must be absolute")
    if args.require_fixed_front_plan and not args.plan_only_first:
        parser.error("--require-fixed-front-plan needs --plan-only-first")
    if args.plan_only_no_action and not args.plan_only_first:
        parser.error("--plan-only-no-action needs --plan-only-first")
    if not args.frame:
        parser.error("--frame must not be empty")

    if not args.check_only:
        if args.x is None or args.y is None or args.z is None:
            parser.error("--x/--y/--z are required unless --check-only is used")
        if not all(math.isfinite(v) for v in (args.x, args.y, args.z)):
            parser.error("target coordinates must be finite")

    if (
        args.server_timeout <= 0.0
        or args.result_timeout <= 0.0
        or args.status_timeout <= 0.0
    ):
        parser.error("timeouts must be positive")

    return args


class DropWorker(Node):
    def __init__(self, status_topic: str) -> None:
        super().__init__("d1_drop_action_worker")

        self.status_topic = status_topic
        self.latest_status: ArmTaskStatus | None = None
        self.status_subscription = None

        self.status_qos = QoSProfile(depth=1)
        self.status_qos.reliability = ReliabilityPolicy.RELIABLE
        self.status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self._create_status_subscription()

    def _status_callback(self, message: ArmTaskStatus) -> None:
        self.latest_status = message

    def _create_status_subscription(self) -> None:
        self.status_subscription = self.create_subscription(
            ArmTaskStatus,
            self.status_topic,
            self._status_callback,
            self.status_qos,
        )

    def refresh_status_probe(self) -> None:
        """Create a fresh transient-local subscription for a live re-read."""
        if self.status_subscription is not None:
            self.destroy_subscription(self.status_subscription)

        self.latest_status = None
        self._create_status_subscription()

    def wait_for_status(self, timeout: float) -> ArmTaskStatus | None:
        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.10)
            if self.latest_status is not None:
                return self.latest_status

        return None


def describe_status(status: ArmTaskStatus) -> str:
    return (
        f"state={int(status.state)} "
        f"payload={int(status.payload_state)} "
        f"pose={int(status.canonical_pose)} "
        f"operation={status.active_operation!r} "
        f"phase={status.active_phase!r} "
        f"failure={status.failure_code!r}"
    )


def carry_precondition_error(status: ArmTaskStatus) -> str | None:
    if int(status.state) != ArmTaskStatus.READY_CARRY:
        return (
            f"expected READY_CARRY={ArmTaskStatus.READY_CARRY}, "
            f"got state={int(status.state)}"
        )

    if int(status.payload_state) != ArmTaskStatus.PAYLOAD_HELD:
        return (
            f"expected PAYLOAD_HELD={ArmTaskStatus.PAYLOAD_HELD}, "
            f"got payload={int(status.payload_state)}"
        )

    if int(status.canonical_pose) != ArmTaskStatus.POSE_CARRY:
        return (
            f"expected POSE_CARRY={ArmTaskStatus.POSE_CARRY}, "
            f"got pose={int(status.canonical_pose)}"
        )

    return None


def empty_precondition_error(status: ArmTaskStatus) -> str | None:
    return stowed_postcondition_error(status)


def stowed_postcondition_error(status: ArmTaskStatus) -> str | None:
    if int(status.state) != ArmTaskStatus.READY_STOWED:
        return (
            f"expected READY_STOWED={ArmTaskStatus.READY_STOWED}, "
            f"got state={int(status.state)}"
        )

    if int(status.payload_state) != ArmTaskStatus.PAYLOAD_EMPTY:
        return (
            f"expected PAYLOAD_EMPTY={ArmTaskStatus.PAYLOAD_EMPTY}, "
            f"got payload={int(status.payload_state)}"
        )

    if int(status.canonical_pose) != ArmTaskStatus.POSE_STOWED:
        return (
            f"expected POSE_STOWED={ArmTaskStatus.POSE_STOWED}, "
            f"got pose={int(status.canonical_pose)}"
        )

    return None


def fixed_front_plan_error(plan_result, frame: str) -> str | None:
    """Reject a stale D1 build or a fallback to the legacy downward pose."""
    orientation = plan_result.release_pose.pose.orientation
    forward_x = 2.0 * (
        orientation.x * orientation.z + orientation.w * orientation.y
    )
    side_y = 2.0 * (
        orientation.y * orientation.z - orientation.w * orientation.x
    )
    if frame != "base_link" or plan_result.release_pose.header.frame_id != "base_link":
        return "fixed front drop requires base_link target and release pose"
    if plan_result.candidates_evaluated != 1:
        return "fixed front drop must evaluate exactly one candidate"
    if not math.isfinite(forward_x) or not math.isfinite(side_y):
        return "fixed front release orientation is non-finite"
    if forward_x < 0.95 or abs(side_y) > 0.20:
        return "TCP +Z does not point along Go2 forward +X"
    return None


def main() -> int:
    args = parse_args()

    rclpy.init()
    node = DropWorker(args.status_topic)
    client: ActionClient | None = None

    try:
        node.get_logger().warn(
            "Checking D1 drop precondition from %s" % args.status_topic
        )

        status = node.wait_for_status(args.status_timeout)
        if status is None:
            node.get_logger().error(
                "D1 arm task status unavailable before DropObject"
            )
            return 2

        node.get_logger().warn(
            "D1 pre-drop status: %s" % describe_status(status)
        )

        error = (
            empty_precondition_error(status)
            if args.empty_demo else carry_precondition_error(status)
        )
        if error is not None:
            node.get_logger().error(
                "Refusing DropObject: %s" % error
            )
            return 3

        if args.check_only:
            node.get_logger().warn(
                ("CHECK-ONLY PASS: gripper empty in canonical STOWED; "
                 if args.empty_demo else
                 "CHECK-ONLY PASS: payload is HELD in canonical CARRY; ")
                +
                "no DropObject goal was sent"
            )
            return 0

        if args.plan_only_first:
            plan_client = node.create_client(PlanDrop, args.plan_service)
            if not plan_client.wait_for_service(timeout_sec=args.server_timeout):
                node.get_logger().error("D1 plan-only service unavailable")
                return 11
            plan_request = PlanDrop.Request()
            plan_request.target.header.frame_id = args.frame
            plan_request.target.point.x = args.x
            plan_request.target.point.y = args.y
            plan_request.target.point.z = args.z
            plan_future = plan_client.call_async(plan_request)
            rclpy.spin_until_future_complete(
                node, plan_future, timeout_sec=args.result_timeout
            )
            if not plan_future.done() or plan_future.result() is None:
                node.get_logger().error("D1 plan-only request timed out")
                return 12
            plan_result = plan_future.result()
            if not plan_result.feasible:
                node.get_logger().error(
                    "D1 release/return plan rejected: %s"
                    % plan_result.detail
                )
                return 13
            if args.require_fixed_front_plan:
                posture_error = fixed_front_plan_error(plan_result, args.frame)
                if posture_error is not None:
                    node.get_logger().error(
                        "D1 plan is not the fixed forward posture; refusing release: "
                        + posture_error
                    )
                    return 14
            node.get_logger().warn(
                "PLAN-ONLY PASS: release=(%.3f,%+.3f,%.3f); "
                "no motion or gripper command was sent by the check"
                % (
                    plan_result.release_pose.pose.position.x,
                    plan_result.release_pose.pose.position.y,
                    plan_result.release_pose.pose.position.z,
                )
            )
            if args.plan_only_no_action:
                node.get_logger().warn("PLAN-ONLY COMPLETE: no DropObject goal was sent")
                return 0

        client = ActionClient(node, DropObject, args.action)

        def feedback_callback(message) -> None:
            feedback = message.feedback
            node.get_logger().warn(
                "D1 drop phase: %s progress=%.3f detail=%s"
                % (
                    feedback.current_state,
                    feedback.progress,
                    feedback.detail,
                )
            )

        node.get_logger().warn(
            "FastDDS D1 drop worker waiting for %s" % args.action
        )

        if not client.wait_for_server(timeout_sec=args.server_timeout):
            node.get_logger().error(
                "D1 DropObject Action server unavailable"
            )
            return 4

        goal = DropObject.Goal()
        goal.target.header.frame_id = args.frame
        goal.target.point.x = args.x
        goal.target.point.y = args.y
        goal.target.point.z = args.z

        node.get_logger().warn(
            "Sending D1 DropObject target: frame=%s target=(%.3f, %+.3f, %.3f)"
            % (
                args.frame,
                args.x,
                args.y,
                args.z,
            )
        )

        send_future = client.send_goal_async(
            goal,
            feedback_callback=feedback_callback,
        )

        rclpy.spin_until_future_complete(
            node,
            send_future,
            timeout_sec=args.server_timeout,
        )

        if not send_future.done():
            node.get_logger().error(
                "D1 DropObject send_goal response timed out"
            )
            return 5

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            node.get_logger().error(
                "D1 DropObject goal was rejected"
            )
            return 6

        node.get_logger().warn(
            "D1 DropObject goal accepted through Fast DDS"
        )

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + args.result_timeout

        while rclpy.ok() and not result_future.done():
            remaining = deadline - time.monotonic()

            if remaining <= 0.0:
                node.get_logger().error(
                    "D1 DropObject result timed out; "
                    "accepted goal was NOT canceled"
                )
                return 7

            rclpy.spin_once(
                node,
                timeout_sec=min(0.10, remaining),
            )

        wrapped = result_future.result()
        result = wrapped.result

        if int(wrapped.status) != GoalStatus.STATUS_SUCCEEDED:
            node.get_logger().error(
                "D1 DropObject action status=%d detail=%s"
                % (
                    wrapped.status,
                    result.detail,
                )
            )
            return 8

        if (
            not result.success
            or int(result.outcome) != DropObject.Result.OUTCOME_SUCCESS
        ):
            node.get_logger().error(
                "D1 DropObject failed: outcome=%d state=%s "
                "category=%d detail=%s"
                % (
                    int(result.outcome),
                    result.failed_state,
                    int(result.failure_category),
                    result.detail,
                )
            )
            return 9

        if (
            not result.returned_to_stowed
            or int(result.final_task_state) != ArmTaskStatus.READY_STOWED
            or int(result.payload_state) != ArmTaskStatus.PAYLOAD_EMPTY
        ):
            node.get_logger().error(
                "D1 DropObject returned unsafe Action result: "
                "returned_to_stowed=%s final_state=%d payload=%d detail=%s"
                % (
                    result.returned_to_stowed,
                    int(result.final_task_state),
                    int(result.payload_state),
                    result.detail,
                )
            )
            return 10

        node.get_logger().warn(
            "Drop Action succeeded: release=(%.3f, %+.3f, %.3f) "
            "yaw=%.1f deg height_offset=%.3f m"
            % (
                result.release_pose.pose.position.x,
                result.release_pose.pose.position.y,
                result.release_pose.pose.position.z,
                result.release_yaw_degrees,
                result.height_offset_m,
            )
        )

        # Do not trust the Action result alone.  Re-subscribe and obtain the
        # transient-local current state from /arm/task_status.
        node.refresh_status_probe()

        status = node.wait_for_status(args.status_timeout)

        if status is None:
            node.get_logger().error(
                "Drop Action succeeded but final /arm/task_status "
                "could not be re-read"
            )
            return 11

        node.get_logger().warn(
            "D1 post-drop status: %s" % describe_status(status)
        )

        error = stowed_postcondition_error(status)

        if error is not None:
            node.get_logger().error(
                "Drop Action succeeded but live postcondition failed: %s"
                % error
            )
            return 12

        node.get_logger().warn(
            "D1 DROP VERIFIED: READY_STOWED + PAYLOAD_EMPTY + POSE_STOWED"
        )
        return 0

    except KeyboardInterrupt:
        node.get_logger().error(
            "Drop worker interrupted; no automatic cancellation was issued"
        )
        return 130

    except Exception as error:
        node.get_logger().error(
            f"D1 Drop worker exception: {type(error).__name__}: {error}"
        )
        return 13

    finally:
        if client is not None:
            client.destroy()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
