#!/usr/bin/env python3
"""Validate automatic D1 handoff with a fake server on an isolated ROS domain.

Set ``ROS_DOMAIN_ID`` to a domain unused by physical hardware before running.
No Unitree Sport command subscriber is created by this test.
"""

from __future__ import annotations

import os
import math
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from d1_interfaces.action import PickObject
from d1_interfaces.msg import ArmTaskStatus
from sensor_msgs.msg import JointState
from go2_sport_task_gateway import VisualFollowGateway, parse_args


def main() -> int:
    if os.environ.get("ROS_DOMAIN_ID") in (None, "", "0"):
        raise SystemExit("Refusing contract test on the physical ROS domain; use ROS_DOMAIN_ID=99")
    sys.argv = [
        sys.argv[0], "--execute", "--auto-arm-pick", "--port", "45602",
        "--arm-pick-start-timeout", "2.0", "--arm-pick-finish-timeout", "2.0",
        "--post-center-turn-degrees", "97.0",
        "--post-turn-lateral-distance", "0.18",
        "--stand-recovery-time", "30.0",
    ]
    args, ros_args = parse_args()
    rclpy.init(args=ros_args)
    server_node = Node("fake_d1_pick_server")
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    status_publisher = server_node.create_publisher(ArmTaskStatus, "/arm/task_status", qos)
    joint_publisher = server_node.create_publisher(JointState, args.arm_joint_topic, 10)
    received_goals = []

    def publish_status(state: int, payload: int, pose: int) -> None:
        message = ArmTaskStatus()
        message.state = state
        message.payload_state = payload
        message.canonical_pose = pose
        status_publisher.publish(message)

    def execute_pick(goal_handle):
        received_goals.append(goal_handle.request)
        publish_status(ArmTaskStatus.PICKING, ArmTaskStatus.PAYLOAD_EMPTY,
                       ArmTaskStatus.POSE_UNKNOWN)
        time.sleep(0.05)
        result = PickObject.Result()
        result.success = True
        result.final_task_state = ArmTaskStatus.READY_CARRY
        result.payload_state = ArmTaskStatus.PAYLOAD_HELD
        result.detail = "isolated automatic-pick contract success"
        publish_status(ArmTaskStatus.READY_CARRY, ArmTaskStatus.PAYLOAD_HELD,
                       ArmTaskStatus.POSE_CARRY)
        goal_handle.succeed()
        return result

    action_server = ActionServer(server_node, PickObject, args.arm_pick_action,
                                 execute_callback=execute_pick)
    gateway = VisualFollowGateway(args)
    # Match the production gateway's ``rclpy.spin(node)`` semantics.  Using a
    # multi-threaded executor here can hide action-client progress bugs that
    # only occur in the real single-threaded process.
    executor = SingleThreadedExecutor()
    executor.add_node(server_node)
    executor.add_node(gateway)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        publish_status(ArmTaskStatus.READY_STOWED, ArmTaskStatus.PAYLOAD_EMPTY,
                       ArmTaskStatus.POSE_STOWED)
        joints = JointState()
        joints.name = [f"Joint{index}" for index in range(6)]
        joints.position = [0.0, -1.54, 1.55, 0.0, 0.0, 0.0]
        joint_publisher.publish(joints)
        deadline = time.monotonic() + 2.0
        while (
            gateway.latest_arm_state != ArmTaskStatus.READY_STOWED
            or gateway.latest_arm_joints is None
        ):
            if time.monotonic() > deadline:
                raise AssertionError("gateway did not receive READY_STOWED")
            joint_publisher.publish(joints)
            time.sleep(0.01)

        def wait_for_phase(expected: str, timeout_s: float = 3.0) -> None:
            deadline = time.monotonic() + timeout_s
            while gateway.task_phase != expected:
                joint_publisher.publish(joints)
                if gateway.latched_reason is not None:
                    raise AssertionError(f"gateway latched: {gateway.latched_reason}")
                if time.monotonic() > deadline:
                    raise AssertionError(
                        f"gateway did not reach {expected}; current={gateway.task_phase}"
                    )
                time.sleep(0.01)

        # Replay the measured post-centering sequence without any physical
        # Sport subscriber: 0.20 m forward, 97 deg left, then 0.18 m right in
        # the turned body frame (slightly toward the target on the right).
        gateway.latest_position = (0.0, 0.0)
        gateway.latest_position_z = 0.30
        gateway.latest_yaw = 0.0
        gateway.confirming_target_class = "yellow_cube"
        gateway._begin_final_forward(time.monotonic())
        if gateway.task_phase != "final_forward":
            raise AssertionError("final-forward stage did not start")
        gateway.latest_position = (0.20, 0.0)
        wait_for_phase("wait_turn_clearance")

        gateway.latest_visible_clearance = (1.20, 0.80)
        gateway.latest_clearance_time = time.monotonic()
        gateway.latest_lidar_time = time.monotonic()
        gateway.latest_lidar_frame = "odom"
        gateway._lidar_sweep_clearance = lambda *_args: 1.0
        gateway._lidar_forward_clearance = lambda *_args: 1.0
        wait_for_phase("side_turn_left")

        gateway.latest_yaw = math.radians(97.0)
        gateway.latest_clearance_time = time.monotonic()
        gateway.latest_lidar_time = time.monotonic()
        wait_for_phase("post_turn_lateral")

        # A 0.18 m body-right displacement expressed in odom after a 97 deg
        # left turn.
        lateral_end = (
            0.20 + math.sin(math.radians(97.0)) * 0.18,
            -math.cos(math.radians(97.0)) * 0.18,
        )
        gateway.latest_position = lateral_end
        wait_for_phase("post_lateral_forward")

        gateway.latest_position = (
            lateral_end[0] + math.cos(math.radians(97.0)) * 0.10,
            lateral_end[1] + math.sin(math.radians(97.0)) * 0.10,
        )
        wait_for_phase("lying_down")
        wait_for_phase("waiting_arm_pick", timeout_s=4.0)

        deadline = time.monotonic() + 3.0
        while gateway.task_phase != "standing":
            joint_publisher.publish(joints)
            if gateway.latched_reason is not None:
                raise AssertionError(f"gateway latched: {gateway.latched_reason}")
            if time.monotonic() > deadline:
                raise AssertionError("gateway did not reach standing")
            time.sleep(0.01)
        if len(received_goals) != 1:
            raise AssertionError(f"expected one pick goal, got {len(received_goals)}")
        goal = received_goals[0]
        assert goal.stop_after == PickObject.Goal.GRASP_AND_CARRY
        assert goal.expected_class == "yellow_cube"
        assert goal.target.header.frame_id == "base_link"
        # A left Go2 turn leaves the target on D1's right, hence -Y.
        assert abs(goal.target.point.y + 0.35) <= 1.0e-9
        assert gateway.arm_pick_action_succeeded
        assert gateway.final_forward_progress_m >= 0.20
        assert math.degrees(gateway.side_turn_progress_rad) >= 96.0
        assert gateway.post_turn_lateral_progress_m >= 0.17
        assert gateway.post_lateral_forward_progress_m >= 0.10
        print("isolated ROS full handoff and automatic-pick contract: PASS")
        return 0
    finally:
        gateway.close()
        action_server.destroy()
        executor.shutdown()
        gateway.destroy_node()
        server_node.destroy_node()
        spin_thread.join(timeout=2.0)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
