#!/usr/bin/env python3
"""Validate the one-shot FastDDS D1 worker on a non-physical ROS domain."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rclpy
from d1_interfaces.action import PickObject
from d1_interfaces.msg import ArmTaskStatus
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


def main() -> int:
    if os.environ.get("ROS_DOMAIN_ID") in (None, "", "0"):
        raise SystemExit("Refusing worker test on physical ROS domain")
    if os.environ.get("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
        raise SystemExit("Worker test requires RMW_IMPLEMENTATION=rmw_fastrtps_cpp")
    rclpy.init()
    node = Node("fake_fastrtps_d1_pick_server")
    goals = []

    def execute(goal_handle):
        goals.append(goal_handle.request)
        result = PickObject.Result()
        result.success = True
        result.final_task_state = ArmTaskStatus.READY_CARRY
        result.payload_state = ArmTaskStatus.PAYLOAD_HELD
        result.detail = "isolated FastDDS worker contract success"
        goal_handle.succeed()
        return result

    server = ActionServer(node, PickObject, "/arm/tasks/pick_object", execute_callback=execute)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        time.sleep(0.5)
        worker = Path(__file__).with_name("d1_pick_action_worker.py")
        completed = subprocess.run(
            [
                sys.executable,
                str(worker),
                "--x", "0.0",
                "--y", "-0.35",
                "--z", "-0.20",
                "--server-timeout", "3.0",
                "--result-timeout", "3.0",
            ],
            check=False,
        )
        if completed.returncode != 0:
            raise AssertionError(f"worker exit code={completed.returncode}")
        if len(goals) != 1:
            raise AssertionError(f"expected one goal, got {len(goals)}")
        goal = goals[0]
        assert goal.stop_after == PickObject.Goal.GRASP_AND_CARRY
        assert goal.target.header.frame_id == "base_link"
        assert abs(goal.target.point.y + 0.35) < 1.0e-9
        print("isolated FastDDS D1 worker contract: PASS")
        return 0
    finally:
        server.destroy()
        executor.shutdown()
        node.destroy_node()
        thread.join(timeout=2.0)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
