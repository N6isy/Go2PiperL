"""Fixed-start acceptance needs distinct, fresh, stable matched poses."""
import math

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

import initial_pose_gate


@pytest.fixture
def gate(monkeypatch):
    rclpy.init(args=["--ros-args", "-p", "auto_initialize:=true",
                    "-p", "expected_x:=-2.0", "-p", "expected_y:=0.12",
                    "-p", "expected_yaw:=0.06"])
    node = initial_pose_gate.InitialPoseGate()
    clock = [0.0]
    monkeypatch.setattr(initial_pose_gate.time, "monotonic", lambda: clock[0])
    try:
        yield node, clock
    finally:
        node.destroy_node()
        rclpy.shutdown()


def message(node, index, x=-2.0, y=0.12, yaw=0.06, age=0.0):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    stamp = node.get_clock().now().nanoseconds - int(age*1e9) + index
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw/2)
    msg.pose.pose.orientation.w = math.cos(yaw/2)
    return msg


def feed(node, clock, **kwargs):
    for i in range(12):
        clock[0] = i*0.25
        node.observe_match(message(node, i, **kwargs))


def test_fresh_stable_matches_accept_without_manual_click(gate):
    node, clock = gate
    feed(node, clock)
    assert node.initialized


@pytest.mark.parametrize("kwargs", [{"x": -0.5}, {"yaw": 0.5}, {"age": 3.0}])
def test_wrong_boot_place_heading_or_stale_pose_is_not_accepted(gate, kwargs):
    node, clock = gate
    feed(node, clock, **kwargs)
    assert not node.initialized


def test_repeated_old_message_cannot_supply_multiple_matches(gate):
    node, clock = gate
    msg = message(node, 0)
    for i in range(12):
        clock[0] = i*0.25
        node.observe_match(msg)
    assert not node.initialized


def test_oscillating_location_near_seed_is_not_stable(gate):
    node, clock = gate
    for i in range(12):
        clock[0] = i*0.25
        node.observe_match(message(node, i, x=-2.0 + (0.12 if i%2 else -0.12)))
    assert not node.initialized
