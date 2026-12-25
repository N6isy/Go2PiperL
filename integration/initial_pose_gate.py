#!/usr/bin/env python3
"""Accept manual initialization or a live matched, marked fixed boot pose."""
from collections import deque
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class InitialPoseGate(Node):
    def __init__(self):
        super().__init__("basket_initial_pose_gate")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(Bool, "/basket_localization/initial_pose_seen", qos)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.observe, 10)
        self.auto_initialize = self.declare_parameter("auto_initialize", False).value
        self.expected_x = float(self.declare_parameter("expected_x", 0.0).value)
        self.expected_y = float(self.declare_parameter("expected_y", 0.0).value)
        self.expected_yaw = float(self.declare_parameter("expected_yaw", 0.0).value)
        self.initialized = False
        self.matches = deque(maxlen=12)
        self.last_stamp = None
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.observe_match, 10)
        self.publisher.publish(Bool(data=False))

    def observe_match(self, message):
        if not self.auto_initialize or self.initialized:
            return
        p = message.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        delta = math.atan2(math.sin(yaw-self.expected_yaw), math.cos(yaw-self.expected_yaw))
        age = (self.get_clock().now().nanoseconds -
               (message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec))/1e9
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        if (message.header.frame_id != "map" or not -0.5 <= age <= 1.5
                or not all(math.isfinite(v) for v in (p.position.x, p.position.y, yaw))
                or abs(sum(v*v for v in (q.x, q.y, q.z, q.w))-1.0) > 0.05
                or math.hypot(p.position.x-self.expected_x, p.position.y-self.expected_y) > 0.35
                or abs(delta) > math.radians(10.0)):
            self.matches.clear()
            return
        now = time.monotonic()
        if self.matches and now-self.matches[-1][0] > 1.5:
            self.matches.clear()
        self.matches.append((now, p.position.x, p.position.y, delta))
        if len(self.matches) < 8 or self.matches[-1][0]-self.matches[0][0] < 2.0:
            return
        if (max(v[1] for v in self.matches)-min(v[1] for v in self.matches) > 0.15
                or max(v[2] for v in self.matches)-min(v[2] for v in self.matches) > 0.15
                or max(v[3] for v in self.matches)-min(v[3] for v in self.matches) > math.radians(3.0)):
            return
        self.initialized = True
        self.publisher.publish(Bool(data=True))
        self.get_logger().info("FIXED BOOT LOCALIZATION READY: eight fresh stable map matches near the recorded start")

    def observe(self, message):
        pose = message.pose.pose
        values = (pose.position.x, pose.position.y, pose.orientation.x,
                  pose.orientation.y, pose.orientation.z, pose.orientation.w)
        if message.header.frame_id != "map" or not all(math.isfinite(v) for v in values):
            return
        if abs(sum(v * v for v in values[2:]) - 1.0) > 0.05:
            return
        self.initialized = True
        self.publisher.publish(Bool(data=True))
        self.get_logger().info("RViz map initial pose received for this localization session")


def main():
    rclpy.init()
    node = InitialPoseGate()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
