#!/usr/bin/env python3
"""Limit Nav2 commands before smoothing with measured-speed overspeed damping; never call Sport API directly."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
try:
    from unitree_go.msg import SportModeState
except ImportError:  # pragma: no cover
    SportModeState = None

from return_velocity_limits import closed_loop_walk_velocity


class ReturnVelocityLimiter(Node):
    def __init__(self):
        super().__init__('go2_return_velocity_limiter')
        self.declare_parameter('max_linear', 0.14)
        self.declare_parameter('max_angular', 0.22)
        self.declare_parameter('min_walk_linear', 0.06)
        self.declare_parameter('speed_feedback_gain', 0.65)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.min_walk_linear = float(self.get_parameter('min_walk_linear').value)
        self.speed_feedback_gain = float(self.get_parameter('speed_feedback_gain').value)
        self._measured_vx = None
        self._measured_at = 0.0
        self.publisher = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.create_subscription(Twist, '/return/cmd_vel_raw', self.callback, 10)
        if SportModeState is not None:
            self.create_subscription(
                SportModeState, '/lf/sportmodestate', self._sport_callback, 10
            )

    def _sport_callback(self, msg):
        if len(msg.velocity) >= 1:
            self._measured_vx = float(msg.velocity[0])
            self._measured_at = time.monotonic()

    def _fresh_measured_vx(self):
        if self._measured_vx is None or (time.monotonic() - self._measured_at) > 0.45:
            return None
        return self._measured_vx

    def callback(self, message):
        command = Twist()
        command.linear.x, command.angular.z = closed_loop_walk_velocity(
            message.linear.x,
            message.angular.z,
            self.max_linear,
            self.max_angular,
            measured_vx=self._fresh_measured_vx(),
            min_walk_vx=self.min_walk_linear,
            speed_feedback_gain=self.speed_feedback_gain,
        )
        self.publisher.publish(command)


def main():
    rclpy.init()
    node = ReturnVelocityLimiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
