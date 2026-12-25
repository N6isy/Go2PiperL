#!/usr/bin/env python3
"""A non-motion handoff service for the dedicated return-navigation launch.

The return launch starts the coverage explorer with ``auto_start=false``.  A
task-navigation goal therefore does not need to cancel an exploration goal.
Calling the explorer's normal pause service is unsafe in this situation because
that service publishes ``/exploration/stop_requested`` even when no coverage
goal exists, which races Unitree STOPMOVE against the new Nav2 MOVE stream.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


SERVICE_NAME = "/return_navigation/confirm_explorer_idle"


class ReturnNavigationPauseGuard(Node):
    """Acknowledge the launch-time idle-explorer invariant without motion."""

    def __init__(self) -> None:
        super().__init__("go2_return_navigation_pause_guard")
        self.service = self.create_service(Trigger, SERVICE_NAME, self._confirm)
        self.get_logger().info(
            "Return pause guard ready; coverage is launch-configured stopped"
        )

    def _confirm(self, request, response):
        del request
        response.success = True
        response.message = (
            "Dedicated return launch owns motion; coverage auto_start is false; "
            "no STOPMOVE was emitted"
        )
        self.get_logger().info(response.message)
        return response


def main() -> None:
    rclpy.init()
    node = ReturnNavigationPauseGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
