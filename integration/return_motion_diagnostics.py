#!/usr/bin/env python3
"""Log Nav2 commands and measured Go2 motion without publishing commands."""

from __future__ import annotations

import math
import json
import time
from sensor_feed_health import SensorFeedHealth

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request, Response
from unitree_go.msg import SportModeState
from sensor_msgs.msg import PointCloud2, LaserScan


def yaw_from_odometry(message: Odometry) -> float:
    q = message.pose.pose.orientation
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_delta(end: float, start: float) -> float:
    return math.atan2(math.sin(end - start), math.cos(end - start))


class ReturnMotionDiagnostics(Node):
    def __init__(self) -> None:
        super().__init__("go2_return_motion_diagnostics")
        self.raw = Twist()
        self.limited = Twist()
        self.smoothed = Twist()
        self.odom: Odometry | None = None
        self.start_pose: tuple[float, float, float] | None = None
        self.sport_move_count = 0
        self.sport_stop_count = 0
        self.sport_move_reply_codes: dict[int, int] = {}
        self.sport_state: SportModeState | None = None
        self.last_sport_marker: tuple[int, int, int] | None = None
        self.sensor_health = {}
        for topic, kind in (('/utlidar/cloud_deskewed', PointCloud2),
                            ('/basket_localization/fresh_cloud', PointCloud2), ('/scan', LaserScan)):
            self.sensor_health[topic] = SensorFeedHealth()
            self.create_subscription(kind, topic,
                lambda message, name=topic: self._sensor_callback(name, message), qos_profile_sensor_data)
        self.create_subscription(Twist, "/return/cmd_vel_raw", self._raw_callback, 10)
        self.create_subscription(Twist, "/cmd_vel_nav", self._limited_callback, 10)
        self.create_subscription(Twist, "/cmd_vel", self._smooth_callback, 10)
        self.create_subscription(Odometry, "/odom", self._odom_callback, 10)
        self.create_subscription(Request, "/api/sport/request", self._sport_request_callback, qos_profile_sensor_data)
        self.create_subscription(Response, "/api/sport/response", self._sport_response_callback, qos_profile_sensor_data)
        self.create_subscription(SportModeState, "/lf/sportmodestate", self._sport_state_callback, qos_profile_sensor_data)
        self.create_timer(1.0, self._report)
        self.get_logger().info(
            "Read-only return diagnostics ready: raw cmd, smoothed cmd, odom"
        )

    def _raw_callback(self, message: Twist) -> None:
        self.raw = message

    def _sensor_callback(self, topic, message):
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        points = (sum(math.isfinite(value) and message.range_min <= value <= message.range_max
                      for value in message.ranges) if isinstance(message, LaserScan) else message.width)
        self.sensor_health[topic].observe(stamp, points, time.monotonic())

    def _smooth_callback(self, message: Twist) -> None:
        self.smoothed = message

    def _limited_callback(self, message: Twist) -> None:
        self.limited = message

    def _odom_callback(self, message: Odometry) -> None:
        self.odom = message
        if self.start_pose is None:
            self.start_pose = (
                float(message.pose.pose.position.x),
                float(message.pose.pose.position.y),
                yaw_from_odometry(message),
            )

    def _sport_request_callback(self, message: Request) -> None:
        api_id = int(message.header.identity.api_id)
        if api_id == 1008:
            self.sport_move_count += 1
        elif api_id == 1003:
            self.sport_stop_count += 1

    def _sport_response_callback(self, message: Response) -> None:
        if int(message.header.identity.api_id) == 1008:
            code = int(message.header.status.code)
            self.sport_move_reply_codes[code] = self.sport_move_reply_codes.get(code, 0) + 1

    def _sport_state_callback(self, message: SportModeState) -> None:
        self.sport_state = message
        marker = (int(message.error_code), int(message.mode), int(message.gait_type))
        if marker != self.last_sport_marker:
            self.last_sport_marker = marker
            self.get_logger().warn(
                "SPORT_STATE error_code=%d mode=%d gait=%d position=(%+.3f,%+.3f) "
                "velocity=(%+.3f,%+.3f) foot_force=%s"
                % (marker[0], marker[1], marker[2],
                   float(message.position[0]), float(message.position[1]),
                   float(message.velocity[0]), float(message.velocity[1]),
                   [int(force) for force in message.foot_force])
            )

    def _report(self) -> None:
        now = time.monotonic()
        self.get_logger().info('SENSOR_CHAIN_DIAG ' + json.dumps(
            {topic: value.snapshot(now) for topic, value in self.sensor_health.items()}))
        if self.odom is None or self.start_pose is None:
            self.get_logger().warn("RETURN_DIAG waiting for /odom")
            return
        x = float(self.odom.pose.pose.position.x)
        y = float(self.odom.pose.pose.position.y)
        yaw = yaw_from_odometry(self.odom)
        dx = x - self.start_pose[0]
        dy = y - self.start_pose[1]
        dyaw = math.degrees(angle_delta(yaw, self.start_pose[2]))
        measured = self.odom.twist.twist
        sport = self.sport_state
        sport_detail = ("unavailable" if sport is None else
                        "code=%d mode=%d gait=%d pos=(%+.3f,%+.3f) vel=(%+.3f,%+.3f) foot_force=%s"
                        % (int(sport.error_code), int(sport.mode), int(sport.gait_type),
                           float(sport.position[0]), float(sport.position[1]),
                           float(sport.velocity[0]), float(sport.velocity[1]),
                           [int(force) for force in sport.foot_force]))
        self.get_logger().info(
            "RETURN_DIAG raw=(vx=%+.3f,wz=%+.3f) "
            "limited=(vx=%+.3f,wz=%+.3f) "
            "smooth=(vx=%+.3f,wz=%+.3f) "
            "measured=(vx=%+.3f,vy=%+.3f,wz=%+.3f) "
            "delta=(x=%+.3f,y=%+.3f,yaw=%+.1fdeg) "
            "sport=(%s,observed_move=%d,observed_stop=%d,all_move_reply_codes=%s)"
            % (
                self.raw.linear.x,
                self.raw.angular.z,
                self.limited.linear.x,
                self.limited.angular.z,
                self.smoothed.linear.x,
                self.smoothed.angular.z,
                measured.linear.x,
                measured.linear.y,
                measured.angular.z,
                dx,
                dy,
                dyaw,
                sport_detail,
                self.sport_move_count,
                self.sport_stop_count,
                str(self.sport_move_reply_codes),
            )
        )


def main() -> None:
    rclpy.init()
    node = ReturnMotionDiagnostics()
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
