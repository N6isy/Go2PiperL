#!/usr/bin/env python3
"""Publish motionless D1 joint state, calibrated TF, and validation markers."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
import yaml


HERE = Path(__file__).resolve().parent


class StaticValidationPublisher(Node):
    def __init__(self, calibration_path: Path, validation_path: Path) -> None:
        super().__init__("go2_d1_static_calibration_validation")
        calibration = yaml.safe_load(calibration_path.read_text(encoding="utf-8"))
        validation = yaml.safe_load(validation_path.read_text(encoding="utf-8"))
        transform = calibration["transform"]

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._marker_publisher = self.create_publisher(
            MarkerArray, "/calibration_validation/markers", qos
        )
        self._joint_publisher = self.create_publisher(JointState, "/joint_states", 10)
        self._static_broadcaster = StaticTransformBroadcaster(self)

        static_tf = TransformStamped()
        static_tf.header.stamp = self.get_clock().now().to_msg()
        static_tf.header.frame_id = transform["parent_frame"]
        static_tf.child_frame_id = transform["child_frame"]
        translation = transform["translation_xyz_m"]
        quaternion = transform["quaternion_xyzw"]
        static_tf.transform.translation.x = float(translation[0])
        static_tf.transform.translation.y = float(translation[1])
        static_tf.transform.translation.z = float(translation[2])
        static_tf.transform.rotation.x = float(quaternion[0])
        static_tf.transform.rotation.y = float(quaternion[1])
        static_tf.transform.rotation.z = float(quaternion[2])
        static_tf.transform.rotation.w = float(quaternion[3])
        self._static_broadcaster.sendTransform(static_tf)

        self._joint_degrees = [0.9, -90.95, 86.45, 6.9, 15.0, -2.75, 60.4]
        self._front_point = validation["center_via_front_in_base_xyz_m"]
        self._wrist_point = validation["center_via_wrist_in_base_xyz_m"]
        self._frame = validation["frame_id"]
        self._delta_mm = 1000.0 * float(validation["chain_delta_m"])
        self._timer = self.create_timer(0.1, self._publish)
        self.get_logger().info(
            f"STATIC ONLY: green=front chain, magenta=wrist chain, "
            f"separation={self._delta_mm:.2f} mm"
        )

    def _publish(self) -> None:
        now = self.get_clock().now().to_msg()
        joints = JointState()
        joints.header.stamp = now
        joints.name = [f"Joint{index}" for index in range(7)]
        joints.position = [math.radians(value) for value in self._joint_degrees]
        self._joint_publisher.publish(joints)

        markers = MarkerArray()
        markers.markers.extend(
            [
                self._sphere(0, "front chain", self._front_point, (0.1, 1.0, 0.1), now),
                self._sphere(1, "wrist chain", self._wrist_point, (1.0, 0.1, 0.8), now),
                self._line(2, self._front_point, self._wrist_point, now),
                self._label(3, now),
            ]
        )
        self._marker_publisher.publish(markers)

    def _base_marker(self, marker_id: int, marker_type: int, now) -> Marker:
        marker = Marker()
        marker.header.frame_id = self._frame
        marker.header.stamp = now
        marker.ns = "go2_d1_calibration"
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.lifetime = Duration(seconds=0.0).to_msg()
        return marker

    def _sphere(self, marker_id, label, xyz, rgb, now) -> Marker:
        marker = self._base_marker(marker_id, Marker.SPHERE, now)
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, xyz)
        marker.scale.x = marker.scale.y = marker.scale.z = 0.025
        marker.color.r, marker.color.g, marker.color.b = rgb
        marker.color.a = 0.95
        marker.text = label
        return marker

    def _line(self, marker_id, start, end, now) -> Marker:
        marker = self._base_marker(marker_id, Marker.LINE_LIST, now)
        marker.scale.x = 0.004
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
        for xyz in (start, end):
            point = Point()
            point.x, point.y, point.z = map(float, xyz)
            marker.points.append(point)
        return marker

    def _label(self, marker_id, now) -> Marker:
        marker = self._base_marker(marker_id, Marker.TEXT_VIEW_FACING, now)
        midpoint = [
            (float(a) + float(b)) / 2.0
            for a, b in zip(self._front_point, self._wrist_point)
        ]
        marker.pose.position.x = midpoint[0]
        marker.pose.position.y = midpoint[1]
        marker.pose.position.z = midpoint[2] + 0.06
        marker.scale.z = 0.035
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
        marker.text = f"front/wrist delta = {self._delta_mm:.2f} mm"
        return marker


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--calibration", type=Path, default=HERE / "go2_front_to_d1_base_20260910.yaml"
    )
    parser.add_argument(
        "--validation", type=Path, default=HERE / "static_validation_pose07.yaml"
    )
    args = parser.parse_args()
    rclpy.init()
    node = StaticValidationPublisher(args.calibration, args.validation)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

