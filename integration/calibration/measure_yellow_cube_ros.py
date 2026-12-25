#!/usr/bin/env python3
"""Measure a yellow RGB-D surface point from ROS Image and CameraInfo topics."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


def stamp_seconds(message) -> float:
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) * 1e-9


class FrameCollector(Node):
    def __init__(self, camera_name: str) -> None:
        super().__init__(f"{camera_name}_yellow_validation")
        prefix = f"/{camera_name}"
        self.color = None
        self.depth = None
        self.info = None
        self.create_subscription(Image, f"{prefix}/color/image_raw", self._color, 5)
        self.create_subscription(
            Image, f"{prefix}/aligned_depth_to_color/image_raw", self._depth, 5
        )
        self.create_subscription(CameraInfo, f"{prefix}/color/camera_info", self._info, 5)

    def _color(self, message):
        self.color = message

    def _depth(self, message):
        self.depth = message

    def _info(self, message):
        self.info = message

    def ready(self) -> bool:
        return (
            self.color is not None
            and self.depth is not None
            and self.info is not None
            and abs(stamp_seconds(self.color) - stamp_seconds(self.depth)) <= 0.20
        )


def color_array(message: Image) -> np.ndarray:
    channels = 3
    rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
    image = rows[:, : message.width * channels].reshape(message.height, message.width, channels)
    if message.encoding.lower() == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if message.encoding.lower() != "bgr8":
        raise RuntimeError(f"unsupported color encoding {message.encoding}")
    return image.copy()


def depth_array_m(message: Image) -> np.ndarray:
    encoding = message.encoding.lower()
    if encoding in ("16uc1", "mono16"):
        values = np.frombuffer(message.data, np.uint16).reshape(
            message.height, message.step // 2
        )[:, : message.width]
        return values.astype(np.float32) * 0.001
    if encoding == "32fc1":
        return np.frombuffer(message.data, np.float32).reshape(
            message.height, message.step // 4
        )[:, : message.width].copy()
    raise RuntimeError(f"unsupported depth encoding {message.encoding}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-name", required=True)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=20.0)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)

    rclpy.init()
    node = FrameCollector(args.camera_name)
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.ready():
            raise RuntimeError("timed out waiting for synchronized aligned RGB-D")
        color = color_array(node.color)
        depth_m = depth_array_m(node.depth)
        info = node.info
    finally:
        node.destroy_node()
        rclpy.shutdown()

    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([17, 80, 70]), np.array([42, 255, 255]))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    candidates = [index for index in range(1, count) if stats[index, cv2.CC_STAT_AREA] >= 100]
    if not candidates:
        cv2.imwrite(str(args.output_dir / "color.jpg"), color)
        cv2.imwrite(str(args.output_dir / "yellow_mask.png"), mask)
        raise RuntimeError("no yellow component of at least 100 pixels was found")
    candidate_depths = {}
    for index in candidates:
        interior = cv2.erode(
            (labels == index).astype(np.uint8) * 255,
            np.ones((7, 7), np.uint8),
        )
        valid_candidate = (
            (interior > 0)
            & np.isfinite(depth_m)
            & (depth_m > 0.10)
            & (depth_m < 3.0)
        )
        if int(valid_candidate.sum()) >= 30:
            candidate_depths[index] = float(np.median(depth_m[valid_candidate]))
    if not candidate_depths:
        raise RuntimeError("yellow components have insufficient aligned depth")
    # The calibration object is intentionally placed in the foreground. Using
    # nearest valid component rejects large yellow/brown walls and furniture.
    selected = min(candidate_depths, key=candidate_depths.get)
    component = (labels == selected).astype(np.uint8) * 255
    eroded = cv2.erode(component, np.ones((7, 7), np.uint8))
    valid = (eroded > 0) & np.isfinite(depth_m) & (depth_m > 0.10) & (depth_m < 3.0)
    if int(valid.sum()) < 30:
        raise RuntimeError(f"only {int(valid.sum())} valid interior depth pixels")
    ys, xs = np.nonzero(valid)
    u, v = float(np.median(xs)), float(np.median(ys))
    z = float(np.median(depth_m[valid]))
    fx, fy, cx, cy = float(info.k[0]), float(info.k[4]), float(info.k[2]), float(info.k[5])
    point = [(u - cx) * z / fx, (v - cy) * z / fy, z]
    x, y, width, height, area = [int(value) for value in stats[selected]]
    overlay = color.copy()
    cv2.rectangle(overlay, (x, y), (x + width, y + height), (0, 255, 0), 2)
    cv2.circle(overlay, (round(u), round(v)), 5, (255, 0, 255), -1)
    cv2.imwrite(str(args.output_dir / "color.jpg"), color)
    cv2.imwrite(str(args.output_dir / "yellow_mask.png"), component)
    cv2.imwrite(str(args.output_dir / "overlay.jpg"), overlay)
    result = {
        "camera_name": args.camera_name,
        "serial_no": args.serial,
        "optical_point_xyz_m": point,
        "sample_pixel_uv": [u, v],
        "median_depth_m": z,
        "yellow_area_px": area,
        "yellow_components_with_depth": len(candidate_depths),
        "valid_depth_samples": int(valid.sum()),
        "camera_matrix": list(info.k),
        "color_depth_stamp_delta_s": abs(stamp_seconds(node.color) - stamp_seconds(node.depth)),
        "warning": "Visible yellow-surface centroid; viewpoint surface bias is included.",
    }
    (args.output_dir / "measurement.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
