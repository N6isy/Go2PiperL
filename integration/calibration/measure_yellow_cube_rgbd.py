#!/usr/bin/env python3
"""Measure a stationary yellow object's RGB-D centroid from one D435I."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--fps", type=int, default=6)
    parser.add_argument("--warmup-frames", type=int, default=24)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(args.serial)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, args.fps)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, args.fps)
    align = rs.align(rs.stream.color)
    profile = pipeline.start(config)
    aligned = None
    try:
        for _ in range(args.warmup_frames):
            aligned = align.process(pipeline.wait_for_frames(5000))
    finally:
        pipeline.stop()

    depth_frame = aligned.get_depth_frame()
    color_frame = aligned.get_color_frame()
    if not depth_frame or not color_frame:
        raise RuntimeError("aligned RGB-D frame is unavailable")
    color = np.asanyarray(color_frame.get_data())
    depth_raw = np.asanyarray(depth_frame.get_data())
    scale = profile.get_device().first_depth_sensor().get_depth_scale()
    depth_m = depth_raw.astype(np.float32) * float(scale)

    hsv = cv2.cvtColor(color, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([17, 80, 70]), np.array([42, 255, 255]))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    candidates = [index for index in range(1, count) if stats[index, cv2.CC_STAT_AREA] >= 100]
    if not candidates:
        cv2.imwrite(str(args.output_dir / "color.jpg"), color)
        cv2.imwrite(str(args.output_dir / "yellow_mask.png"), mask)
        raise RuntimeError("no yellow component of at least 100 pixels was found")
    selected = max(candidates, key=lambda index: int(stats[index, cv2.CC_STAT_AREA]))
    component = (labels == selected).astype(np.uint8) * 255
    eroded = cv2.erode(component, np.ones((7, 7), np.uint8))
    valid = (eroded > 0) & np.isfinite(depth_m) & (depth_m > 0.10) & (depth_m < 3.0)
    if int(valid.sum()) < 30:
        raise RuntimeError(f"only {int(valid.sum())} valid interior depth pixels")

    ys, xs = np.nonzero(valid)
    u = float(np.median(xs))
    v = float(np.median(ys))
    z = float(np.median(depth_m[valid]))
    intrinsics = color_frame.profile.as_video_stream_profile().intrinsics
    point = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], z)
    x, y, width, height, area = [int(value) for value in stats[selected]]

    overlay = color.copy()
    cv2.rectangle(overlay, (x, y), (x + width, y + height), (0, 255, 0), 2)
    cv2.circle(overlay, (round(u), round(v)), 5, (255, 0, 255), -1)
    cv2.putText(
        overlay,
        f"xyz=({point[0]:.3f},{point[1]:.3f},{point[2]:.3f})m",
        (max(0, x), max(20, y - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    cv2.imwrite(str(args.output_dir / "color.jpg"), color)
    cv2.imwrite(str(args.output_dir / "yellow_mask.png"), component)
    cv2.imwrite(str(args.output_dir / "overlay.jpg"), overlay)
    np.save(str(args.output_dir / "aligned_depth_m.npy"), depth_m)

    result = {
        "serial_no": args.serial,
        "optical_point_xyz_m": [float(value) for value in point],
        "sample_pixel_uv": [u, v],
        "median_depth_m": z,
        "yellow_area_px": area,
        "valid_depth_samples": int(valid.sum()),
        "depth_scale_m": float(scale),
        "intrinsics": {
            "fx": intrinsics.fx,
            "fy": intrinsics.fy,
            "ppx": intrinsics.ppx,
            "ppy": intrinsics.ppy,
            "model": str(intrinsics.model),
            "coeffs": list(intrinsics.coeffs),
        },
        "warning": (
            "This is a visible yellow-surface centroid, not a fitted cube centre; "
            "viewpoint-dependent surface bias is included in the chain difference."
        ),
    }
    (args.output_dir / "measurement.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

