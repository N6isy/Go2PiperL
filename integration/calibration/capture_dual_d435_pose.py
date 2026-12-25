#!/usr/bin/env python3
"""Capture one stationary checkerboard view from two local V4L2 cameras."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2


def open_camera(path: str, width: int, height: int, fps: int) -> cv2.VideoCapture:
    camera = cv2.VideoCapture(path, cv2.CAP_V4L2)
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    camera.set(cv2.CAP_PROP_FPS, fps)
    if not camera.isOpened():
        raise RuntimeError(f"cannot open {path}")
    return camera


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--front-device", default="/dev/video4")
    parser.add_argument("--wrist-device", default="/dev/video10")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=6)
    parser.add_argument("--warmup-frames", type=int, default=12)
    parser.add_argument("--inner-corners-x", type=int, default=11)
    parser.add_argument("--inner-corners-y", type=int, default=8)
    args = parser.parse_args()

    args.output_dir.mkdir(parents=True, exist_ok=False)
    front = open_camera(args.front_device, args.width, args.height, args.fps)
    wrist = open_camera(args.wrist_device, args.width, args.height, args.fps)
    front_frame = wrist_frame = None
    try:
        for _ in range(args.warmup_frames):
            front.grab()
            wrist.grab()
            front_ok, front_frame = front.retrieve()
            wrist_ok, wrist_frame = wrist.retrieve()
            if not front_ok or not wrist_ok:
                raise RuntimeError("failed to retrieve a synchronized camera pair")
    finally:
        front.release()
        wrist.release()

    pattern = (args.inner_corners_x, args.inner_corners_y)
    detections = {}
    for name, frame in (("front", front_frame), ("wrist", wrist_frame)):
        image_path = args.output_dir / f"{name}.jpg"
        if not cv2.imwrite(str(image_path), frame, [cv2.IMWRITE_JPEG_QUALITY, 95]):
            raise RuntimeError(f"failed to write {image_path}")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if hasattr(cv2, "findChessboardCornersSB"):
            found, corners = cv2.findChessboardCornersSB(
                gray,
                pattern,
                flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
            )
        else:
            found, corners = cv2.findChessboardCorners(gray, pattern)
        detections[name] = {
            "corners_detected": bool(found),
            "corner_count": int(len(corners)) if found else 0,
            "sha256": sha256(image_path),
        }

    metadata = {
        "capture_unix_time": time.time(),
        "front_device": args.front_device,
        "wrist_device": args.wrist_device,
        "image_size_px": [args.width, args.height],
        "fps": args.fps,
        "inner_corners_xy": list(pattern),
        "images": detections,
    }
    (args.output_dir / "capture.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(metadata, indent=2))
    if not all(item["corners_detected"] for item in detections.values()):
        print("REJECTED: checkerboard corners were not detected in both images")
        return 2
    print("ACCEPTED: 88 checkerboard corners detected in both images")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
