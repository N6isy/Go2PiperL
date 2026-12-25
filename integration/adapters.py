"""Explicit adapters between perception results and navigation DTOs."""

from __future__ import annotations

import math
from typing import Any, Iterable

import numpy as np

from go2_navigation import NavigationFrame, TargetObservation
from vision.perception_runtime.models import CameraIntrinsics, Detection3D


def rgb_detections_with_bearing(
    raw_detections: Iterable[Any],
    *,
    intrinsics: CameraIntrinsics,
    minimum_mask_pixels: int,
) -> list[Detection3D]:
    """Convert RGB segmentation into bearing-only detections.

    No distance or 3D size is inferred here.  The caller can therefore use the
    result for search/alignment without accidentally treating unaligned V4L2
    depth as registered RGB-D data.
    """

    detections: list[Detection3D] = []
    image_pixels = intrinsics.width * intrinsics.height
    for item in raw_detections:
        mask = np.asarray(item.mask, dtype=bool)
        mask_pixels = int(np.count_nonzero(mask))
        ys, xs = np.nonzero(mask)
        if xs.size:
            center_x = int(round(float(np.median(xs))))
            center_y = int(round(float(np.median(ys))))
        else:
            x1, y1, x2, y2 = item.bbox_xyxy
            center_x = int(round((x1 + x2) / 2.0))
            center_y = int(round((y1 + y2) / 2.0))
        bearing = math.degrees(
            math.atan2(center_x - intrinsics.cx, intrinsics.fx)
        )
        accepted = mask_pixels >= minimum_mask_pixels
        reasons = () if accepted else ("mask_too_small",)
        detections.append(
            Detection3D(
                instance_id=int(item.instance_id),
                class_id=int(item.class_id),
                class_name=str(item.class_name),
                confidence=float(item.confidence),
                accepted=accepted,
                status="rgb_only_unverified",
                reject_reasons=reasons,
                bbox_xyxy=tuple(int(value) for value in item.bbox_xyxy),
                center_pixel=(center_x, center_y),
                depth_m=None,
                depth_valid_ratio=0.0,
                depth_spread_m=None,
                position_camera_m=None,
                dimensions_m=None,
                longest_size_m=None,
                apparent_size_m=None,
                bearing_deg=bearing,
                mask_pixels=mask_pixels,
                mask_fraction=mask_pixels / max(image_pixels, 1),
                core_pixels=mask_pixels,
                mask=mask,
                core_mask=mask.copy(),
                point_cloud_camera_m=None,
            )
        )
    return detections


def detections_to_navigation_frame(
    detections: Iterable[Any],
    *,
    timestamp_s: float | None = None,
    camera_mount: Any | None = None,
) -> NavigationFrame:
    """Convert accepted perception objects into a navigation frame.

    The adapter deliberately uses the documented perception attributes instead
    of importing a concrete YOLO or RealSense type into the navigation module.
    """

    targets: list[TargetObservation] = []
    for item in detections:
        bearing = getattr(item, "bearing_deg", None)
        if not bool(getattr(item, "accepted", False)) or bearing is None:
            continue

        mask = getattr(item, "mask", None)
        image_size = None
        if mask is not None and getattr(mask, "ndim", 0) >= 2:
            height, width = mask.shape[:2]
            image_size = (int(width), int(height))

        bbox = getattr(item, "bbox_xyxy", None)
        distance_m = getattr(item, "depth_m", None)
        position_camera = getattr(item, "position_camera_m", None)
        if camera_mount is not None and position_camera is not None:
            distance_m = camera_mount.forward_from_camera(position_camera)

        targets.append(
            TargetObservation(
                source_id=str(getattr(item, "instance_id", "unknown")),
                class_name=str(getattr(item, "class_name", "unknown")),
                confidence=float(getattr(item, "confidence", 0.0)),
                bearing_deg=float(bearing),
                distance_m=None if distance_m is None else float(distance_m),
                status=str(getattr(item, "status", "unknown")),
                mask_pixels=int(getattr(item, "mask_pixels", 0)),
                mask_fraction=float(getattr(item, "mask_fraction", 0.0)),
                bbox_xyxy=(
                    tuple(int(value) for value in bbox)
                    if bbox is not None
                    else None
                ),
                image_size=image_size,
            )
        )

    return NavigationFrame(targets=tuple(targets), timestamp_s=timestamp_s)


def detection_summary(item: Any) -> dict[str, object]:
    """Return JSON-safe fields needed to audit one perception decision."""

    position = getattr(item, "position_camera_m", None)

    return {
        "instance_id": int(getattr(item, "instance_id", -1)),
        "class_name": str(getattr(item, "class_name", "unknown")),
        "confidence": float(getattr(item, "confidence", 0.0)),
        "accepted": bool(getattr(item, "accepted", False)),
        "status": str(getattr(item, "status", "unknown")),
        "reject_reasons": list(getattr(item, "reject_reasons", ())),
        "bearing_deg": getattr(item, "bearing_deg", None),
        "distance_m": getattr(item, "depth_m", None),
        "position_camera_m": (
            None if position is None else [float(value) for value in position]
        ),
        "range_m": (
            None
            if position is None
            else math.sqrt(sum(float(value) ** 2 for value in position))
        ),
        "depth_valid_ratio": float(getattr(item, "depth_valid_ratio", 0.0)),
        "depth_spread_m": getattr(item, "depth_spread_m", None),
        "mask_pixels": int(getattr(item, "mask_pixels", 0)),
    }
