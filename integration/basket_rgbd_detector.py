"""Conservative yellow-basket detection in aligned front-camera RGB-D frames.

This module contains perception only.  It has no ROS publishers, Unitree API
dependency, or motion output.  The first deployment stage uses it to measure
the fixed yellow basket before any visual-servo controller is armed.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

from camera_intrinsics import CameraIntrinsics


@dataclass(frozen=True, slots=True)
class BasketDetectorConfig:
    hue_low: int = 15
    hue_high: int = 42
    saturation_min: int = 85
    value_min: int = 70
    minimum_area_fraction: float = 0.012
    maximum_area_fraction: float = 0.90
    minimum_width_px: int = 45
    minimum_height_px: int = 35
    # A yellow region entering from an image edge can be a tall fragment.
    # Keep it as a search cue only; colour and depth do not prove basket identity.
    minimum_aspect_ratio: float = 0.30
    minimum_edge_aspect_ratio: float = 0.15
    maximum_aspect_ratio: float = 3.2
    minimum_depth_m: float = 0.10
    maximum_depth_m: float = 3.0
    minimum_depth_pixels: int = 80
    # 46x33cm 长方形黄篮在 40° 下俯正对/斜向拍摄时会同时拍到近侧外壁与篮内远端后壁（跨度约 0.40~0.52m）
    maximum_depth_spread_m: float = 0.58


@dataclass(frozen=True, slots=True)
class BasketObservation:
    bbox_xyxy: tuple[int, int, int, int]
    center_pixel: tuple[int, int]
    mask_pixels: int
    area_fraction: float
    depth_m: float
    near_depth_m: float
    safety_depth_m: float
    depth_spread_m: float
    depth_pixels: int
    bearing_deg: float
    position_camera_m: tuple[float, float, float]
    confidence: float
    clipped: bool
    mask: np.ndarray

    @property
    def narrow_side_fragment(self) -> bool:
        """Any one-sided yellow fragment is only a search cue, regardless of width.

        A 31%-wide patch on a shelf previously passed the 25% width threshold
        and was mislabeled as a basket. Only a laterally complete observation
        or one spanning both image sides can enter the motion policy.
        """
        x1, _, x2, _ = self.bbox_xyxy
        width = self.mask.shape[1]
        return self.clipped and ((x1 <= 2) != (x2 >= width - 2))

    @property
    def fills_lateral_view(self) -> bool:
        """Both lateral edges can be clipped when the basket is very close."""
        x1, _, x2, _ = self.bbox_xyxy
        width = self.mask.shape[1]
        return x1 <= 2 and x2 >= width - 2


class YellowBasketDetector:
    def __init__(self, config: BasketDetectorConfig | None = None) -> None:
        self.config = config or BasketDetectorConfig()
        self._open_kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (3, 3)
        )
        self._close_kernel = cv2.getStructuringElement(
            cv2.MORPH_RECT, (13, 13)
        )

    def _yellow_mask(self, color_bgr: np.ndarray) -> np.ndarray:
        hsv = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2HSV)
        config = self.config
        mask = cv2.inRange(
            hsv,
            np.array(
                [config.hue_low, config.saturation_min, config.value_min],
                dtype=np.uint8,
            ),
            np.array([config.hue_high, 255, 255], dtype=np.uint8),
        )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._open_kernel)
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._close_kernel)

    def detect(
        self,
        color_bgr: np.ndarray,
        aligned_depth_m: np.ndarray,
        intrinsics: CameraIntrinsics,
    ) -> BasketObservation | None:
        if color_bgr.ndim != 3 or color_bgr.shape[2] != 3:
            raise ValueError("color image must be HxWx3 BGR")
        if aligned_depth_m.shape != color_bgr.shape[:2]:
            raise ValueError("aligned depth dimensions must match color")
        if (
            intrinsics.width != color_bgr.shape[1]
            or intrinsics.height != color_bgr.shape[0]
        ):
            raise ValueError("camera intrinsics dimensions must match image")

        mask = self._yellow_mask(color_bgr)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        image_pixels = int(mask.size)
        candidates: list[tuple[float, np.ndarray, tuple[int, int, int, int]]] = []
        for contour in contours:
            contour_area = float(cv2.contourArea(contour))
            area_fraction = contour_area / max(image_pixels, 1)
            x, y, width, height = cv2.boundingRect(contour)
            aspect = width / max(height, 1)
            touches_side = x <= 2 or x + width >= intrinsics.width - 2
            minimum_aspect = (
                self.config.minimum_edge_aspect_ratio
                if touches_side else self.config.minimum_aspect_ratio
            )
            if not (
                self.config.minimum_area_fraction <= area_fraction
                <= self.config.maximum_area_fraction
                and width >= self.config.minimum_width_px
                and height >= self.config.minimum_height_px
                and minimum_aspect <= aspect
                <= self.config.maximum_aspect_ratio
            ):
                continue
            # Prefer the largest coherent yellow object.  A small centrality
            # term breaks ties without rejecting a valid off-centre basket.
            center_x = x + width * 0.5
            normalized_offset = abs(center_x - intrinsics.cx) / max(
                intrinsics.width * 0.5, 1.0
            )
            score = area_fraction - 0.002 * normalized_offset
            candidates.append((score, contour, (x, y, width, height)))
        if not candidates:
            return None

        _, contour, (x, y, width, height) = max(
            candidates, key=lambda item: item[0]
        )
        component_mask = np.zeros(mask.shape, dtype=np.uint8)
        cv2.drawContours(component_mask, [contour], -1, 255, cv2.FILLED)
        # Recover the real yellow slats inside the closed component.  This
        # avoids using background depth visible through the basket openings.
        measurement_mask = (component_mask > 0) & (mask > 0)
        depth = np.asarray(aligned_depth_m, dtype=np.float32)
        valid = (
            measurement_mask
            & np.isfinite(depth)
            & (depth >= self.config.minimum_depth_m)
            & (depth <= self.config.maximum_depth_m)
        )
        values = depth[valid]
        if values.size < self.config.minimum_depth_pixels:
            return None
        safety_low, low, median, high = np.percentile(
            values, [5.0, 15.0, 50.0, 85.0]
        )
        spread = float(high - low)
        if spread > self.config.maximum_depth_spread_m:
            return None

        moments = cv2.moments(contour)
        if moments["m00"] > 1.0e-6:
            u = int(round(moments["m10"] / moments["m00"]))
            v = int(round(moments["m01"] / moments["m00"]))
        else:
            u, v = x + width // 2, y + height // 2
        z = float(median)
        camera_x = (float(u) - intrinsics.cx) * z / intrinsics.fx
        camera_y = (float(v) - intrinsics.cy) * z / intrinsics.fy
        bearing = math.degrees(math.atan2(camera_x, z))
        contour_pixels = int(np.count_nonzero(component_mask))
        area_fraction = contour_pixels / max(image_pixels, 1)
        depth_ratio = min(1.0, values.size / max(contour_pixels * 0.25, 1.0))
        confidence = float(
            np.clip(0.45 + area_fraction * 4.0 + depth_ratio * 0.25, 0.0, 0.99)
        )
        return BasketObservation(
            bbox_xyxy=(x, y, x + width, y + height),
            center_pixel=(u, v),
            mask_pixels=contour_pixels,
            area_fraction=area_fraction,
            depth_m=z,
            near_depth_m=float(low),
            safety_depth_m=float(safety_low),
            depth_spread_m=spread,
            depth_pixels=int(values.size),
            bearing_deg=bearing,
            position_camera_m=(camera_x, camera_y, z),
            confidence=confidence,
            clipped=(
                x <= 2
                or y <= 2
                or x + width >= intrinsics.width - 2
                or y + height >= intrinsics.height - 2
            ),
            mask=component_mask.astype(bool),
        )


def draw_basket_overlay(
    color_bgr: np.ndarray,
    observation: BasketObservation | None,
    *,
    tracked_edge: bool = False,
    edge_reacquire_turn: bool = False,
    reverse_reacquire: bool = False,
    live_motion: bool = False,
) -> np.ndarray:
    output = color_bgr.copy()
    height, width = output.shape[:2]
    cv2.line(output, (width // 2, 0), (width // 2, height), (255, 255, 255), 1)
    if observation is None:
        text = (
            "BOUNDED REVERSE - REACQUIRING BASKET"
            if reverse_reacquire else "NO VERIFIED YELLOW BASKET - MOTION DISABLED"
        )
        cv2.putText(
            output, text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
            (30, 30, 230), 2, cv2.LINE_AA,
        )
        return output

    blend = output.copy()
    blend[observation.mask] = (0, 220, 255)
    output = cv2.addWeighted(blend, 0.25, output, 0.75, 0)
    x1, y1, x2, y2 = observation.bbox_xyxy
    cv2.rectangle(output, (x1, y1), (x2, y2), (0, 220, 255), 3)
    cv2.drawMarker(
        output, observation.center_pixel, (0, 220, 255),
        cv2.MARKER_CROSS, 20, 2,
    )
    if observation.narrow_side_fragment:
        if reverse_reacquire:
            identity = "CROPPED BASKET - BOUNDED REVERSE"
        elif tracked_edge:
            identity = "TRACKED BASKET EDGE - SLOW STRAIGHT"
        elif edge_reacquire_turn:
            identity = "YELLOW EDGE - TURN ONLY TO REACQUIRE"
        else:
            identity = "UNVERIFIED YELLOW EDGE - NO MOTION"
    else:
        qualifier = (
            " FILLS VIEW" if observation.fills_lateral_view
            else " CLIPPED" if observation.clipped else ""
        )
        identity = f"YELLOW BASKET CANDIDATE{qualifier}"
    label = (
        f"{identity} "
        f"depth={observation.depth_m:.2f}m "
        f"near={observation.near_depth_m:.2f}m "
        f"bearing={observation.bearing_deg:+.1f}deg "
        f"spread={observation.depth_spread_m * 100:.1f}cm"
    )
    cv2.putText(
        output, label, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.60,
        (0, 220, 255), 2, cv2.LINE_AA,
    )
    cv2.putText(
        output,
        "LIVE DOCKING - WATCH ROBOT" if live_motion
        else "OBSERVE ONLY - NO ROBOT COMMANDS",
        (16, height - 18),
        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA,
    )
    return output
