"""Reuse existing RGB-D fitting/matching through its ROS-independent interface.

The launcher adds the explicit existing adapter source directory; no duplicate
model weights, D1 TF, D1 limits or camera drivers are copied.
"""
from __future__ import annotations

import math
import numpy as np
from d1_perception_adapter import (fit_bowl_circle_on_plane, fit_ground_plane_ransac,
    fit_square_on_plane, fit_zucchini_axis_on_plane, match_target_detection,
    select_fresh_rgbd_pair, undistorted_rays, intersect_rays_with_plane)
from .geometry import point_in_frame, transform, vector
from .strategies import CLASSES


def locked_detection(detections, expected_class, pixel, hint_camera,
                     *, frame_age_s, max_age_s=.5, min_confidence=.6):
    if expected_class not in CLASSES:
        raise ValueError("unknown expected class")
    if (not math.isfinite(frame_age_s) or not 0 <= frame_age_s <= max_age_s
            or not math.isfinite(max_age_s) or not 0 < max_age_s <= 1.):
        raise ValueError("stale/invalid wrist RGB-D frame")
    # Existing matching helper can otherwise accept NaN confidence/position;
    # sanitize before reuse rather than editing the live D1 implementation.
    usable = [d for d in detections if math.isfinite(float(d.confidence))
              and d.position_camera_m is not None
              and np.asarray(d.position_camera_m).shape == (3,)
              and np.isfinite(d.position_camera_m).all()]
    result = match_target_detection(usable, pixel, vector(hint_camera), 80.,
                                   allowed_class_names=[expected_class], min_confidence=min_confidence)
    if result is None:
        raise ValueError("no depth-verified target of locked class")
    return result.detection


def camera_point_to_base(point, base_from_camera):
    if base_from_camera is None:
        raise ValueError("new PiPER-L D435i hand-eye calibration required")
    return point_in_frame(transform(base_from_camera), point)
