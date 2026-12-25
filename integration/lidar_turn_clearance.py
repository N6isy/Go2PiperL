"""Direction-specific rotational and translational Go2 footprint checks."""

from __future__ import annotations

import math

import numpy as np


def swept_footprint_clearance(
    points_body_xyz: np.ndarray,
    *,
    turn_sign: float,
    turn_degrees: float = 90.0,
    half_length_m: float = 0.48,
    half_width_m: float = 0.25,
    minimum_height_from_base_m: float = -0.22,
    maximum_height_from_base_m: float = 0.65,
) -> float:
    """Return minimum XY gap from obstacles to a rotating rectangular footprint."""

    points = np.asarray(points_body_xyz, dtype=np.float32).reshape(-1, 3)
    if points.size == 0:
        return float("inf")
    finite = np.all(np.isfinite(points), axis=1)
    height = (points[:, 2] >= minimum_height_from_base_m) & (
        points[:, 2] <= maximum_height_from_base_m
    )
    points = points[finite & height]
    if points.size == 0:
        return float("inf")

    # Suppress returns from the robot itself at its initial pose. Obstacles
    # cannot legitimately occupy this space before the turn begins.
    self_return = (np.abs(points[:, 0]) <= half_length_m) & (
        np.abs(points[:, 1]) <= half_width_m
    )
    points = points[~self_return]
    if points.size == 0:
        return float("inf")

    minimum = float("inf")
    samples = max(10, int(abs(turn_degrees) / 5.0) + 1)
    for angle in np.linspace(0.0, math.radians(turn_degrees), samples):
        angle *= 1.0 if turn_sign >= 0.0 else -1.0
        cosine, sine = math.cos(angle), math.sin(angle)
        # Fixed odom obstacle expressed in the body frame after body yaw angle.
        x_rot = cosine * points[:, 0] + sine * points[:, 1]
        y_rot = -sine * points[:, 0] + cosine * points[:, 1]
        dx = np.maximum(np.abs(x_rot) - half_length_m, 0.0)
        dy = np.maximum(np.abs(y_rot) - half_width_m, 0.0)
        gaps = np.hypot(dx, dy)
        minimum = min(minimum, float(np.quantile(gaps, 0.02)))
    return minimum


def translated_footprint_clearance(
    points_body_xyz: np.ndarray,
    *,
    forward_distance_m: float,
    half_length_m: float = 0.48,
    half_width_m: float = 0.25,
    minimum_height_from_base_m: float = -0.22,
    maximum_height_from_base_m: float = 0.65,
) -> float:
    """Return the minimum XY gap during a straight forward footprint sweep."""

    points = np.asarray(points_body_xyz, dtype=np.float32).reshape(-1, 3)
    if points.size == 0:
        return float("inf")
    finite = np.all(np.isfinite(points), axis=1)
    height = (points[:, 2] >= minimum_height_from_base_m) & (
        points[:, 2] <= maximum_height_from_base_m
    )
    points = points[finite & height]
    if points.size == 0:
        return float("inf")
    self_return = (np.abs(points[:, 0]) <= half_length_m) & (
        np.abs(points[:, 1]) <= half_width_m
    )
    points = points[~self_return]
    if points.size == 0:
        return float("inf")

    minimum = float("inf")
    samples = max(3, int(abs(forward_distance_m) / 0.02) + 1)
    for displacement in np.linspace(0.0, forward_distance_m, samples):
        x_shifted = points[:, 0] - displacement
        dx = np.maximum(np.abs(x_shifted) - half_length_m, 0.0)
        dy = np.maximum(np.abs(points[:, 1]) - half_width_m, 0.0)
        gaps = np.hypot(dx, dy)
        minimum = min(minimum, float(np.quantile(gaps, 0.02)))
    return minimum


def odom_points_to_body(
    points_odom_xyz: np.ndarray,
    *,
    robot_x_m: float,
    robot_y_m: float,
    robot_z_m: float,
    robot_yaw_rad: float,
) -> np.ndarray:
    """Express odom-frame xyz points in the current Go2 body frame."""

    points = np.asarray(points_odom_xyz, dtype=np.float32).reshape(-1, 3)
    dx = points[:, 0] - float(robot_x_m)
    dy = points[:, 1] - float(robot_y_m)
    cosine, sine = math.cos(robot_yaw_rad), math.sin(robot_yaw_rad)
    return np.column_stack(
        (
            cosine * dx + sine * dy,
            -sine * dx + cosine * dy,
            points[:, 2] - float(robot_z_m),
        )
    )
