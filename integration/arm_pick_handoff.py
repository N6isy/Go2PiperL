"""Pure helpers for the automatic Go2-to-D1 pick handoff."""

from __future__ import annotations

import math


CANONICAL_STOWED = (0.0, -1.54, 1.55, 0.0, 0.0, 0.0)


def arm_pick_seed(
    target_side: str,
    *,
    forward_m: float,
    lateral_m: float,
    height_m: float,
) -> tuple[float, float, float]:
    """Return a coarse D1 ``base_link`` seed for the post-turn target side.

    D1 uses +Y on the arm's left and -Y on its right.  ``lateral_m`` is
    deliberately unsigned so a configuration typo cannot silently invert the
    side selected by the obstacle-aware Go2 turn.
    """

    if target_side not in ("left", "right"):
        raise ValueError(f"unsupported target side: {target_side!r}")
    values = (forward_m, lateral_m, height_m)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("arm pick seed coordinates must be finite")
    if lateral_m <= 0.0:
        raise ValueError("arm pick lateral distance must be positive")
    y = lateral_m if target_side == "left" else -lateral_m
    return float(forward_m), float(y), float(height_m)


def body_point_to_odom(
    point_body: tuple[float, float, float] | list[float],
    *,
    robot_x_m: float,
    robot_y_m: float,
    robot_yaw_rad: float,
) -> tuple[float, float, float]:
    """Freeze a front-RGB-D target in odom while Go2 stages for the arm."""

    if len(point_body) != 3:
        raise ValueError("body target point must contain three coordinates")
    x, y, z = (float(value) for value in point_body)
    values = (x, y, z, robot_x_m, robot_y_m, robot_yaw_rad)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("target and robot pose must be finite")
    cosine = math.cos(robot_yaw_rad)
    sine = math.sin(robot_yaw_rad)
    return (
        float(robot_x_m) + cosine * x - sine * y,
        float(robot_y_m) + sine * x + cosine * y,
        z,
    )


def odom_point_to_body(
    point_odom: tuple[float, float, float] | list[float],
    *,
    robot_x_m: float,
    robot_y_m: float,
    robot_yaw_rad: float,
) -> tuple[float, float, float]:
    """Express a frozen target in Go2's current +forward/+left body frame."""

    if len(point_odom) != 3:
        raise ValueError("odom target point must contain three coordinates")
    x, y, z = (float(value) for value in point_odom)
    values = (x, y, z, robot_x_m, robot_y_m, robot_yaw_rad)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("target and robot pose must be finite")
    dx = x - float(robot_x_m)
    dy = y - float(robot_y_m)
    cosine = math.cos(robot_yaw_rad)
    sine = math.sin(robot_yaw_rad)
    return (cosine * dx + sine * dy, -sine * dx + cosine * dy, z)


def dynamic_lateral_pick_seed(
    target_side: str,
    target_body: tuple[float, float, float] | list[float],
    *,
    fallback_forward_m: float,
    fallback_lateral_m: float,
    height_m: float,
    minimum_lateral_m: float = 0.25,
    maximum_lateral_m: float = 0.55,
    maximum_forward_error_m: float = 0.20,
) -> tuple[tuple[float, float, float], str]:
    """Use a checked live lateral seed, or retain the commissioned fallback.

    The front-camera point is only a coarse observation hint.  D1 wrist
    perception still reacquires the object before planning or descent.
    """

    fallback = arm_pick_seed(
        target_side,
        forward_m=fallback_forward_m,
        lateral_m=fallback_lateral_m,
        height_m=height_m,
    )
    if len(target_body) != 3:
        return fallback, "fixed_fallback:invalid_target_dimension"
    x, y, _ = (float(value) for value in target_body)
    if not all(math.isfinite(value) for value in (x, y)):
        return fallback, "fixed_fallback:non_finite_target"
    expected_sign = 1.0 if target_side == "left" else -1.0
    if expected_sign * y <= 0.0:
        return fallback, "fixed_fallback:target_side_mismatch"
    if not minimum_lateral_m <= abs(y) <= maximum_lateral_m:
        return fallback, "fixed_fallback:lateral_outside_safe_window"
    if abs(x) > maximum_forward_error_m:
        return fallback, "fixed_fallback:forward_outside_safe_window"
    return (float(fallback_forward_m), y, float(height_m)), "front_rgbd_odom_lateral"


def pick_result_error(
    *,
    action_status: int,
    action_succeeded_status: int,
    success: bool,
    final_task_state: int,
    ready_carry_state: int,
    payload_state: int,
    payload_held_state: int,
) -> str | None:
    """Validate that a completed full-pick result is safe for Go2 stand-up."""

    if action_status != action_succeeded_status:
        return f"action_status_{action_status}"
    if not success:
        return "result_success_false"
    if final_task_state != ready_carry_state:
        return f"final_task_state_{final_task_state}"
    if payload_state != payload_held_state:
        return f"payload_state_{payload_state}"
    return None


def stowed_maximum_delta(
    joints: tuple[float, ...] | list[float],
    reference: tuple[float, ...] = CANONICAL_STOWED,
) -> float:
    """Return the maximum Joint0..5 distance from canonical STOWED."""

    if len(joints) != len(reference):
        raise ValueError("six arm joint positions are required")
    values = tuple(float(value) for value in joints)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("arm joint positions must be finite")
    return max(abs(value - target) for value, target in zip(values, reference))
