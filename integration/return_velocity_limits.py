"""Pure, proportional and gait-aware limits for the dedicated return navigation chain."""

import math


def entry_heading(start, target):
    """Patrol entrance is a region, not a dock with a mandatory final yaw."""
    dx, dy = target[0] - start[0], target[1] - start[1]
    if math.hypot(dx, dy) < 0.01:
        return math.radians(target[2])
    return math.atan2(dy, dx)


def limit_velocity(vx, wz, max_linear, max_angular):
    """Keep curvature and signs; invalid commands become zero, never faster."""
    values = (vx, wz, max_linear, max_angular)
    if not all(math.isfinite(value) for value in values):
        return 0.0, 0.0
    if max_linear <= 0.0 or max_angular <= 0.0:
        return 0.0, 0.0
    factor = min(
        1.0,
        max_linear / abs(vx) if vx else 1.0,
        max_angular / abs(wz) if wz else 1.0,
    )
    return vx * factor, wz * factor


def quadruped_gait_velocity(vx, wz, max_linear, max_angular, min_walk_vx=0.06):
    """Bound velocity without crushing Go2 forward walking into the <0.05 m/s stepping deadzone."""
    limited_v, limited_w = limit_velocity(vx, wz, max_linear, max_angular)
    if limited_v == 0.0:
        return 0.0, limited_w
    floor = min(abs(float(min_walk_vx)), abs(float(max_linear)))
    # If the controller explicitly commanded real walking (>= floor) and angular
    # clamping scaled linear speed into Go2's stepping-in-place deadzone, hold
    # the clean minimum walking speed unless a sharp turn (>= max_angular) is
    # dominating, in which case prefer pure in-place rotation.
    if abs(vx) >= floor and 0.0 < abs(limited_v) < floor:
        if abs(wz) >= max_angular * 1.5:
            return 0.0, math.copysign(max_angular, limited_w or wz)
        return math.copysign(floor, limited_v), limited_w
    return limited_v, limited_w


def closed_loop_walk_velocity(
    vx,
    wz,
    max_linear,
    max_angular,
    measured_vx=None,
    min_walk_vx=0.06,
    speed_feedback_gain=0.65,
):
    """结合实测前向速度抑制背臂质心前倾导致的超速前冲（只降不升、安全保守）。"""
    target_v, target_w = quadruped_gait_velocity(
        vx, wz, max_linear, max_angular, min_walk_vx=min_walk_vx
    )
    if (
        target_v <= 0.0
        or measured_vx is None
        or not math.isfinite(float(measured_vx))
        or not math.isfinite(float(speed_feedback_gain))
        or speed_feedback_gain <= 0.0
    ):
        return target_v, target_w
    excess = float(measured_vx) - target_v
    if excess <= 0.0:
        return target_v, target_w
    adjusted_v = max(0.0, target_v - float(speed_feedback_gain) * excess)
    return adjusted_v, target_w
