#!/usr/bin/env python3
"""Pure decision policy for the return-navigation start maneuver.

This module deliberately contains no ROS imports.  The policy can therefore be
unit-tested without connecting to a robot, while the caller remains responsible
for executing every selected maneuver through Nav2 collision-checked actions.
"""

from __future__ import annotations

import math
from collections.abc import Mapping


FRONT_CLEAR_M = 0.75
REAR_BACKUP_CLEAR_M = 0.90


def usable_scan_range(
    raw_range: float, range_min: float, range_max: float
) -> float | None:
    """Convert one LaserScan sample to a conservative usable clearance.

    The Go2 pointcloud-to-laserscan node is configured with ``use_inf=True``;
    positive infinity therefore means that the ray is clear through
    ``range_max``. NaN, negative infinity and out-of-contract finite values do
    not authorize motion.
    """

    value = float(raw_range)
    minimum = float(range_min)
    maximum = float(range_max)
    if not math.isfinite(minimum) or not math.isfinite(maximum):
        return None
    if minimum < 0.0 or maximum <= minimum:
        return None
    if math.isinf(value):
        return maximum if value > 0.0 else None
    if not math.isfinite(value) or value < minimum or value > maximum:
        return None
    return value


def choose_start_maneuver(
    clearances: Mapping[str, float], heading_error_rad: float | None
) -> str:
    """Select a checked start maneuver; invalid input always yields ``stop``.

    A clear front sector is handed to the curvature-constrained Smac Hybrid
    path planner. If the front is blocked, this policy permits one short Nav2
    BackUp only when the rear is checked clear. In-place Spin is deliberately
    not selected because real Go2 testing showed stepping and odometry yaw
    drift instead of a reliable body turn. Invalid or incomplete sensor input
    is a stop decision, never permission to move.
    """

    names = ("front", "left", "right", "rear")
    try:
        values = {name: float(clearances[name]) for name in names}
    except (KeyError, TypeError, ValueError):
        return "stop"
    if any(not math.isfinite(value) or value < 0.0 for value in values.values()):
        return "stop"

    if heading_error_rad is None:
        return "stop"
    error = float(heading_error_rad)
    if not math.isfinite(error):
        return "stop"

    if values["front"] >= FRONT_CLEAR_M:
        return "none"

    if values["rear"] >= REAR_BACKUP_CLEAR_M:
        return "backup"
    return "stop"
