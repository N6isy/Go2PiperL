"""Conservative visible-space estimate for choosing a post-center turn side."""

from __future__ import annotations

import math

import numpy as np


def choose_turn_direction(
    left_m: float | None,
    right_m: float | None,
    minimum_m: float,
) -> tuple[float, str, str, float] | None:
    """Choose turn sign/direction/target-side/clearance; prefer left on a tie."""

    candidates = []
    if left_m is not None and np.isfinite(left_m) and left_m >= minimum_m:
        candidates.append((float(left_m), 1.0, "left", "right"))
    if right_m is not None and np.isfinite(right_m) and right_m >= minimum_m:
        candidates.append((float(right_m), -1.0, "right", "left"))
    if not candidates:
        return None
    candidates.sort(key=lambda item: (round(item[0], 1), item[1]), reverse=True)
    clearance, sign, direction, target_side = candidates[0]
    return sign, direction, target_side, clearance


def visible_turn_clearances(
    depth_m: np.ndarray,
    *,
    intrinsics=None,
    camera_mount=None,
) -> dict[str, float | None]:
    """Return robust near-depth clearances in the front-left/right image sectors.

    This is deliberately named *visible* clearance: one forward D435 cannot
    certify the rear half of the robot's swept footprint.
    """

    depth = np.asarray(depth_m, dtype=np.float32)
    if depth.ndim != 2 or depth.size == 0:
        return {"left_m": None, "right_m": None}
    height, width = depth.shape
    y1, y2 = int(0.15 * height), max(int(0.72 * height), 1)
    sector_slices = {
        # Optical image left corresponds to robot-body +Y (left).
        "left_m": (slice(y1, y2), slice(0, max(int(0.42 * width), 1))),
        "right_m": (
            slice(y1, y2),
            slice(min(int(0.58 * width), width - 1), width),
        ),
    }
    result: dict[str, float | None] = {}
    for name, region in sector_slices.items():
        sector = depth[region]
        valid_mask = np.isfinite(sector) & (sector >= 0.15) & (sector <= 4.0)
        raw_valid_count = int(valid_mask.sum())
        clearance_values = sector
        if intrinsics is not None and camera_mount is not None:
            rows, columns = np.indices(sector.shape, dtype=np.float32)
            rows += float(region[0].start)
            columns += float(region[1].start)

            x_right = (
                (columns - float(intrinsics.cx))
                * sector
                / float(intrinsics.fx)
            )
            y_down = (
                (rows - float(intrinsics.cy))
                * sector
                / float(intrinsics.fy)
            )

            pitch = math.radians(float(camera_mount.pitch_down_deg))
            forward = (
                float(camera_mount.forward_offset_m)
                + sector * math.cos(pitch)
                - y_down * math.sin(pitch)
            )
            lateral = float(camera_mount.lateral_offset_m) - x_right
            up = (
                float(camera_mount.height_m)
                - sector * math.sin(pitch)
                - y_down * math.cos(pitch)
            )

            range_values = np.hypot(forward, lateral)

            # Raw valid depth that projects in front of the robot.
            visible_mask = valid_mask & (forward >= 0.05)

            # Floor support establishes that this side is actually observed.
            # The current real-camera calibration places floor returns roughly
            # in this band; floor itself is NOT treated as an obstacle.
            floor_mask = (
                visible_mask
                & (up >= -0.30)
                & (up < 0.08)
            )

            # Returns in the robot collision-height band are obstacles and
            # therefore may only reduce the estimated visible clearance.
            obstacle_mask = (
                visible_mask
                & (up >= 0.08)
                & (up <= 1.20)
            )

            floor_values = range_values[floor_mask]
            obstacle_values = range_values[obstacle_mask]

            minimum_floor_samples = max(200, int(sector.size * 0.05))
            # Keep a much smaller threshold for obstacles so thin/small objects
            # are not ignored merely because they occupy little image area.
            minimum_obstacle_samples = max(
                20, int(sector.size * 0.00025)
            )

            if floor_values.size < minimum_floor_samples:
                result[name] = None
                if __import__("os").environ.get("TURN_CLEARANCE_DEBUG") == "1":
                    print(
                        f"[TURN_CLEARANCE_DEBUG] {name}: UNKNOWN "
                        f"floor={floor_values.size}/{minimum_floor_samples} "
                        f"obstacle={obstacle_values.size}"
                    )
                continue

            # Conservative visible-free-space lower bound.
            floor_clearance = float(np.quantile(floor_values, 0.10))
            clearance = floor_clearance

            if obstacle_values.size >= minimum_obstacle_samples:
                obstacle_clearance = float(
                    np.quantile(obstacle_values, 0.10)
                )
                clearance = min(clearance, obstacle_clearance)
            else:
                obstacle_clearance = None

            result[name] = clearance

            if __import__("os").environ.get("TURN_CLEARANCE_DEBUG") == "1":
                print(
                    f"[TURN_CLEARANCE_DEBUG] {name}: "
                    f"floor={floor_values.size} "
                    f"floor_q10={floor_clearance:.3f} "
                    f"obstacle={obstacle_values.size} "
                    f"obstacle_q10="
                    f"{'none' if obstacle_clearance is None else f'{obstacle_clearance:.3f}'} "
                    f"clearance={clearance:.3f}"
                )
            continue

        # Generic depth-only fallback used by existing unit tests and
        # non-mounted-camera callers.
        valid = clearance_values[valid_mask]
        minimum_samples = max(200, int(sector.size * 0.05))
        result[name] = (
            float(np.quantile(valid, 0.10))
            if valid.size >= minimum_samples
            else None
        )

    return result
