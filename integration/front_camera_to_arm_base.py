#!/usr/bin/env python3
"""Convert a Go2 front-camera optical point into the D1 arm base frame."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any, Sequence

import yaml


DEFAULT_CALIBRATION = (
    Path(__file__).resolve().parent
    / "calibration"
    / "go2_front_to_d1_base_20260910.yaml"
)


def load_calibration(path: Path = DEFAULT_CALIBRATION) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        document = yaml.safe_load(stream)
    transform = document.get("transform", {})
    matrix = transform.get("rotation_matrix")
    translation = transform.get("translation_xyz_m")
    if (
        not isinstance(matrix, list)
        or len(matrix) != 3
        or any(not isinstance(row, list) or len(row) != 3 for row in matrix)
        or not isinstance(translation, list)
        or len(translation) != 3
    ):
        raise ValueError(f"invalid rigid transform in {path}")
    return document


def front_optical_to_arm_base(
    point_xyz_m: Sequence[float], calibration: dict[str, Any]
) -> tuple[float, float, float]:
    """Apply p_base = R_base_from_front * p_front + t_base_from_front.

    Input axes follow RealSense optical convention: +X right, +Y down,
    +Z forward. Output coordinates are in the D1 ``base_link`` frame.
    """

    if len(point_xyz_m) != 3:
        raise ValueError("point must contain exactly x, y, z")
    transform = calibration["transform"]
    rotation = transform["rotation_matrix"]
    translation = transform["translation_xyz_m"]
    point = tuple(float(value) for value in point_xyz_m)
    return tuple(
        sum(float(rotation[row][column]) * point[column] for column in range(3))
        + float(translation[row])
        for row in range(3)
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("x", type=float, help="front optical X in metres (+right)")
    parser.add_argument("y", type=float, help="front optical Y in metres (+down)")
    parser.add_argument("z", type=float, help="front optical Z in metres (+forward)")
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    args = parser.parse_args()

    calibration = load_calibration(args.calibration)
    result = front_optical_to_arm_base((args.x, args.y, args.z), calibration)
    parent = calibration["transform"]["parent_frame"]
    print(f"{parent}: x={result[0]:.6f} y={result[1]:.6f} z={result[2]:.6f} m")
    print(
        "PickObject target YAML: "
        f"{{header: {{frame_id: {parent}}}, point: "
        f"{{x: {result[0]:.6f}, y: {result[1]:.6f}, z: {result[2]:.6f}}}}}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

