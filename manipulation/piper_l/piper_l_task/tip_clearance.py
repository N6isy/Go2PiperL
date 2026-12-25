"""Independent stock-finger tip/plane height audit; never grants motion authority.

Use actual pinned CAD vertices, not the nominal TCP origin, when comparing a
vertical ruler reading. This diagnoses a discrepancy without changing TCP,
hand-eye calibration, object coordinates or descent distance.
"""
import math
from pathlib import Path
import struct

import numpy as np

from .geometry import transform, vector
from .tool_geometry import stock_gripper_geometry


def stl_vertices(path):
    data = Path(path).read_bytes()
    if len(data) < 84:
        raise ValueError('binary STL header missing')
    count = struct.unpack_from('<I', data, 80)[0]
    if not 1 <= count <= 1000000 or len(data) != 84 + 50 * count:
        raise ValueError('unexpected stock binary STL encoding')
    vertices = np.array([struct.unpack_from('<9f', data, 84 + 50*i + 12)
                         for i in range(count)], dtype=float).reshape(-1, 3)
    if not np.isfinite(vertices).all() or np.max(np.abs(vertices)) > .2:
        raise ValueError('stock finger CAD units/geometry invalid')
    return vertices


def stock_tip_clearance(base_from_flange, width_m, table_normal, offset_m):
    flange = transform(base_from_flange)
    normal = vector(table_normal)
    if abs(float(np.linalg.norm(normal)) - 1) > 1e-5 or normal[2] < .9:
        raise ValueError('upward unit table normal required')
    if not math.isfinite(offset_m):
        raise ValueError('finite table offset required')
    root = Path(__file__).resolve().parents[1]
    heights = []
    geometry = stock_gripper_geometry(width_m)
    for i, frame in enumerate(geometry['flange_from_fingers'], 1):
        vertices = stl_vertices(root / f'vendor/assets/agx_gripper/meshes/gripper_link{i}.stl')
        pose = flange @ frame
        world = vertices @ pose[:3, :3].T + pose[:3, 3]
        # A ruler measures vertical distance, rather than normal distance to
        # the slightly tilted fitted plane. Use the lowest modeled finger point.
        heights.append(float(np.min((world @ normal + offset_m) / normal[2])))
    return heights


def compare_height(predicted_m, measured_m, *, ruler_uncertainty_m=.005):
    if (not all(math.isfinite(v) for v in (predicted_m, measured_m, ruler_uncertainty_m))
            or not 0 < predicted_m < .6 or not 0 < measured_m < .6
            or not 0 <= ruler_uncertainty_m <= .005):
        raise ValueError('bounded physical height and ruler uncertainty required')
    difference = measured_m - predicted_m
    limit = .005 + ruler_uncertainty_m
    return dict(status='HEIGHT_CONSISTENT_REQUIRES_OTHER_PREFLIGHT' if abs(difference) <= limit
                else 'HEIGHT_DISCREPANCY_BLOCKS_CONTACT',
                predicted_tip_table_vertical_m=predicted_m,
                measured_tip_table_vertical_m=measured_m,
                signed_difference_m=difference, comparison_limit_m=limit,
                automatic_height_compensation_m=0., hardware_execution_permitted=False)
