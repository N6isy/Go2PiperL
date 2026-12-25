"""Portable class-constrained candidate geometry, separated from D1 actuators.

Retains cube quarter-turn symmetry, zucchini perpendicular closing, bowl-rim
search and downstream pregrasp/grasp/lift checks. Distances are provisional task
settings, not verified PiPER-L grasps. No joint targets are copied from D1.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from .geometry import downward_pose, unit, vector

CLASSES = ("yellow_cube", "zucchini", "bowl")


@dataclass(frozen=True)
class ObjectGeometry:
    class_name: str
    frame: str
    surface_center_m: tuple[float, float, float]
    axis: tuple[float, float, float]
    width_m: float
    radius_m: float = 0.
    rim_thickness_m: float = 0.
    depth_verified: bool = True


@dataclass(frozen=True)
class Candidate:
    class_name: str
    frame: str
    pregrasp: np.ndarray
    grasp: np.ndarray
    lift: np.ndarray
    opening_m: float


def candidates(obj, expected_class, *, gravity_up=(0., 0., 1.),
               pregrasp_m=.08, insertion_m=.012, lift_m=.10, max_opening_m=.10):
    if expected_class not in CLASSES or obj.class_name != expected_class:
        raise ValueError("expected-class lock mismatch; no other object fallback")
    if not obj.depth_verified or obj.frame != "piper_l_base":
        raise ValueError("fresh verified geometry in piper_l_base required")
    if not all(math.isfinite(v) for v in (obj.width_m, obj.radius_m, obj.rim_thickness_m,
                                          pregrasp_m, insertion_m, lift_m, max_opening_m)):
        raise ValueError("nonfinite object/config geometry")
    if not (0 < obj.width_m <= .5 and .01 <= pregrasp_m <= .20
            and 0 <= insertion_m <= .03 and .02 <= lift_m <= .20
            and 0 < max_opening_m <= .10):
        raise ValueError("invalid provisional grasp dimensions")
    up = unit(gravity_up)
    center = vector(obj.surface_center_m)
    axis = vector(obj.axis) - np.dot(obj.axis, up) * up
    axis = unit(axis)
    across = unit(np.cross(up, axis))
    if obj.class_name == "yellow_cube":
        contacts = [(center, v) for v in (axis, across, -axis, -across)]
        opening = obj.width_m + .01
    elif obj.class_name == "zucchini":
        contacts = [(center, across), (center, -across)]
        opening = obj.width_m + .01
    else:
        if not .02 <= obj.radius_m <= .15 or not 0 < obj.rim_thickness_m <= .03:
            raise ValueError("measured bowl radius and rim thickness required")
        contacts = []
        for angle in np.linspace(0, 2*math.pi, 8, endpoint=False):
            radial = math.cos(angle)*axis + math.sin(angle)*across
            contacts.append((center+obj.radius_m*radial, radial))
        opening = obj.rim_thickness_m + .012
    if opening > max_opening_m:
        raise ValueError("object exceeds configured gripper opening; never silently clamp")
    return [Candidate(obj.class_name, obj.frame,
                      downward_pose(point+pregrasp_m*up, closing, up),
                      downward_pose(point-insertion_m*up, closing, up),
                      downward_pose(point+(lift_m-insertion_m)*up, closing, up), opening)
            for point, closing in contacts]
