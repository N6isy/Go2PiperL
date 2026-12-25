"""Offline acceptance predicates for a future driver; never sends commands.

Driver receipt/Action success is not endpoint evidence. Original source clocks
must already be mapped to this monotonic time base by a commissioned adapter.
"""
from dataclasses import dataclass
import math
import numpy as np

from .interface_contract import ordered_joint_feedback, JOINT_NAMES
from .model import PiperLModel


def validate_trajectory(message, *, velocity_scaling=.1, max_step_rad=.15):
    model = PiperLModel(flange_from_tcp=np.eye(4))
    if not (math.isfinite(velocity_scaling) and 0 < velocity_scaling <= .2
            and math.isfinite(max_step_rad) and 0 < max_step_rad <= .3):
        raise ValueError("invalid provisional execution limits")
    names, points = message["joint_names"], message["points"]
    if set(names) != set(JOINT_NAMES) or len(names) != 6 or not points:
        raise ValueError("trajectory must contain exactly six named arm joints")
    previous, previous_time = None, -1.
    for point in points:
        q = np.asarray(ordered_joint_feedback(names, point["positions"]))
        stamp = point["time_from_start_s"]
        if not math.isfinite(stamp) or stamp < 0 or stamp <= previous_time:
            raise ValueError("trajectory times must increase strictly")
        if previous is not None:
            delta = np.abs(q-previous)
            if np.max(delta) > max_step_rad:
                raise ValueError("trajectory discontinuity")
            if np.any(delta/(stamp-previous_time) > np.array(model.velocities)*velocity_scaling+1e-9):
                raise ValueError("trajectory exceeds scaled URDF velocity")
        # Optional polynomial derivatives cannot contradict conservative limits.
        if "velocities" in point:
            v = np.asarray(point["velocities"], float)
            limits = dict(zip(JOINT_NAMES, model.velocities))
            if (v.shape != (6,) or not np.isfinite(v).all()
                    or any(abs(x) > limits[n]*velocity_scaling for n, x in zip(names, v))):
                raise ValueError("invalid point velocities")
        previous, previous_time = q, stamp
    return {"valid_numeric_trajectory": True, "collision_checked": False,
            "acceleration_and_controller_interpolation_verified": False,
            "hardware_execution_permitted": False, "points": len(points)}


@dataclass(frozen=True)
class JointSample:
    sequence: int
    source_time_s: float
    received_time_s: float
    names: tuple
    positions: tuple
    controller_fault: bool = False


class EndpointMonitor:
    """Requires fresh, increasing source samples inside tolerance for a dwell."""
    def __init__(self, goal, *, tolerance_rad=.035, dwell_s=.3, max_age_s=.5):
        self.goal = PiperLModel(flange_from_tcp=np.eye(4)).validate(goal)
        if not all(math.isfinite(x) and x > 0 for x in (tolerance_rad, dwell_s, max_age_s)):
            raise ValueError("positive finite monitor settings required")
        self.tolerance, self.dwell, self.max_age = tolerance_rad, dwell_s, max_age_s
        self.sequence, self.source_time, self.inside_since = -1, -math.inf, None
        self.last_error_rad = None

    def update(self, sample, now):
        fresh = (type(sample.sequence) is int and sample.sequence > self.sequence
                 and all(math.isfinite(v) for v in (now, sample.source_time_s, sample.received_time_s))
                 and sample.source_time_s > self.source_time
                 and 0 <= now-sample.source_time_s <= self.max_age
                 and 0 <= now-sample.received_time_s <= self.max_age)
        if not fresh or sample.controller_fault:
            self.inside_since = None
            raise ValueError("stale/repeated/future feedback or controller fault")
        try:
            actual = np.array(ordered_joint_feedback(sample.names, sample.positions))
        except Exception:
            self.inside_since = None
            raise
        if sample.source_time_s-self.source_time > self.max_age:
            self.inside_since = None
        self.sequence, self.source_time = sample.sequence, sample.source_time_s
        self.last_error_rad = float(np.max(np.abs(actual-self.goal)))
        if self.last_error_rad > self.tolerance:
            self.inside_since = None
            return False
        if self.inside_since is None:
            self.inside_since = sample.source_time_s
        return sample.source_time_s-self.inside_since >= self.dwell
