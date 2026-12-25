"""Pure payload validation for upstream agx_arm_ros; NEVER publishes commands.

JointState arm angles are rad; gripper position is full opening in m, not one
finger travel. Native SDK/CAN encodings stay inside the official driver.
"""
from dataclasses import dataclass
import math
import numpy as np

from .model import PiperLModel

JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 7))


def ordered_joint_feedback(names, positions):
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError("ambiguous feedback name/position mapping")
    values = dict(zip(names, positions))
    if not set(JOINT_NAMES) <= values.keys():
        raise ValueError("six PiPER-L arm joints required; D1 names are not interchangeable")
    joints = [values[name] for name in JOINT_NAMES]
    return PiperLModel(flange_from_tcp=np.eye(4)).validate(joints).tolist()


def arm_command_payload(joints_rad):
    q = PiperLModel(flange_from_tcp=np.eye(4)).validate(joints_rad)
    return {"name": list(JOINT_NAMES), "position": q.tolist(), "units": "rad",
            "published": False}


def gripper_command_payload(full_opening_m, effort_n):
    if not (math.isfinite(full_opening_m) and math.isfinite(effort_n)
            and 0 <= full_opening_m <= .10 and 0 < effort_n <= 10.):
        raise ValueError("invalid provisional gripper command; actual force needs commissioning")
    return {"name": ["gripper"], "position": [full_opening_m], "effort": [effort_n],
            "units": {"position": "full_opening_m", "effort": "N"}, "published": False}


@dataclass(frozen=True)
class IntegrationOutcome:
    """Boundary to future Go2 handoff; mock outcomes cannot authorize real base motion."""
    class_name: str
    folded_verified: bool
    payload: str  # held / empty / unknown
    simulation: bool
    arm_fault: bool = False

    def real_transport_ready(self):
        return (self.simulation is False and self.arm_fault is False
                and self.folded_verified is True and self.payload in ("held", "empty"))
