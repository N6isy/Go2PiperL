"""Missing calibration blocks hardware; no enable/home/CAN API is exposed."""
from __future__ import annotations

import numpy as np
from .geometry import transform
from .model import PiperLModel

MATRICES = ("go2_from_arm", "flange_from_tcp", "flange_from_camera_optical")
JOINT_POSES = ("carry_joints_rad", "stowed_joints_rad", "observe_joints_rad")
CHECKS = ("camera_intrinsics_verified", "gravity_and_ground_verified",
          "go2_and_camera_collision_scene_verified", "gripper_gap_and_force_verified",
          "joint_sign_zero_and_firmware_verified", "feedback_source_freshness_verified",
          "power_payload_mount_verified")


def hardware_blockers(config):
    blockers = []
    if config.get("arm_type") != "piper_l" or config.get("effector_type") != "agx_gripper":
        blockers.append("wrong arm/effector model")
    c = config.get("calibration", {})
    for key in MATRICES:
        try:
            transform(c.get(key))
        except (ValueError, TypeError):
            blockers.append("missing/invalid calibration: "+key)
    for key in CHECKS:
        if c.get(key) is not True:
            blockers.append("not commissioned: "+key)
    model = PiperLModel(flange_from_tcp=np.eye(4))
    for key in JOINT_POSES:
        try:
            model.validate(c.get(key))
        except (ValueError, TypeError):
            blockers.append("missing/invalid PiPER-L joint pose: "+key)
    if config.get("allow_hardware_execution") is not True:
        blockers.append("hardware execution explicitly disabled")
    # Even manually checking every box cannot enable this offline release.
    blockers.append("v0.1 has no commissioned real executor; do not connect to live mission")
    return blockers
