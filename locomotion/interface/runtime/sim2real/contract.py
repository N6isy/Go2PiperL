"""The immutable deployment contract for the trained ATEC Go2 policy."""

from __future__ import annotations

import hashlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np


JOINT_NAMES = (
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
)

# This checkpoint's policy order and the official Go2 LowCmd indices are equal.
# Keeping the mapping explicit prevents an accidental implicit-order dependency.
POLICY_TO_SDK = np.asarray([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], dtype=np.int64)

DEFAULT_Q = np.asarray(
    [-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5],
    dtype=np.float32,
)
ACTION_SCALE = np.asarray([0.125, 0.25, 0.25] * 4, dtype=np.float32)

# Software target limits validated for the promoted policy.pt. Hip/thigh and calf flexion
# retain mechanical margin; calf extension uses the official mechanical bound
# so targets beyond the hard stop are always clipped.
SAFE_Q_MIN = np.asarray([-0.8, -0.5, -2.45] * 4, dtype=np.float32)
# The calf upper bound is the official MJCF mechanical limit. Targets that
# exceed it remain clipped; the controller never commands past the hard stop.
SAFE_Q_MAX = np.asarray([0.8, 1.6, -0.83776] * 4, dtype=np.float32)


@dataclass(frozen=True)
class PolicyContract:
    observation_size: int = 45
    action_size: int = 12
    policy_hz: float = 50.0
    model_sha256: str = "393e8cbc0dcf5ca69ce4ef7a77550ff54e42f1791c3efe0f4556df883e0148cf"
    numpy_weights_sha256: str = "3ba2c36ece5239282c2ce054add674b7289c4f42f1087869be1717ab7d6eb1e4"


POLICY_CONTRACT = PolicyContract()


def verify_file_hash(model_path: Path, expected_sha256: str) -> None:
    if not model_path.is_file():
        raise FileNotFoundError(f"找不到模型文件: {model_path}")
    digest = hashlib.sha256(model_path.read_bytes()).hexdigest()
    if digest != expected_sha256:
        raise RuntimeError(
            f"文件 SHA256 不匹配，拒绝控制实机: {model_path}\n"
            f"期望: {expected_sha256}\n实际: {digest}"
        )


def policy_to_sdk(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=np.float32)
    if values.shape != (12,):
        raise ValueError(f"关节向量必须是 (12,)，实际为 {values.shape}")
    sdk = np.empty(12, dtype=np.float32)
    sdk[POLICY_TO_SDK] = values
    return sdk


def sdk_to_policy(values: np.ndarray) -> np.ndarray:
    values = np.asarray(values, dtype=np.float32)
    if values.shape != (12,):
        raise ValueError(f"关节向量必须是 (12,)，实际为 {values.shape}")
    return values[POLICY_TO_SDK]


def raw_action_to_joint_target(raw_action: np.ndarray) -> np.ndarray:
    raw_action = np.asarray(raw_action, dtype=np.float32)
    if raw_action.shape != (12,) or not np.all(np.isfinite(raw_action)):
        raise ValueError("策略动作必须是有限的 (12,) 向量")
    return DEFAULT_Q + ACTION_SCALE * raw_action


def joint_target_to_equivalent_action(joint_target: np.ndarray) -> np.ndarray:
    """Convert the position target actually sent to its policy-action equivalent."""
    joint_target = np.asarray(joint_target, dtype=np.float32)
    if joint_target.shape != (12,) or not np.all(np.isfinite(joint_target)):
        raise ValueError("关节目标必须是有限的 (12,) 向量")
    return (joint_target - DEFAULT_Q) / ACTION_SCALE
