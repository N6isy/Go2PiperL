"""Dependency-light NumPy MLP inference and exact observation construction."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .contract import DEFAULT_Q, POLICY_CONTRACT, verify_file_hash


def projected_gravity_from_wxyz(quaternion: np.ndarray) -> np.ndarray:
    """Rotate world gravity [0, 0, -1] into the body frame.

    Unitree Go2 LowState and the training environment both use wxyz.
    """
    q = np.asarray(quaternion, dtype=np.float64)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("IMU 四元数无效")
    norm = float(np.linalg.norm(q))
    if not 0.8 <= norm <= 1.2:
        raise ValueError(f"IMU 四元数范数异常: {norm:.4f}")
    w, x, y, z = q / norm
    return np.asarray(
        [
            2.0 * (w * y - x * z),
            -2.0 * (y * z + w * x),
            2.0 * (x * x + y * y) - 1.0,
        ],
        dtype=np.float32,
    )


def build_observation(
    gyro_body: np.ndarray,
    quaternion_wxyz: np.ndarray,
    command: np.ndarray,
    joint_q_policy_order: np.ndarray,
    joint_dq_policy_order: np.ndarray,
    previous_raw_action: np.ndarray,
) -> np.ndarray:
    """Build the checkpoint's exact 45-D actor observation."""
    pieces = (
        np.asarray(gyro_body, dtype=np.float32) * 0.25,
        projected_gravity_from_wxyz(quaternion_wxyz),
        np.asarray(command, dtype=np.float32),
        np.asarray(joint_q_policy_order, dtype=np.float32) - DEFAULT_Q,
        np.asarray(joint_dq_policy_order, dtype=np.float32) * 0.05,
        np.asarray(previous_raw_action, dtype=np.float32),
    )
    expected_shapes = ((3,), (3,), (3,), (12,), (12,), (12,))
    for value, shape in zip(pieces, expected_shapes):
        if value.shape != shape:
            raise ValueError(f"观测项形状应为 {shape}，实际为 {value.shape}")
    observation = np.concatenate(pieces).astype(np.float32, copy=False)
    if observation.shape != (POLICY_CONTRACT.observation_size,):
        raise AssertionError(f"观测维数错误: {observation.shape}")
    if not np.all(np.isfinite(observation)):
        raise FloatingPointError("观测包含 NaN/Inf")
    return observation


def slew_velocity_command(
    current: np.ndarray,
    target: np.ndarray,
    *,
    dt: float,
    linear_rate: float,
    yaw_rate: float,
) -> np.ndarray:
    """Move a policy command toward its target without an instantaneous step."""
    current = np.asarray(current, dtype=np.float32)
    target = np.asarray(target, dtype=np.float32)
    if current.shape != (3,) or target.shape != (3,):
        raise ValueError("速度命令必须是 [vx, vy, wz]")
    if dt <= 0.0 or linear_rate <= 0.0 or yaw_rate <= 0.0:
        raise ValueError("命令变化率和 dt 必须大于 0")
    limits = np.asarray(
        [linear_rate * dt, linear_rate * dt, yaw_rate * dt], dtype=np.float32
    )
    return current + np.clip(target - current, -limits, limits)


class NumpyPolicy:
    """The exact exported actor: 45-512-256-128-12 with ELU activations."""

    def __init__(
        self,
        weights_path: Path,
        source_model_path: Path,
        *,
        model_sha256: str | None = None,
        numpy_weights_sha256: str | None = None,
    ):
        # Keep checking the copied TorchScript source as provenance even though
        # real-time inference uses the dependency-light NumPy representation.
        verify_file_hash(
            source_model_path,
            model_sha256 or POLICY_CONTRACT.model_sha256,
        )
        verify_file_hash(
            weights_path,
            numpy_weights_sha256 or POLICY_CONTRACT.numpy_weights_sha256,
        )
        with np.load(weights_path, allow_pickle=False) as weights:
            self._weights = tuple(
                (
                    np.asarray(weights[f"w{i}"], dtype=np.float32),
                    np.asarray(weights[f"b{i}"], dtype=np.float32),
                )
                for i in range(4)
            )
        expected = (
            ((512, 45), (512,)),
            ((256, 512), (256,)),
            ((128, 256), (128,)),
            ((12, 128), (12,)),
        )
        actual = tuple((weight.shape, bias.shape) for weight, bias in self._weights)
        if actual != expected:
            raise RuntimeError(f"MLP 权重形状错误: {actual}")
        probe = self.infer(np.zeros(POLICY_CONTRACT.observation_size, dtype=np.float32))
        if probe.shape != (POLICY_CONTRACT.action_size,):
            raise RuntimeError(f"模型输出应为 (12,)，实际为 {probe.shape}")

    def infer(self, observation: np.ndarray) -> np.ndarray:
        observation = np.asarray(observation, dtype=np.float32)
        if observation.shape != (POLICY_CONTRACT.observation_size,):
            raise ValueError(f"模型输入应为 (45,)，实际为 {observation.shape}")
        value = observation
        for weight, bias in self._weights[:-1]:
            value = weight @ value + bias
            negative = value < 0.0
            value[negative] = np.expm1(value[negative])
        weight, bias = self._weights[-1]
        action = np.asarray(weight @ value + bias, dtype=np.float32)
        if action.shape != (POLICY_CONTRACT.action_size,) or not np.all(np.isfinite(action)):
            raise FloatingPointError("策略输出形状错误或包含 NaN/Inf")
        return action
