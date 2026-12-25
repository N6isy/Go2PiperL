"""Go2 四足正运动学、免拆机分轴称重质心反算与多刚体惯量配平模块。

坐标系约定：全部统一在 Go2 官方 `base` 坐标系下：
- 原点：前后髋关节轴中心 (x=0)、左右对称中心 (y=0)、四髋滚转轴平面 (z=0)；
- +X 向前（狗头最前端 x=+0.340 m），+Y 向左，+Z 向上（背壳顶面 z≈+0.058 m）。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Sequence

import numpy as np


# Go2 官方运动学几何常量（来自 go2_description.urdf / go2.xml）
GO2_HIP_X = 0.1934
GO2_HIP_Y = 0.0465
GO2_THIGH_Y_OFFSET = 0.0955
GO2_THIGH_LEN = 0.213
GO2_CALF_LEN = 0.213
GO2_FOOT_X_OFFSET = -0.002


def rpy_to_rotmat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF 标准外旋 RPY (X-Y-Z) 转 3x3 旋转矩阵 R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def rotmat_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    """3x3 旋转矩阵转单位四元数 (w, x, y, z)，与 MuJoCo quat 约定严格一致。"""
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    trace = float(R[0, 0] + R[1, 1] + R[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    q /= np.linalg.norm(q)
    if q[0] < 0.0:
        q = -q
    return q


def quat_wxyz_to_rotmat(quat_wxyz: Sequence[float]) -> np.ndarray:
    """单位四元数 (w, x, y, z) 转 3x3 旋转矩阵。"""
    q = np.asarray(quat_wxyz, dtype=np.float64)
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def box_inertia(mass: float, dims_xyz: Sequence[float]) -> np.ndarray:
    """均质长方体绕质心主轴转动惯量对角矩阵 (kg*m^2)。"""
    lx, ly, lz = [float(v) for v in dims_xyz]
    ixx = mass * (ly * ly + lz * lz) / 12.0
    iyy = mass * (lx * lx + lz * lz) / 12.0
    izz = mass * (lx * lx + ly * ly) / 12.0
    return np.diag([max(ixx, 1e-6), max(iyy, 1e-6), max(izz, 1e-6)])


def compute_go2_foot_positions_in_base(q_leg_sdk12: Sequence[float]) -> dict[str, np.ndarray]:
    """按 SDK 顺序 (FR, FL, RR, RL) 计算四足球心在 Go2 base 坐标系下的精确 3D 坐标 (m)。"""
    q = np.asarray(q_leg_sdk12, dtype=np.float64).reshape(12)
    legs = (
        ("FR", +1.0, -1.0, 0),
        ("FL", +1.0, +1.0, 3),
        ("RR", -1.0, -1.0, 6),
        ("RL", -1.0, +1.0, 9),
    )
    feet: dict[str, np.ndarray] = {}
    for name, sx, sy, idx in legs:
        q_hip, q_thigh, q_calf = float(q[idx]), float(q[idx + 1]), float(q[idx + 2])
        p_hip = np.array([sx * GO2_HIP_X, sy * GO2_HIP_Y, 0.0], dtype=np.float64)
        R_hip = rpy_to_rotmat(q_hip, 0.0, 0.0)
        p_thigh = p_hip + R_hip @ np.array([0.0, sy * GO2_THIGH_Y_OFFSET, 0.0])
        R_thigh = R_hip @ rpy_to_rotmat(0.0, q_thigh, 0.0)
        p_calf = p_thigh + R_thigh @ np.array([0.0, 0.0, -GO2_THIGH_LEN])
        R_calf = R_thigh @ rpy_to_rotmat(0.0, q_calf, 0.0)
        p_foot = p_calf + R_calf @ np.array([GO2_FOOT_X_OFFSET, 0.0, -GO2_CALF_LEN])
        feet[name] = p_foot
    return feet


@dataclass(frozen=True)
class WeighingCalibrationResult:
    total_mass_kg: float
    x_com_m: float
    y_com_m: float
    wheelbase_L_m: float
    track_width_W_m: float
    front_foot_x_m: float
    rear_foot_x_m: float
    front_rear_sum_error_kg: float
    left_right_sum_error_kg: float
    geometry_source: str


def solve_com_from_weighing(cfg: dict[str, Any], estimated_z_com_m: float = 0.08) -> WeighingCalibrationResult:
    """根据 physical_calibration.yaml 中的分轴称重与卷尺/关节角数据反算真实总重与 (x_CoM, y_CoM)。"""
    w = cfg["measured_weighing"]

    # 1. 整机总重：优先使用人抱狗差值法
    if w.get("person_only_kg") is not None and w.get("person_with_robot_kg") is not None:
        m_total = float(w["person_with_robot_kg"]) - float(w["person_only_kg"])
    else:
        m_total = float(w["total_mass_kg"])
    if m_total <= 10.0 or m_total >= 45.0:
        raise ValueError(f"整机总重 {m_total:.3f} kg 超出 Go2+PiPER-L 合理物理范围 (10~45 kg)")

    w_front = float(w["front_legs_kg"])
    w_rear = float(w["rear_legs_kg"])
    w_left = float(w["left_legs_kg"])
    w_right = float(w["right_legs_kg"]) if w.get("right_legs_kg") is not None else (m_total - w_left)

    fr_sum = w_front + w_rear
    lr_sum = w_left + w_right
    fr_err = abs(fr_sum - m_total)
    lr_err = abs(lr_sum - m_total)

    # 2. 确定四足支撑点坐标（优先使用称重瞬间记录的 12 腿关节角 FK，否则用卷尺 L / d_hip_to_front / W）
    weigh_q = w.get("weighing_leg_q_rad")
    if weigh_q is not None:
        feet = compute_go2_foot_positions_in_base(weigh_q)
        x_front = 0.5 * (feet["FR"][0] + feet["FL"][0])
        x_rear = 0.5 * (feet["RR"][0] + feet["RL"][0])
        wheelbase_L = x_front - x_rear
        track_W = 0.5 * ((feet["FL"][1] - feet["FR"][1]) + (feet["RL"][1] - feet["RR"][1]))
        geom_src = "forward_kinematics_from_weighing_leg_q_rad"
    else:
        wheelbase_L = float(w["wheelbase_L_mm"]) / 1000.0
        d_hip_to_front = float(w["front_foot_from_front_hip_mm"]) / 1000.0
        x_front = GO2_HIP_X + d_hip_to_front
        x_rear = x_front - wheelbase_L
        track_W = float(w["track_width_W_mm"]) / 1000.0
        geom_src = "tape_measure_wheelbase_and_hip_offset"

    if wheelbase_L <= 0.20 or track_W <= 0.15:
        raise ValueError(f"轴距 L={wheelbase_L:.3f}m 或轮距 W={track_W:.3f}m 异常")

    # 3. 力矩平衡反算水平投影质心，并补偿称重时机身微小俯仰/滚转角
    x_com_horiz = x_rear + (w_front / fr_sum) * wheelbase_L
    y_com_horiz = ((w_left / lr_sum) - 0.5) * track_W

    pitch_rad = math.radians(float(w.get("weighing_body_pitch_deg", 0.0) or 0.0))
    roll_rad = math.radians(float(w.get("weighing_body_roll_deg", 0.0) or 0.0))
    # 机身低头 (pitch > 0) 时高质心向 +X 投影偏移 +z * tan(pitch)；向右滚 (roll > 0) 向 -Y 偏移
    x_com = x_com_horiz - estimated_z_com_m * math.tan(pitch_rad)
    y_com = y_com_horiz + estimated_z_com_m * math.tan(roll_rad)

    return WeighingCalibrationResult(
        total_mass_kg=m_total,
        x_com_m=float(x_com),
        y_com_m=float(y_com),
        wheelbase_L_m=float(wheelbase_L),
        track_width_W_m=float(track_W),
        front_foot_x_m=float(x_front),
        rear_foot_x_m=float(x_rear),
        front_rear_sum_error_kg=float(fr_err),
        left_right_sum_error_kg=float(lr_err),
        geometry_source=geom_src,
    )
