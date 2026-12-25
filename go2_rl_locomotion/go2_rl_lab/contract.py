"""单网络双阶段（Phase 1 -> Phase 2 维度锁死不变）观测、动作与部署契约。

三端严格对齐（Isaac Lab 训练端 / unitree_mujoco Sim2Sim 端 / 板端 C++ ONNX 守护进程）：
- 单帧 Actor 观测 = 53 维：
    [0:3]   base_ang_vel_body * 0.25                   (3)
    [3:6]   projected_gravity_body                     (3)
    [6:11]  scaled_command_5d                          (5) -> [vx, vy, wz, body_pitch, base_height - h_nom] * cmd_scale
    [11:23] (q_leg - q_default) * 1.0                  (12, 严格按 SDK 顺序 FR, FL, RR, RL)
    [23:35] dq_leg * 0.05                              (12, 严格按 SDK 顺序 FR, FL, RR, RL)
    [35:47] prev_raw_action * 1.0                      (12, 上一控制步限幅后的策略输出 a_{t-1})
    [47:53] q_arm * 1.0                                (6, Phase 1 固定贴背位弧度；Phase 2 实时反馈)
- 历史堆叠 = 5 帧（oldest_to_newest: [t-4, t-3, t-2, t-1, t]），总输入维度 = 53 * 5 = 265 维。
- 动作输出 = 12 维：q_des = q_default + action_scale * clip(a_t, -action_clip, +action_clip)。
"""

from __future__ import annotations

from collections import deque
import math
from typing import Any, Sequence

import numpy as np


# Unitree SDK2 / LowState / LowCmd 官方标准 12 关节顺序（严禁打乱）
LEG_JOINT_NAMES: tuple[str, ...] = (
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

ARM_JOINT_NAMES: tuple[str, ...] = (
    "piper_joint1",
    "piper_joint2",
    "piper_joint3",
    "piper_joint4",
    "piper_joint5",
    "piper_joint6",
)

SINGLE_OBS_DIM: int = 55
HISTORY_LEN: int = 5
TOTAL_ACTOR_OBS_DIM: int = SINGLE_OBS_DIM * HISTORY_LEN  # 275
GAIT_FREQ_HZ: float = 2.0
COMMAND_DIM: int = 5
ACTION_DIM: int = 12
ARM_DOF: int = 6

POLICY_HZ: int = 50
LOWCMD_HZ: int = 500
DECIMATION_SIM: int = 4
SIM_DT: float = 0.005  # 200Hz 物理步，decimation=4 -> 50Hz 策略步

# 默认站姿关节角（FR, FL, RR, RL）
# 后大腿默认角取 1.0 rad、前大腿 0.8 rad，匹配背负 PiPER-L + Orin 后的稳态支撑力线
DEFAULT_LEG_Q_12: tuple[float, ...] = (
    -0.10, 0.80, -1.50,  # FR
     0.10, 0.80, -1.50,  # FL
    -0.10, 1.00, -1.50,  # RR
     0.10, 1.00, -1.50,  # RL
)

# 动作缩放系数（髋滚转 0.125 防侧摆碰撞，大腿/小腿 0.25）
ACTION_SCALE_12: tuple[float, ...] = (
    0.125, 0.25, 0.25,
    0.125, 0.25, 0.25,
    0.125, 0.25, 0.25,
    0.125, 0.25, 0.25,
)

# 关节硬件软保护限位（rad，留有余量防止砸机械臂或撞限位块）
SAFE_LEG_Q_MIN_12: tuple[float, ...] = (
    -0.85, -1.20, -2.60,
    -0.85, -1.20, -2.60,
    -0.85, -0.40, -2.60,
    -0.85, -0.40, -2.60,
)
SAFE_LEG_Q_MAX_12: tuple[float, ...] = (
    0.85, 2.80, -0.86,
    0.85, 2.80, -0.86,
    0.85, 3.20, -0.86,
    0.85, 3.20, -0.86,
)

# 趴地姿态关节角（按实机自然趴地角校准，用于 SitDown 2.0s 缓趴与启动趴地互锁校验）
PRONE_LEG_Q_12: tuple[float, ...] = (
    -0.05, 1.26, -2.80,
     0.05, 1.26, -2.81,
    -0.37, 1.26, -2.80,
     0.35, 1.26, -2.80,
)

# 机械臂贴背基准位：[0.0°, 61.0°, -6.0°, 0.0°, -50.0°, 0.0°]
STOWED_ARM_Q_DEG: tuple[float, ...] = (0.0, 61.0, -6.0, 0.0, -50.0, 0.0)
STOWED_ARM_Q_RAD: tuple[float, ...] = tuple(math.radians(d) for d in STOWED_ARM_Q_DEG)

# 5 维高层指令默认基准与观测缩放：[vx, vy, wz, body_pitch, base_height]
DEFAULT_BODY_PITCH_RAD: float = 0.0
DEFAULT_BASE_HEIGHT_M: float = 0.30
COMMAND_OFFSET_5: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, DEFAULT_BASE_HEIGHT_M)
COMMAND_SCALE_5: tuple[float, ...] = (2.0, 2.0, 0.25, 2.0, 5.0)

# 观测各项缩放系数
OBS_ANG_VEL_SCALE: float = 0.25
OBS_DOF_POS_SCALE: float = 1.0
OBS_DOF_VEL_SCALE: float = 0.05
OBS_ARM_POS_SCALE: float = 1.0
OBS_CLIP: float = 100.0
RAW_ACTION_CLIP: float = 6.0

# 默认底层 PD 参数（23kg 带载 PiPER-L：Kp=40, Kd=1.5，兼顾支撑刚度与真机高频抑振）
DEFAULT_KP_12: tuple[float, ...] = (40.0,) * 12
DEFAULT_KD_12: tuple[float, ...] = (1.5,) * 12
PASSIVE_DAMP_KD: float = 3.5


def projected_gravity_from_quat_wxyz(quat_wxyz: Sequence[float]) -> np.ndarray:
    """由基座四元数 (w, x, y, z) 计算自身坐标系下的单位重力投影向量 g_proj (静止水平时为 [0, 0, -1])。"""
    q = np.asarray(quat_wxyz, dtype=np.float64)
    norm = float(np.linalg.norm(q))
    if norm < 1e-9 or not np.all(np.isfinite(q)):
        raise ValueError(f"四元数非法或模长过小: {quat_wxyz}")
    w, x, y, z = q / norm
    # g_world = [0, 0, -1], g_body = R^T * g_world = -R[2, :]^T
    gx = -2.0 * (x * z - w * y)
    gy = -2.0 * (y * z + w * x)
    gz = -(1.0 - 2.0 * (x * x + y * y))
    return np.array([gx, gy, gz], dtype=np.float32)


def build_joint_permutation(source_names: Sequence[str], target_names: Sequence[str] = LEG_JOINT_NAMES) -> list[int]:
    """生成从任意关节序 (如 Isaac Lab 内部序) 到目标关节序 (SDK 标准序) 的索引重排表。"""
    index_map = {name: idx for idx, name in enumerate(source_names)}
    missing = [name for name in target_names if name not in index_map]
    if missing:
        raise KeyError(f"源关节列表缺少以下目标关节: {missing}")
    return [index_map[name] for name in target_names]


def format_command_5d(
    vx: float,
    vy: float,
    wz: float,
    body_pitch: float = DEFAULT_BODY_PITCH_RAD,
    base_height: float = DEFAULT_BASE_HEIGHT_M,
    phase1_lock: bool = True,
) -> np.ndarray:
    """格式化并缩放 5 维高层指令 c = [vx, vy, wz, body_pitch, base_height]。"""
    if phase1_lock:
        body_pitch = DEFAULT_BODY_PITCH_RAD
        base_height = DEFAULT_BASE_HEIGHT_M
    raw = np.array([vx, vy, wz, body_pitch, base_height], dtype=np.float32)
    offset = np.asarray(COMMAND_OFFSET_5, dtype=np.float32)
    scale = np.asarray(COMMAND_SCALE_5, dtype=np.float32)
    return (raw - offset) * scale


def gait_phase_sincos(phase_01: float, is_moving: bool) -> tuple[float, float]:
    """根据步态相位 [0, 1) 返回 [sin(2*pi*phase), cos(2*pi*phase)]；静站严格置 (0, 0)。"""
    if not is_moving:
        return 0.0, 0.0
    ang = 2.0 * math.pi * float(phase_01)
    return math.sin(ang), math.cos(ang)


def build_single_frame_obs_53(
    base_ang_vel_body: Sequence[float],
    projected_gravity_body: Sequence[float],
    command_5d_raw: Sequence[float],
    q_leg_sdk12: Sequence[float],
    dq_leg_sdk12: Sequence[float],
    prev_raw_action_sdk12: Sequence[float],
    q_arm_6: Sequence[float] | None = None,
    phase1_lock: bool = True,
    gait_phase_01: float = 0.0,
) -> np.ndarray:
    """严格按部署契约拼装单帧 55 维 Actor 观测向量（末尾追加 2 维 2.0Hz 步态相位 sin/cos；函数名兼容保留）。"""
    omega = np.asarray(base_ang_vel_body, dtype=np.float32).reshape(3) * OBS_ANG_VEL_SCALE
    g_proj = np.asarray(projected_gravity_body, dtype=np.float32).reshape(3)
    cmd_raw = np.asarray(command_5d_raw, dtype=np.float32).reshape(5)
    cmd_scaled = format_command_5d(
        float(cmd_raw[0]),
        float(cmd_raw[1]),
        float(cmd_raw[2]),
        float(cmd_raw[3]),
        float(cmd_raw[4]),
        phase1_lock=phase1_lock,
    )
    q_leg = np.asarray(q_leg_sdk12, dtype=np.float32).reshape(12)
    q_def = np.asarray(DEFAULT_LEG_Q_12, dtype=np.float32)
    q_rel = (q_leg - q_def) * OBS_DOF_POS_SCALE
    dq_scaled = np.asarray(dq_leg_sdk12, dtype=np.float32).reshape(12) * OBS_DOF_VEL_SCALE
    prev_act = np.asarray(prev_raw_action_sdk12, dtype=np.float32).reshape(12)

    if phase1_lock or q_arm_6 is None:
        arm_q = np.asarray(STOWED_ARM_Q_RAD, dtype=np.float32) * OBS_ARM_POS_SCALE
    else:
        arm_q = np.asarray(q_arm_6, dtype=np.float32).reshape(6) * OBS_ARM_POS_SCALE

    is_moving = float(np.linalg.norm(cmd_raw[:3])) >= 0.03
    s_phi, c_phi = gait_phase_sincos(gait_phase_01, is_moving=is_moving)
    gait_clk = np.array([s_phi, c_phi], dtype=np.float32)

    obs = np.concatenate([omega, g_proj, cmd_scaled, q_rel, dq_scaled, prev_act, arm_q, gait_clk], axis=0)
    if obs.shape != (SINGLE_OBS_DIM,):
        raise AssertionError(f"单帧观测维度错误: 期望 {SINGLE_OBS_DIM}, 实际 {obs.shape}")
    if not np.all(np.isfinite(obs)):
        raise ValueError("单帧观测包含 NaN 或 Inf！")
    return np.clip(obs, -OBS_CLIP, OBS_CLIP).astype(np.float32)


class ObservationHistoryBuffer:
    """5 帧历史观测队列（总输出 265 维，按 oldest_to_newest 顺序拼接：[t-4, t-3, t-2, t-1, t]）。"""

    def __init__(self, history_len: int = HISTORY_LEN, single_dim: int = SINGLE_OBS_DIM) -> None:
        self.history_len = int(history_len)
        self.single_dim = int(single_dim)
        self._frames: deque[np.ndarray] = deque(maxlen=self.history_len)

    def reset(self, initial_frame: np.ndarray | None = None) -> np.ndarray:
        self._frames.clear()
        fill = (
            np.zeros(self.single_dim, dtype=np.float32)
            if initial_frame is None
            else np.asarray(initial_frame, dtype=np.float32).reshape(self.single_dim).copy()
        )
        for _ in range(self.history_len):
            self._frames.append(fill.copy())
        return self.get_stacked()

    def push(self, frame_53: np.ndarray) -> np.ndarray:
        frame = np.asarray(frame_53, dtype=np.float32).reshape(self.single_dim)
        if not self._frames:
            return self.reset(frame)
        self._frames.append(frame.copy())
        return self.get_stacked()

    def get_stacked(self) -> np.ndarray:
        if len(self._frames) != self.history_len:
            raise RuntimeError("ObservationHistoryBuffer 尚未初始化满帧")
        stacked = np.concatenate(list(self._frames), axis=0).astype(np.float32)
        if stacked.shape != (self.history_len * self.single_dim,):
            raise AssertionError(f"历史堆叠维度异常: {stacked.shape}")
        return stacked


def raw_action_to_joint_targets(
    raw_action_12: Sequence[float],
    prev_q_des_12: Sequence[float] | None = None,
    max_step_rad: float | None = 0.35,
) -> tuple[np.ndarray, np.ndarray]:
    """将网络输出 12 维动作转换为目标关节角 q_des（返回 clipped_raw_action, safe_q_des）。"""
    raw = np.asarray(raw_action_12, dtype=np.float32).reshape(12)
    if not np.all(np.isfinite(raw)):
        raise ValueError("策略输出包含非有限值 (NaN/Inf)")
    clipped_act = np.clip(raw, -RAW_ACTION_CLIP, RAW_ACTION_CLIP)
    q_def = np.asarray(DEFAULT_LEG_Q_12, dtype=np.float32)
    scale = np.asarray(ACTION_SCALE_12, dtype=np.float32)
    q_des = q_def + scale * clipped_act

    if prev_q_des_12 is not None and max_step_rad is not None and max_step_rad > 0.0:
        prev_q = np.asarray(prev_q_des_12, dtype=np.float32).reshape(12)
        delta = np.clip(q_des - prev_q, -float(max_step_rad), float(max_step_rad))
        q_des = prev_q + delta

    q_min = np.asarray(SAFE_LEG_Q_MIN_12, dtype=np.float32)
    q_max = np.asarray(SAFE_LEG_Q_MAX_12, dtype=np.float32)
    q_des = np.clip(q_des, q_min, q_max)
    return clipped_act.astype(np.float32), q_des.astype(np.float32)


def make_deploy_yaml_dict(
    phase: int = 1,
    onnx_filename: str = "policy.onnx",
    policy_sha256: str = "",
    composite_urdf_sha256: str = "",
) -> dict[str, Any]:
    """生成与板端 C++ go2_rl_ctrl 及 unitree_mujoco 严格绑定的 deploy.yaml 字典。"""
    return {
        "schema_version": 1,
        "architecture": "go2_piper_single_net_dual_phase",
        "active_phase": int(phase),
        "onnx_file": onnx_filename,
        "onnx_sha256": policy_sha256,
        "composite_urdf_sha256": composite_urdf_sha256,
        "control_Timing": {
            "lowcmd_hz": LOWCMD_HZ,
            "policy_hz": POLICY_HZ,
            "sim_dt": SIM_DT,
            "sim_decimation": DECIMATION_SIM,
        },
        "dimensions": {
            "single_obs_dim": SINGLE_OBS_DIM,
            "history_length": HISTORY_LEN,
            "history_order": "oldest_to_newest",
            "actor_input_dim": TOTAL_ACTOR_OBS_DIM,
            "command_dim": COMMAND_DIM,
            "arm_dof": ARM_DOF,
            "action_dim": ACTION_DIM,
        },
        "joint_mapping": {
            "sdk_leg_joint_order": list(LEG_JOINT_NAMES),
            "arm_joint_order": list(ARM_JOINT_NAMES),
            "default_leg_q_rad": [float(x) for x in DEFAULT_LEG_Q_12],
            "prone_leg_q_rad": [float(x) for x in PRONE_LEG_Q_12],
            "safe_leg_q_min_rad": [float(x) for x in SAFE_LEG_Q_MIN_12],
            "safe_leg_q_max_rad": [float(x) for x in SAFE_LEG_Q_MAX_12],
            "stowed_arm_q_deg": [float(x) for x in STOWED_ARM_Q_DEG],
            "stowed_arm_q_rad": [round(float(x), 7) for x in STOWED_ARM_Q_RAD],
        },
        "observation_scales": {
            "base_ang_vel": OBS_ANG_VEL_SCALE,
            "projected_gravity": 1.0,
            "command_offset_5d": [float(x) for x in COMMAND_OFFSET_5],
            "command_scale_5d": [float(x) for x in COMMAND_SCALE_5],
            "dof_pos": OBS_DOF_POS_SCALE,
            "dof_vel": OBS_DOF_VEL_SCALE,
            "prev_action": 1.0,
            "arm_pos": OBS_ARM_POS_SCALE,
            "obs_clip": OBS_CLIP,
        },
        "actuation": {
            "action_scale_12": [float(x) for x in ACTION_SCALE_12],
            "raw_action_clip": RAW_ACTION_CLIP,
            "max_q_step_per_tick_rad": 0.35,
            "kp_12": [float(x) for x in DEFAULT_KP_12],
            "kd_12": [float(x) for x in DEFAULT_KD_12],
            "passive_damp_kd": PASSIVE_DAMP_KD,
        },
        "phase_switches": {
            "lock_pitch_and_height": bool(phase == 1),
            "enable_can_arm_reader": bool(phase >= 2),
            "default_body_pitch_rad": DEFAULT_BODY_PITCH_RAD,
            "default_base_height_m": DEFAULT_BASE_HEIGHT_M,
        },
        "gait_clock": {
            "enabled": True,
            "freq_hz": GAIT_FREQ_HZ,
            "sin_index": 53,
            "cos_index": 54,
            "zero_cmd_threshold": 0.03,
        },
        "safety_limits": {
            "max_motor_temp_c": 65,
            "min_battery_soc_pct": 15,
            "min_bus_voltage_v": 24.5,
            "cmd_watchdog_timeout_ms": 300,
            "estop_tilt_deg": 45.0,
            "fix_stand_duration_s": 2.5,
            "rl_blend_duration_s": 0.5,
            "sit_down_duration_s": 2.0,
        },
    }
