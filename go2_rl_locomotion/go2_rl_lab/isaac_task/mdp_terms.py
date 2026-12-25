"""Phase 1 -> Phase 2 自定义 MDP 观测、零速门控奖励、后髋降温惩罚与域随机化项。"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Sequence

import torch

from isaaclab.assets import Articulation
from isaaclab.managers import ManagerTermBase, ObservationTermCfg, SceneEntityCfg
from isaaclab.sensors import ContactSensor

from ..contract import (
    ARM_JOINT_NAMES,
    COMMAND_OFFSET_5,
    COMMAND_SCALE_5,
    DEFAULT_BASE_HEIGHT_M,
    DEFAULT_BODY_PITCH_RAD,
    GAIT_FREQ_HZ,
    HISTORY_LEN,
    LEG_JOINT_NAMES,
    OBS_ANG_VEL_SCALE,
    OBS_ARM_POS_SCALE,
    OBS_CLIP,
    OBS_DOF_POS_SCALE,
    OBS_DOF_VEL_SCALE,
    SINGLE_OBS_DIM,
    STOWED_ARM_Q_RAD,
)

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def _resolve_ordered_joint_ids(asset: Articulation, joint_names: Sequence[str]) -> list[int]:
    cache_key = ("_go2_rl_jids", tuple(joint_names))
    cached = getattr(asset, "_go2_rl_jid_cache", None)
    if cached is None:
        cached = {}
        setattr(asset, "_go2_rl_jid_cache", cached)
    if cache_key not in cached:
        ids, _ = asset.find_joints(list(joint_names), preserve_order=True)
        cached[cache_key] = [int(i) for i in ids]
    return cached[cache_key]


class ActorHistory53x5Obs(ManagerTermBase):
    """严格对齐部署契约的 53×5=265 维历史观测项（内置 10~25ms 传感延迟与 Phase 1/2 切换）。

    单帧 53 维：
      [0:3]   omega_body * 0.25
      [3:6]   projected_gravity_body
      [6:11]  (cmd_5d - offset) * scale
      [11:23] (q_leg - q_def) * 1.0  (SDK 顺序 FR, FL, RR, RL)
      [23:35] dq_leg * 0.05          (SDK 顺序 FR, FL, RR, RL)
      [35:47] prev_action * 1.0      (SDK 顺序 FR, FL, RR, RL)
      [47:53] q_arm * 1.0            (Phase 1 贴背常值；Phase 2 实时臂关节角)
    """

    def __init__(self, cfg: ObservationTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self.asset: Articulation = env.scene["robot"]
        self.phase: int = int(cfg.params.get("phase", 1))
        self.enable_noise: bool = bool(cfg.params.get("enable_noise", True))
        self.history_len: int = int(cfg.params.get("history_len", HISTORY_LEN))

        self.leg_ids = _resolve_ordered_joint_ids(self.asset, LEG_JOINT_NAMES)
        self.arm_ids = _resolve_ordered_joint_ids(self.asset, ARM_JOINT_NAMES)

        self.cmd_offset = torch.tensor(COMMAND_OFFSET_5, device=self.device, dtype=torch.float32)
        self.cmd_scale = torch.tensor(COMMAND_SCALE_5, device=self.device, dtype=torch.float32)
        self.stowed_arm = torch.tensor(STOWED_ARM_Q_RAD, device=self.device, dtype=torch.float32)

        # 环形 5 帧历史缓存：[num_envs, history_len, 53]，oldest_to_newest
        self.history_buf = torch.zeros((self.num_envs, self.history_len, SINGLE_OBS_DIM), device=self.device)
        # 1 步延迟缓存（在 50Hz 控制周期下，20ms=1 步，用随机混合权重模拟 10~25ms 连续延迟）
        self.prev_raw_frame = torch.zeros((self.num_envs, SINGLE_OBS_DIM), device=self.device)
        self.obs_delay_alpha = torch.zeros((self.num_envs, 1), device=self.device)
        self.initialized = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

    def _ensure_gait_phase(self, env: ManagerBasedRLEnv) -> torch.Tensor:
        if not hasattr(env, "_go2_gait_phase"):
            env._go2_gait_phase = torch.empty(self.num_envs, device=self.device, dtype=torch.float32).uniform_(0.0, 1.0)
            env._go2_gait_phase_step = -1
        return env._go2_gait_phase

    def _advance_gait_phase_once(self, env: ManagerBasedRLEnv) -> torch.Tensor:
        phase = self._ensure_gait_phase(env)
        cur_step = int(getattr(env, "common_step_counter", 0))
        if int(getattr(env, "_go2_gait_phase_step", -1)) != cur_step:
            if hasattr(env, "command_manager") and env.command_manager is not None:
                cmd_norm = torch.linalg.norm(env.command_manager.get_command("base_velocity")[:, :3], dim=1)
                moving = (cmd_norm >= 0.03).float()
            else:
                moving = torch.zeros(self.num_envs, device=self.device, dtype=torch.float32)
            env._go2_gait_phase = torch.remainder(phase + GAIT_FREQ_HZ * float(env.step_dt) * moving, 1.0)
            env._go2_gait_phase_step = cur_step
        return env._go2_gait_phase

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            self.initialized.fill_(False)
            self.history_buf.zero_()
            self.prev_raw_frame.zero_()
            # 模拟 10~25ms 传感延迟：50Hz (20ms/步) 下在当前帧与上一帧间取 alpha in [0.25, 0.85]
            self.obs_delay_alpha.uniform_(0.25, 0.85)
        else:
            self.initialized[env_ids] = False
            self.history_buf[env_ids] = 0.0
            self.prev_raw_frame[env_ids] = 0.0
            self.obs_delay_alpha[env_ids] = torch.empty((len(env_ids), 1), device=self.device).uniform_(0.25, 0.85)

    def _build_current_frame_53(self, env: ManagerBasedRLEnv) -> torch.Tensor:
        omega = self.asset.data.root_ang_vel_b * OBS_ANG_VEL_SCALE
        g_proj = self.asset.data.projected_gravity_b

        if hasattr(env, "command_manager") and env.command_manager is not None:
            vel_cmd = env.command_manager.get_command("base_velocity")[:, :3]
        else:
            vel_cmd = torch.zeros((self.num_envs, 3), device=self.device, dtype=torch.float32)
        if self.phase >= 2 and hasattr(env, "go2_posture_cmd"):
            posture_cmd = env.go2_posture_cmd  # [num_envs, 2]: (body_pitch, base_height)
        else:
            posture_cmd = torch.zeros((self.num_envs, 2), device=self.device, dtype=torch.float32)
            posture_cmd[:, 0] = DEFAULT_BODY_PITCH_RAD
            posture_cmd[:, 1] = DEFAULT_BASE_HEIGHT_M

        cmd_5d = torch.cat([vel_cmd, posture_cmd], dim=-1)
        cmd_scaled = (cmd_5d - self.cmd_offset) * self.cmd_scale

        q_leg_rel = (
            self.asset.data.joint_pos[:, self.leg_ids] - self.asset.data.default_joint_pos[:, self.leg_ids]
        ) * OBS_DOF_POS_SCALE
        dq_leg = self.asset.data.joint_vel[:, self.leg_ids] * OBS_DOF_VEL_SCALE
        prev_act = env.action_manager.action[:, :12]

        if self.phase >= 2:
            q_arm = self.asset.data.joint_pos[:, self.arm_ids] * OBS_ARM_POS_SCALE
        else:
            q_arm = self.stowed_arm.unsqueeze(0).expand(self.num_envs, -1) * OBS_ARM_POS_SCALE

        phase = self._advance_gait_phase_once(env)
        moving_mask = (torch.linalg.norm(vel_cmd, dim=1) >= 0.03).float().unsqueeze(1)
        ang = 2.0 * math.pi * phase.unsqueeze(1)
        gait_clk = torch.cat([torch.sin(ang), torch.cos(ang)], dim=-1) * moving_mask

        if self.enable_noise:
            omega = omega + torch.empty_like(omega).uniform_(-0.2 * OBS_ANG_VEL_SCALE, 0.2 * OBS_ANG_VEL_SCALE)
            g_proj = g_proj + torch.empty_like(g_proj).uniform_(-0.04, 0.04)
            q_leg_rel = q_leg_rel + torch.empty_like(q_leg_rel).uniform_(-0.012, 0.012)
            dq_leg = dq_leg + torch.empty_like(dq_leg).uniform_(-1.2 * OBS_DOF_VEL_SCALE, 1.2 * OBS_DOF_VEL_SCALE)

        frame = torch.cat([omega, g_proj, cmd_scaled, q_leg_rel, dq_leg, prev_act, q_arm, gait_clk], dim=-1)
        return torch.clamp(frame, -OBS_CLIP, OBS_CLIP)

    def __call__(
        self,
        env: ManagerBasedRLEnv,
        phase: int = 1,
        enable_noise: bool = True,
        history_len: int = HISTORY_LEN,
    ) -> torch.Tensor:
        _ = (phase, enable_noise, history_len)
        raw_frame = self._build_current_frame_53(env)
        not_init = ~self.initialized
        if torch.any(not_init):
            self.prev_raw_frame[not_init] = raw_frame[not_init]
            self.history_buf[not_init] = raw_frame[not_init].unsqueeze(1).expand(-1, self.history_len, -1)
            self.initialized[not_init] = True

        # 传感延迟模拟：在当前帧与上一帧之间插值（指令与 prev_action 不加传感延迟）
        delayed = raw_frame.clone()
        if self.enable_noise:
            a = self.obs_delay_alpha
            # 仅对 IMU (0:6) 与关节编码器 (11:35) 施加延迟
            delayed[:, 0:6] = (1.0 - a) * raw_frame[:, 0:6] + a * self.prev_raw_frame[:, 0:6]
            delayed[:, 11:35] = (1.0 - a) * raw_frame[:, 11:35] + a * self.prev_raw_frame[:, 11:35]

        self.prev_raw_frame = raw_frame
        self.history_buf = torch.roll(self.history_buf, shifts=-1, dims=1)
        self.history_buf[:, -1, :] = delayed
        return self.history_buf.reshape(self.num_envs, self.history_len * SINGLE_OBS_DIM)


def critic_privileged_obs(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg = SceneEntityCfg("contact_forces", body_names=".*_foot"),
) -> torch.Tensor:
    """Critic 纯 GPU 零拷贝特权观测：真实基座线速度(3) + 四足接触力(12) + 关节力矩(12) + 真实高度(1) + 四足触地掩码(4) = 32 维。"""
    asset: Articulation = env.scene["robot"]
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    leg_ids = _resolve_ordered_joint_ids(asset, LEG_JOINT_NAMES)

    lin_vel = asset.data.root_lin_vel_b * 2.0
    forces_w = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, :]
    foot_forces = forces_w.reshape(env.num_envs, -1) * 0.01
    foot_contacts = (forces_w[:, :, 2] > 1.0).float()
    torques = asset.data.applied_torque[:, leg_ids] * 0.05
    base_z = asset.data.root_pos_w[:, 2:3]
    return torch.cat([lin_vel, foot_forces, torques, base_z, foot_contacts], dim=-1)


# ==================== 零速静站门控 & 后髋降温奖励函数 ====================

def track_lin_vel_xy_exp(env: ManagerBasedRLEnv, std: float = 0.5, command_name: str = "base_velocity") -> torch.Tensor:
    asset: Articulation = env.scene["robot"]
    cmd_xy = env.command_manager.get_command(command_name)[:, :2]
    err = torch.sum(torch.square(cmd_xy - asset.data.root_lin_vel_b[:, :2]), dim=1)
    return torch.exp(-err / (std ** 2))


def track_lin_vel_xy_err_l2(
    env: ManagerBasedRLEnv,
    command_name: str = "base_velocity",
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """非零速线速度跟踪 L2 惩罚：消除低中速段被静站平滑拖拽导致的欠速问题。"""
    asset: Articulation = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)[:, :3]
    err_sq = torch.sum(torch.square(cmd[:, :2] - asset.data.root_lin_vel_b[:, :2]), dim=1)
    is_moving = (torch.linalg.norm(cmd, dim=1) >= zero_cmd_threshold).float()
    return err_sq * is_moving


def track_ang_vel_z_exp(env: ManagerBasedRLEnv, std: float = 0.5, command_name: str = "base_velocity") -> torch.Tensor:
    asset: Articulation = env.scene["robot"]
    cmd_wz = env.command_manager.get_command(command_name)[:, 2]
    err = torch.square(cmd_wz - asset.data.root_ang_vel_b[:, 2])
    return torch.exp(-err / (std ** 2))


def straight_walk_zero_yaw_penalty(
    env: ManagerBasedRLEnv,
    command_name: str = "base_velocity",
    wz_cmd_deadband: float = 0.10,
) -> torch.Tensor:
    """直行零偏航与侧滑惩罚：当指令为直行（|wz_cmd| < 0.10）且在移动时，强惩罚真实偏航角速度与横向漂移。"""
    asset: Articulation = env.scene["robot"]
    cmd = env.command_manager.get_command(command_name)[:, :3]
    # 小幅偏航指令归零视作直行工况（防止 23kg 左侧静偏心在直行时产生慢性左偏航）
    is_straight = (torch.abs(cmd[:, 2]) < wz_cmd_deadband).float()
    is_moving = (torch.linalg.norm(cmd[:, :2], dim=1) >= 0.05).float()
    wz_err = torch.square(asset.data.root_ang_vel_b[:, 2] - cmd[:, 2])
    vy_err = torch.square(asset.data.root_lin_vel_b[:, 1] - cmd[:, 1])
    return (wz_err + 0.5 * vy_err) * is_straight * is_moving


def gated_feet_air_time(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    threshold: float = 0.15,
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """零速静站门控腾空奖励：||v_cmd|| < 0.03 时严格归零；下限温和截断避免初期迈小步被狠扣。"""
    if isinstance(sensor_cfg.body_ids, slice):
        raise RuntimeError("gated_feet_air_time 的 sensor_cfg 未被 Isaac Lab 解析，请显式传入 RewTerm.params！")
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    first_contact = contact_sensor.compute_first_contact(env.step_dt)[:, sensor_cfg.body_ids]
    last_air_time = contact_sensor.data.last_air_time[:, sensor_cfg.body_ids]
    air_bonus = torch.clamp(last_air_time - threshold, min=-0.08, max=0.35)
    rew = torch.sum(air_bonus * first_contact, dim=1)
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return rew * (cmd_norm >= zero_cmd_threshold).float()


def _is_actually_moving(env: ManagerBasedRLEnv, min_lin: float = 0.08, min_yaw: float = 0.12) -> torch.Tensor:
    """判定机器人是否真正移动起来（封死原地抬腿/原地晃悠白嫖步态奖励的捷径）。"""
    asset: Articulation = env.scene["robot"]
    lin_spd = torch.linalg.norm(asset.data.root_lin_vel_b[:, :2], dim=1)
    yaw_spd = torch.abs(asset.data.root_ang_vel_b[:, 2])
    return ((lin_spd >= min_lin) | (yaw_spd >= min_yaw)).float()


def gated_trot_2hz_dwell_reward(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    target_half_period: float = 0.25,
    min_valid_time: float = 0.16,
    sigma: float = 0.08,
    short_pen_scale: float = 3.0,
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """相位无关 2.0Hz 慢频 Trot 驻留奖励（仅非零速生效）：同时锁定腾空与支撑时长至 ~0.25s；正奖励强绑真实移动防白嫖。"""
    if isinstance(sensor_cfg.body_ids, slice):
        raise RuntimeError("gated_trot_2hz_dwell_reward 的 sensor_cfg 未被解析，请显式传入 RewTerm.params！")
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    ids = sensor_cfg.body_ids
    first_contact = contact_sensor.compute_first_contact(env.step_dt)[:, ids]
    first_air = contact_sensor.compute_first_air(env.step_dt)[:, ids]
    last_air = contact_sensor.data.last_air_time[:, ids]
    last_con = contact_sensor.data.last_contact_time[:, ids]

    moving_ok = _is_actually_moving(env)
    air_pos = torch.exp(-torch.square((last_air - target_half_period) / sigma)) * moving_ok.unsqueeze(1)
    con_pos = torch.exp(-torch.square((last_con - target_half_period) / sigma)) * moving_ok.unsqueeze(1)
    air_neg = torch.clamp(min_valid_time - last_air, min=0.0) * short_pen_scale
    con_neg = torch.clamp(min_valid_time - last_con, min=0.0) * short_pen_scale

    rew = torch.sum((air_pos - air_neg) * first_contact.float() + (con_pos - con_neg) * first_air.float(), dim=1)
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return rew * (cmd_norm >= zero_cmd_threshold).float()


def gated_contact_switch_rate_penalty(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """足端触地/离地翻转频率惩罚（仅非零速生效）：从根本上压制 5Hz 高频捣步。"""
    if isinstance(sensor_cfg.body_ids, slice):
        raise RuntimeError("gated_contact_switch_rate_penalty 的 sensor_cfg 未被解析，请显式传入 RewTerm.params！")
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    ids = sensor_cfg.body_ids
    first_contact = contact_sensor.compute_first_contact(env.step_dt)[:, ids]
    first_air = contact_sensor.compute_first_air(env.step_dt)[:, ids]
    switches = torch.sum((first_contact | first_air).float(), dim=1)
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return switches * (cmd_norm >= zero_cmd_threshold).float()


def gated_feet_clearance(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    foot_asset_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    min_height: float = 0.024,
    max_bonus_height: float = 0.084,
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """正向摆动腿抬高奖励（无死区，仅在非零速且 <=2 足离地时触发）：诱导清晰对角小跑，根除 40ms 擦地颤腿。"""
    if isinstance(sensor_cfg.body_ids, slice) or isinstance(foot_asset_cfg.body_ids, slice):
        raise RuntimeError("gated_feet_clearance 的 SceneEntityCfg 未被解析，请显式传入 RewTerm.params！")
    asset: Articulation = env.scene["robot"]
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    forces_z = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, 2]
    in_air = (forces_z < 2.0).float()
    # 最多 2 足同时腾空才给正奖（天然诱导 2 足支撑 + 2 足摆动的 Trot 步态，杜绝四脚腾空乱跳）
    valid_trot = (torch.sum(in_air, dim=1) <= 2.5).float()
    foot_z = asset.data.body_pos_w[:, foot_asset_cfg.body_ids, 2]
    lift = torch.clamp(foot_z - min_height, min=0.0, max=max_bonus_height - min_height) / (
        max_bonus_height - min_height
    )
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return torch.sum(lift * in_air, dim=1) * valid_trot * _is_actually_moving(env) * (cmd_norm >= zero_cmd_threshold).float()


def gated_trot_diagonal_sync(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """对角小跑相位协调奖励（仅非零速生效）：奖励严格 2 足对角支撑 + 2 足对角腾空 (FR==RL != FL==RR)。"""
    if isinstance(sensor_cfg.body_ids, slice):
        raise RuntimeError("gated_trot_diagonal_sync 的 sensor_cfg 未被解析，请显式传入 RewTerm.params！")
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    # 显式按 FR, FL, RR, RL 顺序缓存足端 sensor body 索引
    cache_key = "_go2_trot_foot_sensor_ids"
    foot_ids = getattr(contact_sensor, cache_key, None)
    if foot_ids is None:
        ids, _ = contact_sensor.find_bodies(["FR_foot", "FL_foot", "RR_foot", "RL_foot"], preserve_order=True)
        foot_ids = [int(i) for i in ids]
        setattr(contact_sensor, cache_key, foot_ids)
    contact = contact_sensor.data.net_forces_w[:, foot_ids, 2] > 2.0  # [N, 4]: FR, FL, RR, RL
    diag1 = contact[:, 0] & contact[:, 3] & (~contact[:, 1]) & (~contact[:, 2])  # FR+RL 支撑, FL+RR 腾空
    diag2 = contact[:, 1] & contact[:, 2] & (~contact[:, 0]) & (~contact[:, 3])  # FL+RR 支撑, FR+RL 腾空
    bound1 = contact[:, 0] & contact[:, 1] & (~contact[:, 2]) & (~contact[:, 3])  # 前双足撑, 后双足腾 (Bound)
    bound2 = contact[:, 2] & contact[:, 3] & (~contact[:, 0]) & (~contact[:, 1])  # 后双足撑, 前双足腾 (Bound)
    all_air = torch.sum(contact.float(), dim=1) == 0.0  # 四脚全腾空 (Pronk/飞行相)
    score = (diag1 | diag2).float() - 2.5 * (bound1 | bound2 | all_air).float()
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return score * _is_actually_moving(env) * (cmd_norm >= zero_cmd_threshold).float()


def _get_ordered_trot_foot_ids(obj, attr_name: str):
    ids = getattr(obj, attr_name, None)
    if ids is None:
        raw_ids, _ = obj.find_bodies(["FR_foot", "FL_foot", "RR_foot", "RL_foot"], preserve_order=True)
        ids = [int(i) for i in raw_ids]
        setattr(obj, attr_name, ids)
    return ids


def _get_leg_phases_fr_fl_rr_rl(env: ManagerBasedRLEnv) -> torch.Tensor:
    phase = getattr(env, "_go2_gait_phase", None)
    if phase is None:
        phase = torch.zeros(env.num_envs, device=env.device, dtype=torch.float32)
    offsets = torch.tensor([0.0, 0.5, 0.5, 0.0], device=env.device, dtype=torch.float32).unsqueeze(0)
    return torch.remainder(phase.unsqueeze(1) + offsets, 1.0)


def gait_phase_contact_match(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    margin: float = 0.06,
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """2.0Hz 步态相位接触跟踪（仅非零速生效）：FR+RL 与 FL+RR 严格反相交替，过渡带 margin=0.06 柔顺换脚。"""
    if isinstance(sensor_cfg.body_ids, slice):
        raise RuntimeError("gait_phase_contact_match 的 sensor_cfg 未被解析！")
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    foot_ids = _get_ordered_trot_foot_ids(contact_sensor, "_go2_clk_foot_sids")
    fz = contact_sensor.data.net_forces_w[:, foot_ids, 2]
    in_con = (fz > 4.0).float()
    in_air = (fz < 2.0).float()

    lp = _get_leg_phases_fr_fl_rr_rl(env)
    want_stance = ((lp >= margin) & (lp <= (0.5 - margin))).float()
    want_swing = ((lp >= (0.5 + margin)) & (lp <= (1.0 - margin))).float()
    score = want_stance * (in_con - in_air) + want_swing * (in_air - in_con)
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return torch.mean(score, dim=1) * (cmd_norm >= zero_cmd_threshold).float()


def gait_phase_swing_clearance(
    env: ManagerBasedRLEnv,
    foot_asset_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    peak_height: float = 0.075,
    base_height: float = 0.020,
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """2.0Hz 摆动相正弦足端高度跟踪（仅非零速生效）：确保清晰抬腿、零拖地、零 Bound。"""
    if isinstance(foot_asset_cfg.body_ids, slice):
        raise RuntimeError("gait_phase_swing_clearance 的 foot_asset_cfg 未被解析！")
    asset: Articulation = env.scene["robot"]
    foot_ids = _get_ordered_trot_foot_ids(asset, "_go2_clk_foot_bids")
    z_foot = asset.data.body_pos_w[:, foot_ids, 2]

    lp = _get_leg_phases_fr_fl_rr_rl(env)
    is_swing = (lp >= 0.5).float()
    u = torch.clamp((lp - 0.5) * 2.0, min=0.0, max=1.0)
    z_ref = base_height + (peak_height - base_height) * torch.sin(math.pi * u)
    track = torch.exp(-torch.square((z_foot - z_ref) / 0.030))
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return torch.mean(track * is_swing, dim=1) * (cmd_norm >= zero_cmd_threshold).float()


def stand_still_joint_deviation_l2(
    env: ManagerBasedRLEnv,
    command_name: str = "base_velocity",
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """零速静站时强惩罚腿关节偏离 q_default。"""
    asset: Articulation = env.scene["robot"]
    leg_ids = _resolve_ordered_joint_ids(asset, LEG_JOINT_NAMES)
    diff = asset.data.joint_pos[:, leg_ids] - asset.data.default_joint_pos[:, leg_ids]
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return torch.sum(torch.square(diff), dim=1) * (cmd_norm < zero_cmd_threshold).float()


def stand_still_action_l2(
    env: ManagerBasedRLEnv,
    command_name: str = "base_velocity",
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """零速静站时强迫动作回归零点 (a_t -> 0 => q_des -> q_def)，消除切入瞬时调姿前溜。"""
    act = env.action_manager.action[:, :12]
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    return torch.sum(torch.square(act), dim=1) * (cmd_norm < zero_cmd_threshold).float()


def stand_still_anti_step_and_slip(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    foot_asset_cfg: SceneEntityCfg,
    command_name: str = "base_velocity",
    zero_cmd_threshold: float = 0.03,
) -> torch.Tensor:
    """零速静站时同时惩罚足端抬空（非 4 足触地）、足端滑动与躯干微飘（根除前溜）。"""
    if isinstance(sensor_cfg.body_ids, slice) or isinstance(foot_asset_cfg.body_ids, slice):
        raise RuntimeError("stand_still_anti_step_and_slip 的 SceneEntityCfg 未被解析，请显式传入 RewTerm.params！")
    asset: Articulation = env.scene["robot"]
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    forces_z = contact_sensor.data.net_forces_w[:, sensor_cfg.body_ids, 2]
    in_air_count = torch.sum((forces_z < 2.0).float(), dim=1)
    foot_vel_xy = torch.linalg.norm(asset.data.body_lin_vel_w[:, foot_asset_cfg.body_ids, :2], dim=-1)
    body_drift = torch.linalg.norm(asset.data.root_lin_vel_b[:, :2], dim=1) + 0.5 * torch.abs(
        asset.data.root_ang_vel_b[:, 2]
    )
    cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :3], dim=1)
    is_zero = (cmd_norm < zero_cmd_threshold).float()
    return (in_air_count + 2.5 * torch.sum(foot_vel_xy, dim=1) + 6.0 * body_drift) * is_zero


def front_rear_torque_balance_l2(env: ManagerBasedRLEnv) -> torch.Tensor:
    """后髋降温核心项：惩罚前腿 (FR, FL) 与后腿 (RR, RL) 大腿/髋部力矩分布失衡及后腿额外平方负荷。"""
    asset: Articulation = env.scene["robot"]
    leg_ids = _resolve_ordered_joint_ids(asset, LEG_JOINT_NAMES)
    tau = asset.data.applied_torque[:, leg_ids]  # [N, 12]: FR(0:3), FL(3:6), RR(6:9), RL(9:12)
    front_sq = torch.sum(torch.square(tau[:, 0:6]), dim=1)
    rear_sq = torch.sum(torch.square(tau[:, 6:12]), dim=1)
    # 惩罚前后腿能量平方差，并额外温和压低后腿大腿 (index 7, 10) 与后髋 (index 6, 9) 峰值
    rear_hip_thigh_sq = torch.sum(torch.square(tau[:, [6, 7, 9, 10]]), dim=1)
    return 0.5 * torch.abs(rear_sq - front_sq) + 0.5 * rear_hip_thigh_sq


def positive_mechanical_power(env: ManagerBasedRLEnv) -> torch.Tensor:
    """正机械功率消耗惩罚，压低电池母线电流波动与电机温升。"""
    asset: Articulation = env.scene["robot"]
    leg_ids = _resolve_ordered_joint_ids(asset, LEG_JOINT_NAMES)
    power = torch.clamp(asset.data.applied_torque[:, leg_ids] * asset.data.joint_vel[:, leg_ids], min=0.0)
    return torch.sum(power, dim=1)


def feet_slide_penalty(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
    foot_asset_cfg: SceneEntityCfg,
) -> torch.Tensor:
    if isinstance(sensor_cfg.body_ids, slice) or isinstance(foot_asset_cfg.body_ids, slice):
        raise RuntimeError("feet_slide_penalty 的 SceneEntityCfg 未被解析，请显式传入 RewTerm.params！")
    asset: Articulation = env.scene["robot"]
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    contacts = (
        contact_sensor.data.net_forces_w_history[:, :, sensor_cfg.body_ids, :].norm(dim=-1).max(dim=1)[0] > 1.0
    )
    foot_vel_xy = torch.linalg.norm(asset.data.body_lin_vel_w[:, foot_asset_cfg.body_ids, :2], dim=-1)
    return torch.sum(foot_vel_xy * contacts.float(), dim=1)


def base_height_tracking_l2(env: ManagerBasedRLEnv, target_height: float = DEFAULT_BASE_HEIGHT_M) -> torch.Tensor:
    asset: Articulation = env.scene["robot"]
    if hasattr(env, "go2_posture_cmd"):
        h_target = env.go2_posture_cmd[:, 1]
    else:
        h_target = target_height
    return torch.square(asset.data.root_pos_w[:, 2] - h_target)


def base_pitch_tracking_l2(env: ManagerBasedRLEnv) -> torch.Tensor:
    """追踪目标机身俯仰角（Phase 1 固定 0 rad 保持水平；Phase 2 解锁俯身抓物）。"""
    asset: Articulation = env.scene["robot"]
    g_b = asset.data.projected_gravity_b  # 水平时 [0, 0, -1]; 低头 pitch > 0 时 g_x = sin(pitch)
    if hasattr(env, "go2_posture_cmd"):
        pitch_target = env.go2_posture_cmd[:, 0]
        target_gx = torch.sin(pitch_target)
        return torch.square(g_b[:, 0] - target_gx) + torch.square(g_b[:, 1])
    return torch.sum(torch.square(g_b[:, :2]), dim=1)


def randomize_phase2_arm_and_posture(
    env: ManagerBasedRLEnv,
    env_ids: torch.Tensor,
    pitch_range: tuple[float, float] = (-0.25, 0.35),
    height_range: tuple[float, float] = (0.22, 0.33),
    arm_delta_rad: float = 0.55,
) -> None:
    """Phase 2 专用事件：随机采样俯身 pitch/站高指令并驱动 PiPER-L 产生挥臂扰动。"""
    asset: Articulation = env.scene["robot"]
    arm_ids = _resolve_ordered_joint_ids(asset, ARM_JOINT_NAMES)
    if not hasattr(env, "go2_posture_cmd"):
        env.go2_posture_cmd = torch.zeros((env.num_envs, 2), device=env.device, dtype=torch.float32)
        env.go2_posture_cmd[:, 0] = DEFAULT_BODY_PITCH_RAD
        env.go2_posture_cmd[:, 1] = DEFAULT_BASE_HEIGHT_M

    n = len(env_ids)
    env.go2_posture_cmd[env_ids, 0] = torch.empty(n, device=env.device).uniform_(*pitch_range)
    env.go2_posture_cmd[env_ids, 1] = torch.empty(n, device=env.device).uniform_(*height_range)

    stowed = torch.tensor(STOWED_ARM_Q_RAD, device=env.device, dtype=torch.float32).unsqueeze(0)
    delta = torch.empty((n, 6), device=env.device).uniform_(-arm_delta_rad, arm_delta_rad)
    target_arm = stowed + delta
    asset.set_joint_position_target(target_arm, joint_ids=arm_ids, env_ids=env_ids)
