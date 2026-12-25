# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

import isaaclab.utils.math as math_utils
from isaaclab.assets import Articulation, RigidObject
from isaaclab.managers import ManagerTermBase, SceneEntityCfg
from isaaclab.sensors import ContactSensor

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv, ManagerBasedRLEnv
    from isaaclab.managers import RewardTermCfg, TerminationTermCfg


def task_d_feet_contact_obs(
    env: ManagerBasedEnv,
    sensor_cfg: SceneEntityCfg,
    threshold: float = 1.0,
) -> torch.Tensor:
    """Foot contact state for the TaskD jump phase."""
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    return _foot_contacts(contact_sensor, sensor_cfg, threshold).float()


def task_d_feet_pos_b_obs(
    env: ManagerBasedEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=".*_foot"),
) -> torch.Tensor:
    """Foot positions in the robot root frame, flattened."""
    asset: Articulation = env.scene[asset_cfg.name]
    body_ids = asset_cfg.body_ids if asset_cfg.body_ids is not None else slice(None)
    body_pos = asset.data.body_pos_w[:, body_ids, :]
    rel_pos = body_pos - asset.data.root_pos_w[:, None, :]
    rel_pos_b = _vectors_to_root_frame(asset.data.root_quat_w, rel_pos)
    return rel_pos_b.reshape(env.num_envs, -1)


def task_d_feet_vel_b_obs(
    env: ManagerBasedEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=".*_foot"),
) -> torch.Tensor:
    """Foot velocities in the robot root frame, flattened."""
    asset: Articulation = env.scene[asset_cfg.name]
    body_ids = asset_cfg.body_ids if asset_cfg.body_ids is not None else slice(None)
    body_vel = asset.data.body_lin_vel_w[:, body_ids, :]
    rel_vel = body_vel - asset.data.root_lin_vel_w[:, None, :]
    rel_vel_b = _vectors_to_root_frame(asset.data.root_quat_w, rel_vel)
    return rel_vel_b.reshape(env.num_envs, -1)


def task_d_state_obs(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """Compact state that helps an MLP disambiguate approach, takeoff, flight, and landing."""
    asset: RigidObject = env.scene[asset_cfg.name]
    root_rel_x = asset.data.root_pos_w[:, 0] - env.scene.env_origins[:, 0]
    root_rel_y = asset.data.root_pos_w[:, 1] - env.scene.env_origins[:, 1]
    root_z = asset.data.root_pos_w[:, 2]
    pit_width = _task_d_pit_width(env)
    far_edge_rel_x = _task_d_far_edge_x(env) - env.scene.env_origins[:, 0]
    return torch.stack((root_rel_x, root_rel_y, root_z, pit_width, far_edge_rel_x), dim=-1)


def task_d_track_lin_vel_xy_jump_exp(
    env: ManagerBasedRLEnv,
    command_name: str,
    speed_std: float = 0.5,
    direction_std: float = 0.5,
    command_threshold: float = 0.1,
    airborne_height_threshold: float = 0.85,
    airborne_min_elapsed_s: float = 0.1,
    contact_threshold: float = 1.0,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    sensor_cfg: SceneEntityCfg = SceneEntityCfg("contact_forces", body_names=".*_foot"),
) -> torch.Tensor:
    """Track xy velocity as separate speed and direction rewards.

    During a jump, speed tracking is treated as perfect so the reward only
    depends on whether the robot is still moving in the commanded direction.
    """
    asset: RigidObject = env.scene[asset_cfg.name]
    command_xy = env.command_manager.get_command(command_name)[:, :2]
    velocity_xy = asset.data.root_lin_vel_b[:, :2]

    command_speed = torch.linalg.norm(command_xy, dim=-1)
    velocity_speed = torch.linalg.norm(velocity_xy, dim=-1)
    moving = command_speed > float(command_threshold)

    speed_error = torch.square(command_speed - velocity_speed)
    speed_reward = torch.exp(-speed_error / float(speed_std) ** 2)

    command_dir = command_xy / torch.clamp(command_speed, min=1.0e-6).unsqueeze(-1)
    velocity_dir = velocity_xy / torch.clamp(velocity_speed, min=1.0e-6).unsqueeze(-1)
    direction_error = torch.sum(torch.square(command_dir - velocity_dir), dim=-1)
    direction_reward = torch.exp(-direction_error / float(direction_std) ** 2)

    standing_reward = torch.exp(-torch.square(velocity_speed) / float(speed_std) ** 2)
    reward = torch.where(moving, speed_reward * direction_reward, standing_reward)

    airborne = _task_d_jump_airborne(
        env,
        asset_cfg=asset_cfg,
        sensor_cfg=sensor_cfg,
        height_threshold=airborne_height_threshold,
        min_elapsed_s=airborne_min_elapsed_s,
        contact_threshold=contact_threshold,
    )
    reward = torch.where(airborne & moving, direction_reward, reward)
    reward *= torch.clamp(-asset.data.projected_gravity_b[:, 2], 0, 0.7) / 0.7
    return reward


def task_d_lin_vel_z_l2_jump_aware(
    env: ManagerBasedRLEnv,
    airborne_height_threshold: float = 0.85,
    airborne_min_elapsed_s: float = 0.1,
    contact_threshold: float = 1.0,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    sensor_cfg: SceneEntityCfg = SceneEntityCfg("contact_forces", body_names=".*_foot"),
) -> torch.Tensor:
    """Penalize base z velocity except while the robot is clearly airborne."""
    asset: RigidObject = env.scene[asset_cfg.name]
    reward = torch.square(asset.data.root_lin_vel_b[:, 2])
    airborne = _task_d_jump_airborne(
        env,
        asset_cfg=asset_cfg,
        sensor_cfg=sensor_cfg,
        height_threshold=airborne_height_threshold,
        min_elapsed_s=airborne_min_elapsed_s,
        contact_threshold=contact_threshold,
    )
    reward = torch.where(airborne, torch.zeros_like(reward), reward)
    reward *= torch.clamp(-asset.data.projected_gravity_b[:, 2], 0, 0.7) / 0.7
    return reward


def task_d_ang_vel_xy_l2_jump_aware(
    env: ManagerBasedRLEnv,
    airborne_height_threshold: float = 0.85,
    airborne_min_elapsed_s: float = 0.1,
    contact_threshold: float = 1.0,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    sensor_cfg: SceneEntityCfg = SceneEntityCfg("contact_forces", body_names=".*_foot"),
) -> torch.Tensor:
    """Penalize roll/pitch angular velocity except while the robot is clearly airborne."""
    asset: RigidObject = env.scene[asset_cfg.name]
    reward = torch.sum(torch.square(asset.data.root_ang_vel_b[:, :2]), dim=1)
    airborne = _task_d_jump_airborne(
        env,
        asset_cfg=asset_cfg,
        sensor_cfg=sensor_cfg,
        height_threshold=airborne_height_threshold,
        min_elapsed_s=airborne_min_elapsed_s,
        contact_threshold=contact_threshold,
    )
    reward = torch.where(airborne, torch.zeros_like(reward), reward)
    reward *= torch.clamp(-asset.data.projected_gravity_b[:, 2], 0, 0.7) / 0.7
    return reward


def task_d_reset_root_state(
    env: ManagerBasedEnv,
    env_ids: torch.Tensor,
    distance_to_near_edge_range: tuple[float, float] = (0.5, 2.5),
    yaw_range: tuple[float, float] = (-0.1, 0.1),
    z_range: tuple[float, float] = (0.0, 0.03),
    roll_range: tuple[float, float] = (-0.05, 0.05),
    pitch_range: tuple[float, float] = (-0.05, 0.05),
    velocity_range: dict[str, tuple[float, float]] | None = None,
    y_margin: float = 1.0,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
):
    """Reset the robot in front of the currently assigned TaskD ditch."""
    asset: RigidObject | Articulation = env.scene[asset_cfg.name]
    root_states = asset.data.default_root_state[env_ids].clone()
    num_resets = len(env_ids)

    x_near_edge = _task_d_bounds(env)[0][env_ids]
    y_min, y_max = _task_d_exposed_ditch_y_bounds(env)
    y_min = y_min[env_ids] + float(y_margin)
    y_max = y_max[env_ids] - float(y_margin)
    y_max = torch.maximum(y_max, y_min)

    distance = math_utils.sample_uniform(
        float(distance_to_near_edge_range[0]),
        float(distance_to_near_edge_range[1]),
        (num_resets,),
        device=asset.device,
    )
    spawn_y = math_utils.sample_uniform(y_min, y_max, (num_resets,), device=asset.device)
    spawn_z = root_states[:, 2] + env.scene.env_origins[env_ids, 2] + math_utils.sample_uniform(
        float(z_range[0]), float(z_range[1]), (num_resets,), device=asset.device
    )

    positions = root_states[:, :3]
    positions[:, 0] = x_near_edge - distance
    positions[:, 1] = spawn_y
    positions[:, 2] = spawn_z

    roll = math_utils.sample_uniform(float(roll_range[0]), float(roll_range[1]), (num_resets,), device=asset.device)
    pitch = math_utils.sample_uniform(float(pitch_range[0]), float(pitch_range[1]), (num_resets,), device=asset.device)
    yaw = math_utils.sample_uniform(float(yaw_range[0]), float(yaw_range[1]), (num_resets,), device=asset.device)
    orientations_delta = math_utils.quat_from_euler_xyz(roll, pitch, yaw)
    orientations = math_utils.quat_mul(root_states[:, 3:7], orientations_delta)

    if velocity_range is None:
        velocity_range = {}
    range_list = [velocity_range.get(key, (0.0, 0.0)) for key in ["x", "y", "z", "roll", "pitch", "yaw"]]
    ranges = torch.tensor(range_list, device=asset.device, dtype=root_states.dtype)
    velocities = root_states[:, 7:13] + math_utils.sample_uniform(
        ranges[:, 0], ranges[:, 1], (num_resets, 6), device=asset.device
    )

    asset.write_root_pose_to_sim(torch.cat([positions, orientations], dim=-1), env_ids=env_ids)
    asset.write_root_velocity_to_sim(velocities, env_ids=env_ids)


class TaskDProgressReward(ManagerTermBase):
    """Dense crossing reward from positive x displacement."""

    def __init__(self, cfg: "RewardTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._prev_root_x = torch.zeros(env.num_envs, device=env.device)
        self._initialized = False

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        asset: RigidObject = self._env.scene["robot"]
        self._prev_root_x[env_ids] = asset.data.root_pos_w[env_ids, 0]
        self._initialized = True

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        command_name: str = "base_velocity",
        command_threshold: float = 0.1,
        max_delta: float = 0.08,
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ) -> torch.Tensor:
        asset: RigidObject = env.scene[asset_cfg.name]
        root_x = asset.data.root_pos_w[:, 0]
        if not self._initialized:
            self._prev_root_x.copy_(root_x)
            self._initialized = True
        delta_x = root_x - self._prev_root_x
        self._prev_root_x.copy_(root_x)
        walking = env.command_manager.get_command(command_name)[:, 0] > command_threshold
        return torch.clamp(delta_x, min=0.0, max=max_delta) * walking.float()


class TaskDMaxHeightReward(ManagerTermBase):
    """Reward only the newly reached root height above a threshold for moving-command episodes."""

    def __init__(self, cfg: "RewardTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._rewarded_excess_height = torch.zeros(env.num_envs, device=env.device)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._rewarded_excess_height[env_ids] = 0.0

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        height_threshold: float = 0.85,
        min_elapsed_s: float = 0.0,
        command_name: str = "base_velocity",
        command_threshold: float = 0.1,
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ) -> torch.Tensor:
        asset: RigidObject = env.scene[asset_cfg.name]
        moving = env.command_manager.get_command(command_name)[:, 0] > command_threshold
        elapsed = env.episode_length_buf.float() * env.step_dt
        elapsed_enough = elapsed >= float(min_elapsed_s)
        excess_height = torch.clamp(asset.data.root_pos_w[:, 2] - float(height_threshold), min=0.0)
        new_excess = torch.clamp(excess_height - self._rewarded_excess_height, min=0.0)
        reward = new_excess * moving.float() * elapsed_enough.float()
        self._rewarded_excess_height = torch.where(
            elapsed_enough,
            torch.maximum(self._rewarded_excess_height, excess_height),
            self._rewarded_excess_height,
        )
        return reward


class TaskDAllFeetAirborneReward(ManagerTermBase):
    """One-shot reward when all four feet are airborne after the episode starts."""

    def __init__(self, cfg: "RewardTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        env._task_d_all_airborne = self._triggered

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._triggered[env_ids] = False
        self._env._task_d_all_airborne = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        sensor_cfg: SceneEntityCfg,
        threshold: float = 1.0,
        min_elapsed_s: float = 0.1,
        height_threshold: float = 0.0,
        command_name: str = "base_velocity",
        command_threshold: float = 0.1,
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ) -> torch.Tensor:
        asset: RigidObject = env.scene[asset_cfg.name]
        contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
        contacts = _foot_contacts(contact_sensor, sensor_cfg, threshold)
        elapsed = env.episode_length_buf.float() * env.step_dt
        walking = env.command_manager.get_command(command_name)[:, 0] > command_threshold
        high_enough = asset.data.root_pos_w[:, 2] > float(height_threshold)
        event = (~contacts.any(dim=1)) & (elapsed >= min_elapsed_s) & high_enough & walking
        reward = event & (~self._triggered)
        self._triggered |= reward
        env._task_d_all_airborne = self._triggered
        return reward.float()


class TaskDFarSideContactReward(ManagerTermBase):
    """Reward new farthest contact distance on the far side of the ditch."""

    def __init__(self, cfg: "RewardTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        self._rewarded_excess_x = torch.zeros(env.num_envs, device=env.device)
        env._task_d_far_side_contact = self._triggered

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._triggered[env_ids] = False
        self._rewarded_excess_x[env_ids] = 0.0
        self._env._task_d_far_side_contact = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        sensor_cfg: SceneEntityCfg,
        asset_cfg: SceneEntityCfg,
        threshold: float = 1.0,
        margin: float = 0.0,
        command_name: str = "base_velocity",
        command_threshold: float = 0.1,
    ) -> torch.Tensor:
        asset: Articulation = env.scene[asset_cfg.name]
        contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
        contacts = _foot_contacts(contact_sensor, sensor_cfg, threshold)
        far_edge_x = _task_d_far_edge_x(env)[:, None] + margin
        body_ids = asset_cfg.body_ids if asset_cfg.body_ids is not None else slice(None)
        body_x = asset.data.body_pos_w[:, body_ids, 0]
        walking = env.command_manager.get_command(command_name)[:, 0] > command_threshold

        contact_excess = torch.where((body_x > far_edge_x) & contacts, body_x - far_edge_x, torch.zeros_like(body_x))
        current_excess = torch.max(contact_excess, dim=1).values
        new_excess = torch.clamp(current_excess - self._rewarded_excess_x, min=0.0) * walking.float()
        self._rewarded_excess_x = torch.where(
            walking,
            torch.maximum(self._rewarded_excess_x, current_excess),
            self._rewarded_excess_x,
        )
        self._triggered.copy_(new_excess > 0.0)
        env._task_d_far_side_contact = self._triggered
        return new_excess


class TaskDFinalCrossingReward(ManagerTermBase):
    """One-shot success reward once all robot bodies have cleared the far side."""

    def __init__(self, cfg: "RewardTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        env._task_d_success = self._triggered
        if not hasattr(env, "_task_d_curriculum_success"):
            env._task_d_curriculum_success = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._triggered[env_ids] = False
        self._env._task_d_success = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=".*"),
        margin: float = 0.25,
        command_name: str = "base_velocity",
        command_threshold: float = 0.1,
    ) -> torch.Tensor:
        walking = env.command_manager.get_command(command_name)[:, 0] > command_threshold
        event = _task_d_full_crossing(env, asset_cfg, margin) & walking
        reward = event & (~self._triggered)
        self._triggered |= reward
        env._task_d_success = self._triggered
        env._task_d_curriculum_success |= reward
        return reward.float()


class TaskDDitchFailure(ManagerTermBase):
    """Fail when any robot body enters the ditch volume below a height threshold."""

    def __init__(self, cfg: "TerminationTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        env._task_d_ditch_failure = self._triggered

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._triggered[env_ids] = False
        self._env._task_d_ditch_failure = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=".*"),
        z_threshold: float = 0.2,
    ) -> torch.Tensor:
        self._triggered = _task_d_body_in_ditch(env, asset_cfg, z_threshold)
        env._task_d_ditch_failure = self._triggered
        return self._triggered


class TaskDSuccessTermination(ManagerTermBase):
    """End the episode cleanly after a complete crossing so curriculum can advance."""

    def __init__(self, cfg: "TerminationTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        if not hasattr(env, "_task_d_success"):
            env._task_d_success = self._triggered
        if not hasattr(env, "_task_d_curriculum_success"):
            env._task_d_curriculum_success = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._triggered[env_ids] = False
        if hasattr(self._env, "_task_d_success"):
            self._env._task_d_success[env_ids] = False
        else:
            self._env._task_d_success = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=".*"),
        margin: float = 0.25,
    ) -> torch.Tensor:
        self._triggered = _task_d_full_crossing(env, asset_cfg, margin)
        env._task_d_success = env._task_d_success | self._triggered if hasattr(env, "_task_d_success") else self._triggered
        env._task_d_curriculum_success |= self._triggered
        return self._triggered


class TaskDCellBoundsFailure(ManagerTermBase):
    """Fail when the robot root leaves its assigned terrain cell."""

    def __init__(self, cfg: "TerminationTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        env._task_d_cell_bounds_failure = self._triggered

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._triggered[env_ids] = False
        self._env._task_d_cell_bounds_failure = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
        x_range: tuple[float, float] = (-1.5, 10.0),
        y_range: tuple[float, float] = (-3.8, 3.8),
    ) -> torch.Tensor:
        asset: RigidObject = env.scene[asset_cfg.name]
        rel_xy = asset.data.root_pos_w[:, :2] - env.scene.env_origins[:, :2]
        out_x = (rel_xy[:, 0] < float(x_range[0])) | (rel_xy[:, 0] > float(x_range[1]))
        out_y = (rel_xy[:, 1] < float(y_range[0])) | (rel_xy[:, 1] > float(y_range[1]))
        self._triggered = out_x | out_y
        env._task_d_cell_bounds_failure = self._triggered
        return self._triggered


def task_d_ditch_failure_penalty(env: "ManagerBasedRLEnv") -> torch.Tensor:
    """Reward term that is multiplied by a negative weight in the config."""
    if hasattr(env, "_task_d_ditch_failure"):
        return env._task_d_ditch_failure.float()
    return torch.zeros(env.num_envs, device=env.device)


def task_d_pit_width_curriculum(
    env: "ManagerBasedRLEnv",
    env_ids: Sequence[int],
    failure_demote: bool = True,
    command_name: str = "base_velocity",
    command_threshold: float = 0.1,
) -> torch.Tensor:
    """Update TaskD terrain rows per env, matching the normal terrain curriculum style."""
    terrain = env.scene.terrain
    if not hasattr(terrain, "terrain_levels"):
        return torch.tensor(0.0, device=env.device)

    env_ids_t = torch.as_tensor(env_ids, device=env.device, dtype=torch.long)
    if hasattr(env, "_task_d_curriculum_success"):
        success = env._task_d_curriculum_success[env_ids_t].clone()
    elif hasattr(env, "_task_d_success"):
        success = env._task_d_success[env_ids_t].clone()
    else:
        success = torch.zeros(len(env_ids_t), dtype=torch.bool, device=env.device)

    command = env.command_manager.get_command(command_name)[env_ids_t, :2]
    moving = torch.linalg.norm(command, dim=1) > float(command_threshold)
    move_up = success & moving
    move_down = (~success) & moving if bool(failure_demote) else torch.zeros_like(success)
    terrain.update_env_origins(env_ids_t, move_up, move_down)
    env._task_d_last_success_rate = success.float().mean() if len(env_ids_t) > 0 else torch.tensor(0.0, device=env.device)
    if hasattr(env, "_task_d_curriculum_success"):
        env._task_d_curriculum_success[env_ids_t] = False
    return torch.mean(_task_d_pit_width(env))


def task_d_random_terrain(
    env: "ManagerBasedRLEnv",
    env_ids: Sequence[int],
) -> torch.Tensor:
    """Uniformly reassign resetting environments to any TaskD terrain cell."""
    terrain = env.scene.terrain
    terrain_origins = getattr(terrain, "terrain_origins", None)
    if terrain_origins is None or not hasattr(terrain, "terrain_levels"):
        return torch.tensor(0.0, device=env.device)

    if isinstance(env_ids, slice):
        env_ids_t = torch.arange(env.num_envs, device=env.device)[env_ids]
    else:
        env_ids_t = torch.as_tensor(env_ids, device=env.device, dtype=torch.long)
    if env_ids_t.numel() == 0:
        return torch.tensor(0.0, device=env.device)

    num_rows, num_cols = terrain_origins.shape[:2]
    terrain.terrain_levels[env_ids_t] = torch.randint(
        0, num_rows, (env_ids_t.numel(),), device=env.device
    )
    terrain.terrain_types[env_ids_t] = torch.randint(
        0, num_cols, (env_ids_t.numel(),), device=env.device
    )
    terrain.env_origins[env_ids_t] = terrain_origins[
        terrain.terrain_levels[env_ids_t],
        terrain.terrain_types[env_ids_t],
    ]
    return torch.mean(_task_d_pit_width(env)[env_ids_t])


def _vectors_to_root_frame(root_quat_w: torch.Tensor, vectors_w: torch.Tensor) -> torch.Tensor:
    num_envs, num_vectors, _ = vectors_w.shape
    flat_vectors = vectors_w.reshape(num_envs * num_vectors, 3)
    flat_quat = root_quat_w.repeat_interleave(num_vectors, dim=0)
    return math_utils.quat_apply_inverse(flat_quat, flat_vectors).reshape(num_envs, num_vectors, 3)


def _foot_contacts(contact_sensor: ContactSensor, sensor_cfg: SceneEntityCfg, threshold: float) -> torch.Tensor:
    body_ids = sensor_cfg.body_ids if sensor_cfg.body_ids is not None else slice(None)
    forces = contact_sensor.data.net_forces_w_history[:, :, body_ids, :]
    return forces.norm(dim=-1).max(dim=1)[0] > float(threshold)


def _task_d_jump_airborne(
    env: "ManagerBasedRLEnv",
    asset_cfg: SceneEntityCfg,
    sensor_cfg: SceneEntityCfg,
    height_threshold: float,
    min_elapsed_s: float,
    contact_threshold: float,
) -> torch.Tensor:
    asset: RigidObject = env.scene[asset_cfg.name]
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    contacts = _foot_contacts(contact_sensor, sensor_cfg, contact_threshold)
    high_enough = asset.data.root_pos_w[:, 2] > float(height_threshold)
    elapsed = env.episode_length_buf.float() * env.step_dt
    return (elapsed >= float(min_elapsed_s)) & high_enough & (~contacts.any(dim=1))


def _task_d_pit_width(env: "ManagerBasedRLEnv") -> torch.Tensor:
    sub_cfg = _task_d_subterrain_cfg(env)
    lo, hi = tuple(getattr(sub_cfg, "pit_width_range", (1.6, 1.7)))
    difficulty = _task_d_difficulty(env)
    return float(lo) + difficulty * (float(hi) - float(lo))


def _task_d_difficulty(env: "ManagerBasedRLEnv") -> torch.Tensor:
    terrain = env.scene.terrain
    terrain_levels = getattr(terrain, "terrain_levels", None)
    if terrain_levels is None:
        return torch.ones(env.num_envs, device=env.device)
    num_rows = max(int(getattr(terrain.cfg.terrain_generator, "num_rows", 1)), 1)
    if num_rows <= 1:
        return torch.ones(env.num_envs, device=env.device)
    return torch.clamp(terrain_levels.float() / float(num_rows - 1), 0.0, 1.0)


def _task_d_bounds(env: "ManagerBasedRLEnv") -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
    sub_cfg = _task_d_subterrain_cfg(env)
    terrain_cfg = env.scene.terrain.cfg.terrain_generator
    size_x, size_y = tuple(getattr(terrain_cfg, "size", (12.0, 8.0)))
    border_width = float(getattr(sub_cfg, "border_width", 1.0))
    pit_width = _task_d_pit_width(env)
    rel_center_x = float(size_x) * 0.5 - float(size_x) * 0.15
    rel_center_y = 0.0
    half_y = (float(size_y) - border_width - 0.2) * 0.5
    center_x = env.scene.env_origins[:, 0] + rel_center_x
    center_y = env.scene.env_origins[:, 1] + rel_center_y
    x_min = center_x - pit_width * 0.5
    x_max = center_x + pit_width * 0.5
    y_min = center_y - half_y
    y_max = center_y + half_y
    return x_min, x_max, y_min, y_max


def _task_d_exposed_ditch_y_bounds(env: "ManagerBasedEnv") -> tuple[torch.Tensor, torch.Tensor]:
    """Return the y span of the open ditch, excluding the side occupied by the platform."""
    sub_cfg = _task_d_subterrain_cfg(env)
    terrain_cfg = env.scene.terrain.cfg.terrain_generator
    _, size_y = tuple(getattr(terrain_cfg, "size", (12.0, 8.0)))
    border_width = float(getattr(sub_cfg, "border_width", 1.0))
    inner_half_y = (float(size_y) - border_width - 0.2) * 0.5

    platform_center_y = float(size_y) * 0.75
    platform_half_y = (float(size_y) * 0.5 - border_width) * 0.5
    platform_min_rel_y = platform_center_y - platform_half_y - float(size_y) * 0.5

    y_min = env.scene.env_origins[:, 1] - inner_half_y
    y_max = env.scene.env_origins[:, 1] + min(inner_half_y, platform_min_rel_y)
    return y_min, y_max


def _task_d_far_edge_x(env: "ManagerBasedRLEnv") -> torch.Tensor:
    return _task_d_bounds(env)[1]


def _task_d_body_in_ditch(
    env: "ManagerBasedRLEnv",
    asset_cfg: SceneEntityCfg,
    z_threshold: float,
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    body_ids = asset_cfg.body_ids if asset_cfg.body_ids is not None else slice(None)
    body_pos = asset.data.body_pos_w[:, body_ids, :]
    x_min, x_max, y_min, y_max = _task_d_bounds(env)
    in_x = (body_pos[:, :, 0] >= x_min[:, None]) & (body_pos[:, :, 0] <= x_max[:, None])
    in_y = (body_pos[:, :, 1] >= y_min[:, None]) & (body_pos[:, :, 1] <= y_max[:, None])
    below = body_pos[:, :, 2] < float(z_threshold)
    return (in_x & in_y & below).any(dim=1)


def _task_d_full_crossing(
    env: "ManagerBasedRLEnv",
    asset_cfg: SceneEntityCfg,
    margin: float = 0.25,
) -> torch.Tensor:
    asset: Articulation = env.scene[asset_cfg.name]
    body_ids = asset_cfg.body_ids if asset_cfg.body_ids is not None else slice(None)
    body_x = asset.data.body_pos_w[:, body_ids, 0]
    return torch.min(body_x, dim=1).values > (_task_d_far_edge_x(env) + float(margin))


def _task_d_subterrain_cfg(env: "ManagerBasedRLEnv"):
    sub_terrains = env.scene.terrain.cfg.terrain_generator.sub_terrains
    if "pit_and_platform" not in sub_terrains:
        raise KeyError("TaskD terrain requires a 'pit_and_platform' sub-terrain.")
    return sub_terrains["pit_and_platform"]
