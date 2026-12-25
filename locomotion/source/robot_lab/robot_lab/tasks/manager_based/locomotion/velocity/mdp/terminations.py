from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.assets import RigidObject
from isaaclab.managers import ManagerTermBase, SceneEntityCfg

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv
    from isaaclab.managers import TerminationTermCfg


class DelayedProjectedGravityFlip(ManagerTermBase):
    """Terminate only after the robot stays flipped for a configured duration."""

    def __init__(self, cfg: "TerminationTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._flipped_time = torch.zeros(env.num_envs, device=env.device)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._flipped_time[env_ids] = 0.0

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
        gravity_z_threshold: float = 0.0,
        delay_s: float = 5.0,
    ) -> torch.Tensor:
        asset: RigidObject = env.scene[asset_cfg.name]
        flipped = asset.data.projected_gravity_b[:, 2] >= gravity_z_threshold
        self._flipped_time = torch.where(
            flipped,
            self._flipped_time + env.step_dt,
            torch.zeros_like(self._flipped_time),
        )
        return self._flipped_time >= delay_s


class DelayedStuck(ManagerTermBase):
    """Terminate after commanded planar motion stays below a velocity threshold."""

    def __init__(self, cfg: "TerminationTermCfg", env: "ManagerBasedRLEnv"):
        super().__init__(cfg, env)
        self._stuck_time = torch.zeros(env.num_envs, device=env.device)
        self._triggered = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        env._robot_lab_stuck_time = self._stuck_time
        env._robot_lab_stuck_triggered = self._triggered

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        if env_ids is None:
            env_ids = slice(None)
        self._stuck_time[env_ids] = 0.0
        self._triggered[env_ids] = False
        self._env._robot_lab_stuck_time = self._stuck_time
        self._env._robot_lab_stuck_triggered = self._triggered

    def __call__(
        self,
        env: "ManagerBasedRLEnv",
        command_name: str,
        command_threshold: float = 1.0,
        velocity_threshold: float = 0.2,
        delay_s: float = 5.0,
        asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ) -> torch.Tensor:
        asset: RigidObject = env.scene[asset_cfg.name]
        cmd_norm = torch.linalg.norm(env.command_manager.get_command(command_name)[:, :2], dim=1)
        body_vel = torch.linalg.norm(asset.data.root_lin_vel_b[:, :2], dim=1)
        stuck = torch.logical_and(cmd_norm >= command_threshold, body_vel <= velocity_threshold)
        self._stuck_time = torch.where(
            stuck,
            self._stuck_time + env.step_dt,
            torch.zeros_like(self._stuck_time),
        )
        self._triggered = self._stuck_time >= delay_s
        env._robot_lab_stuck_time = self._stuck_time
        env._robot_lab_stuck_triggered = self._triggered
        return self._triggered
