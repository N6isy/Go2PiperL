# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

from collections.abc import Sequence

import torch

from isaaclab.utils import configclass

import robot_lab.tasks.manager_based.locomotion.velocity.mdp as mdp


class AtecTrainVelocityCommand(mdp.UniformVelocityCommand):
    """Training command: half forward-only, half random planar velocity."""

    cfg: "AtecTrainVelocityCommandCfg"

    def _resample_command(self, env_ids: Sequence[int]):
        env_ids_t = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        count = len(env_ids_t)
        r = torch.empty(count, device=self.device)
        forward_mask = r.uniform_(0.0, 1.0) < float(self.cfg.forward_only_prob)
        random_mask = ~forward_mask

        self.vel_command_b[env_ids_t, :] = 0.0

        if forward_mask.any():
            ids = env_ids_t[forward_mask]
            sample = torch.empty(len(ids), device=self.device)
            self.vel_command_b[ids, 0] = sample.uniform_(*self.cfg.forward_lin_vel_x)

        if random_mask.any():
            ids = env_ids_t[random_mask]
            sample = torch.empty(len(ids), device=self.device)
            self.vel_command_b[ids, 0] = sample.uniform_(*self.cfg.random_lin_vel_x)
            self.vel_command_b[ids, 1] = sample.uniform_(*self.cfg.random_lin_vel_y)
            self.vel_command_b[ids, 2] = sample.uniform_(*self.cfg.random_ang_vel_z)

        self.is_standing_env[env_ids_t] = False
        self.is_heading_env[env_ids_t] = False


@configclass
class AtecTrainVelocityCommandCfg(mdp.UniformVelocityCommandCfg):
    class_type: type = AtecTrainVelocityCommand
    forward_only_prob: float = 0.5
    forward_lin_vel_x: tuple[float, float] = (2.0, 4.0)
    random_lin_vel_x: tuple[float, float] = (-2.0, 4.0)
    random_lin_vel_y: tuple[float, float] = (-2.0, 2.0)
    random_ang_vel_z: tuple[float, float] = (-1.5, 1.5)
