# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

import torch

from isaaclab.assets import Articulation
from isaaclab.managers import SceneEntityCfg


def reset_root_state_atec_train(
    env,
    env_ids: torch.Tensor,
    mode: str,
    block_size: float,
    num_rows: int,
    root_height: float,
    center_y: float = 0.0,
    use_terrain_height: bool = True,
    boundary_height_mode: str = "max",
    include_block_centers: bool = True,
    include_boundaries: bool = True,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
):
    """Reset to uniformly sampled or nearest ATEC spawn points."""

    asset: Articulation = env.scene[asset_cfg.name]
    device = asset.device
    dtype = asset.data.default_root_state.dtype
    map_start_x = -0.5 * float(block_size) * int(num_rows)
    terrain_origins = getattr(env.scene.terrain, "terrain_origins", None)
    terrain_heights = None
    if use_terrain_height and terrain_origins is not None:
        terrain_heights = terrain_origins[: int(num_rows), 0, 2].to(device=device, dtype=dtype)

    spawn_xs = []
    spawn_zs = []
    if include_block_centers:
        centers = map_start_x + (torch.arange(int(num_rows), device=device, dtype=dtype) + 0.5) * float(block_size)
        spawn_xs.append(centers)
        if terrain_heights is not None:
            spawn_zs.append(terrain_heights + float(root_height))
    if include_boundaries and int(num_rows) > 1:
        boundaries = map_start_x + torch.arange(1, int(num_rows), device=device, dtype=dtype) * float(block_size)
        spawn_xs.append(boundaries)
        if terrain_heights is not None:
            left_heights = terrain_heights[:-1]
            right_heights = terrain_heights[1:]
            if boundary_height_mode == "max":
                boundary_heights = torch.maximum(left_heights, right_heights)
            elif boundary_height_mode == "mean":
                boundary_heights = 0.5 * (left_heights + right_heights)
            elif boundary_height_mode == "left":
                boundary_heights = left_heights
            elif boundary_height_mode == "right":
                boundary_heights = right_heights
            else:
                raise ValueError(
                    f"Unsupported ATEC boundary height mode: {boundary_height_mode}. "
                    "Expected 'max', 'mean', 'left', or 'right'."
                )
            spawn_zs.append(boundary_heights + float(root_height))
    if not spawn_xs:
        raise ValueError("ATEC train reset needs at least one spawn source enabled.")
    spawn_x = torch.cat(spawn_xs)
    spawn_z = torch.cat(spawn_zs) if spawn_zs else torch.full_like(spawn_x, float(root_height))
    if use_terrain_height and hasattr(env.scene.terrain, "height_at_xy"):
        spawn_xy = torch.stack((spawn_x, torch.full_like(spawn_x, float(center_y))), dim=1)
        terrain_height_at_spawn = env.scene.terrain.height_at_xy(spawn_xy)
        valid_height = torch.isfinite(terrain_height_at_spawn)
        spawn_z = torch.where(valid_height, terrain_height_at_spawn + float(root_height), spawn_z)

    root_states = asset.data.default_root_state[env_ids].clone()
    positions = root_states[:, 0:3] + env.scene.env_origins[env_ids]

    if mode == "uniform":
        choice = torch.randint(spawn_x.numel(), (len(env_ids),), device=device)
        positions[:, 0] = spawn_x[choice]
        positions[:, 2] = spawn_z[choice]
    elif mode == "nearest":
        current_x = asset.data.root_pos_w[env_ids, 0].clone()
        nearest = torch.argmin(torch.abs(current_x.unsqueeze(1) - spawn_x.unsqueeze(0)), dim=1)
        choice = torch.randint(spawn_x.numel(), (len(env_ids),), device=device)
        has_progress = env.episode_length_buf[env_ids] > 0
        reset_ids = torch.where(has_progress, nearest, choice)
        positions[:, 0] = spawn_x[reset_ids]
        positions[:, 2] = spawn_z[reset_ids]
    else:
        raise ValueError(f"Unsupported ATEC train reset mode: {mode}. Expected 'uniform' or 'nearest'.")

    positions[:, 1] = float(center_y)
    orientations = root_states[:, 3:7]
    velocities = torch.zeros_like(root_states[:, 7:13])
    asset.write_root_pose_to_sim(torch.cat([positions, orientations], dim=-1), env_ids=env_ids)
    asset.write_root_velocity_to_sim(velocities, env_ids=env_ids)
