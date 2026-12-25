# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

import isaaclab.utils.math as math_utils
from isaaclab.managers import CommandTerm, CommandTermCfg
from isaaclab.utils import configclass

import robot_lab.tasks.manager_based.locomotion.velocity.mdp as mdp

from .utils import is_robot_on_terrain

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv


class UniformThresholdVelocityCommand(mdp.UniformVelocityCommand):
    """Command generator that generates a velocity command in SE(2) from uniform distribution with threshold.

    This command generator automatically detects "pits" terrain and applies restrictions:
    - For pit terrains: only allow forward movement (no lateral or rotational movement)
    """

    cfg: mdp.UniformThresholdVelocityCommandCfg  # type: ignore
    """The configuration of the command generator."""

    def __init__(self, cfg: mdp.UniformThresholdVelocityCommandCfg, env: ManagerBasedEnv):
        """Initialize the command generator.

        Args:
            cfg: The configuration of the command generator.
            env: The environment.
        """
        super().__init__(cfg, env)
        # Track which robots were on pit terrain in the previous step
        self.was_on_pit = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

    def _resample_command(self, env_ids: Sequence[int]):
        """Resample velocity commands with threshold."""
        super()._resample_command(env_ids)
        # set small commands to zero
        threshold = float(getattr(self.cfg, "small_command_threshold", 0.2))
        if threshold > 0.0:
            self.vel_command_b[env_ids, :2] *= (
                torch.norm(self.vel_command_b[env_ids, :2], dim=1) > threshold
            ).unsqueeze(1)

    def _update_command(self):
        """Update commands and apply terrain-aware restrictions in real-time.

        This function:
        1. Calls parent's update to handle heading and standing envs
        2. Checks which robots are currently on pit terrain
        3. For robots leaving pits: resamples their commands
        4. For robots on pits: restricts to forward-only movement and sets heading to 0
        """
        # First, call parent's update command
        super()._update_command()

        if not getattr(self.cfg, "restrict_pits", True):
            return

        # Check which robots are currently on pit terrain (real-time check every step)
        on_pits = is_robot_on_terrain(self._env, "pits")

        # Find robots that just left pit terrain (need to resample)
        left_pit_mask = self.was_on_pit & ~on_pits
        if left_pit_mask.any():
            left_pit_env_ids = torch.where(left_pit_mask)[0]
            # Resample commands for robots that left pits
            self._resample_command(left_pit_env_ids)

        # For robots currently on pits: restrict to forward-only movement with min/max speed
        if on_pits.any():
            pit_env_ids = torch.where(on_pits)[0]
            pit_min_speed, pit_max_speed = getattr(self.cfg, "pit_forward_speed_range", (0.3, 0.6))
            # Force forward-only movement with min and max speed limits
            self.vel_command_b[pit_env_ids, 0] = torch.clamp(
                torch.abs(self.vel_command_b[pit_env_ids, 0]), min=float(pit_min_speed), max=float(pit_max_speed)
            )
            self.vel_command_b[pit_env_ids, 1] = 0.0  # no lateral movement
            self.vel_command_b[pit_env_ids, 2] = 0.0  # no yaw rotation
            # Set heading to 0 for pit robots
            if self.cfg.heading_command:
                self.heading_target[pit_env_ids] = 0.0

        # Update tracking state
        self.was_on_pit = on_pits


@configclass
class UniformThresholdVelocityCommandCfg(mdp.UniformVelocityCommandCfg):
    """Configuration for the uniform threshold velocity command generator."""

    class_type: type = UniformThresholdVelocityCommand
    small_command_threshold: float = 0.2
    restrict_pits: bool = True
    pit_forward_speed_range: tuple[float, float] = (0.3, 0.6)


class MixedModeVelocityCommand(UniformThresholdVelocityCommand):
    """Velocity command with mixed single-axis and omni-directional modes.

    Distribution:
      70% – omni-directional (vx, vy, vyaw all random)
      20% – forward-only  (vy=0, vyaw=0)
      10% – lateral-only  (vx=0, vyaw=0)
    """

    cfg: "MixedModeVelocityCommandCfg"
    """The configuration of the command generator."""

    def __init__(self, cfg: "MixedModeVelocityCommandCfg", env: ManagerBasedEnv):
        super().__init__(cfg, env)
        # Keep the sampled XY command separate from the command exposed to the
        # policy. A low-speed limit is temporary, so the full command must be
        # recoverable as soon as the base has accelerated past the threshold.
        self._unlimited_vel_command_xy = self.vel_command_b[:, :2].clone()

    def _resample_command(self, env_ids: Sequence[int]):
        super()._resample_command(env_ids)
        env_ids_t = torch.as_tensor(env_ids, device=self.device)

        r = torch.rand(len(env_ids), device=self.device)
        fwd_mask = r < self.cfg.forward_only_prob
        lat_mask = (r >= self.cfg.forward_only_prob) & (
            r < self.cfg.forward_only_prob + self.cfg.lateral_only_prob
        )

        if fwd_mask.any():
            fwd_ids = env_ids_t[fwd_mask]
            self.vel_command_b[fwd_ids, 1] = 0.0   # zero lateral
            self.vel_command_b[fwd_ids, 2] = 0.0   # zero yaw

        if lat_mask.any():
            lat_ids = env_ids_t[lat_mask]
            self.vel_command_b[lat_ids, 0] = 0.0   # zero forward
            self.vel_command_b[lat_ids, 2] = 0.0   # zero yaw

        # Quantize xy velocity commands (not yaw) for cleaner command signals.
        # The remaining probability keeps raw continuous commands.
        round1_prob = max(0.0, min(1.0, float(self.cfg.round_1_decimal_prob)))
        round0_prob = max(0.0, min(1.0 - round1_prob, float(self.cfg.round_integer_prob)))
        q = torch.rand(len(env_ids), device=self.device)
        round1_mask = q < round1_prob
        round0_mask = (q >= round1_prob) & (q < round1_prob + round0_prob)
        if round1_mask.any():
            ids = env_ids_t[round1_mask]
            self.vel_command_b[ids, :2] = torch.round(self.vel_command_b[ids, :2] * 10.0) / 10.0
        if round0_mask.any():
            ids = env_ids_t[round0_mask]
            self.vel_command_b[ids, :2] = torch.round(self.vel_command_b[ids, :2])

        # During construction the parent may dispatch here before the backing
        # buffer above has been created.
        if hasattr(self, "_unlimited_vel_command_xy"):
            self._unlimited_vel_command_xy[env_ids_t] = self.vel_command_b[env_ids_t, :2]

    def _update_command(self):
        if self.cfg.limit_command_by_base_speed:
            # Undo the previous step's temporary limit before applying normal
            # heading, standing, and terrain-specific command updates.
            self.vel_command_b[:, :2] = self._unlimited_vel_command_xy

        super()._update_command()

        if not self.cfg.limit_command_by_base_speed:
            return

        base_speed = torch.linalg.norm(self.robot.data.root_lin_vel_b[:, :2], dim=1)
        command_speed = torch.linalg.norm(self.vel_command_b[:, :2], dim=1)
        max_command_speed = float(self.cfg.low_base_speed_max_command_speed)
        scale = torch.clamp(max_command_speed / torch.clamp(command_speed, min=1.0e-6), max=1.0)
        scale = torch.where(
            base_speed < float(self.cfg.base_speed_threshold),
            scale,
            torch.ones_like(scale),
        )
        self.vel_command_b[:, :2] *= scale.unsqueeze(1)


@configclass
class MixedModeVelocityCommandCfg(UniformThresholdVelocityCommandCfg):
    """Configuration for the mixed-mode velocity command generator."""

    class_type: type = MixedModeVelocityCommand

    forward_only_prob: float = 0.2
    lateral_only_prob: float = 0.1
    round_1_decimal_prob: float = 0.15
    round_integer_prob: float = 0.05
    limit_command_by_base_speed: bool = False
    base_speed_threshold: float = 0.5
    low_base_speed_max_command_speed: float = 1.0


class TaskDVelocityCommand(UniformThresholdVelocityCommand):
    """TaskD command mix: explicit standing episodes plus forward crossing episodes."""

    cfg: "TaskDVelocityCommandCfg"

    def __init__(self, cfg: "TaskDVelocityCommandCfg", env: ManagerBasedEnv):
        super().__init__(cfg, env)
        self.crossing_target_w = torch.zeros(self.num_envs, 2, device=self.device)
        self.crossing_speed = torch.zeros(self.num_envs, device=self.device)
        self.crossing_heading_offset = torch.zeros(self.num_envs, device=self.device)
        self.crossing_yaw_rate = torch.zeros(self.num_envs, device=self.device)

    def _resample_command(self, env_ids: Sequence[int]):
        env_ids_t = torch.as_tensor(env_ids, device=self.device)
        standing_prob = max(0.0, min(1.0, float(self.cfg.standing_probability)))
        standing = torch.rand(len(env_ids), device=self.device) < standing_prob
        walking = ~standing
        self.is_standing_env[env_ids_t] = standing
        self.is_heading_env[env_ids_t] = False

        if standing.any():
            standing_ids = env_ids_t[standing]
            self.vel_command_b[standing_ids, :] = 0.0
            if self.cfg.heading_command:
                self.heading_target[standing_ids] = 0.0

        if walking.any():
            walking_ids = env_ids_t[walking]
            asset = self.robot
            root_xy = asset.data.root_pos_w[walking_ids, :2]
            target_x = _task_d_far_edge_x(self._env)[walking_ids] + float(self.cfg.crossing_target_x_margin)
            target_y = root_xy[:, 1] + _sample_uniform(
                self.cfg.crossing_target_y_offset, (int(walking.sum().item()),), self.device
            )
            self.crossing_target_w[walking_ids, 0] = target_x
            self.crossing_target_w[walking_ids, 1] = target_y
            self.crossing_speed[walking_ids] = _sample_uniform(
                self.cfg.crossing_speed, (int(walking.sum().item()),), self.device
            )
            self.crossing_heading_offset[walking_ids] = _sample_uniform(
                self.cfg.walking_heading, (int(walking.sum().item()),), self.device
            )
            self.crossing_yaw_rate[walking_ids] = _sample_uniform(
                self.cfg.walking_ang_vel_z, (int(walking.sum().item()),), self.device
            )
            if self.cfg.heading_command:
                self.is_heading_env[walking_ids] = (
                    torch.rand(int(walking.sum().item()), device=self.device) <= self.cfg.rel_heading_envs
                )
            self._update_crossing_command(walking_ids)

    def _update_command(self):
        walking_ids = (~self.is_standing_env).nonzero(as_tuple=False).flatten()
        if len(walking_ids) > 0:
            self._update_crossing_command(walking_ids)

        standing_ids = self.is_standing_env.nonzero(as_tuple=False).flatten()
        if len(standing_ids) > 0:
            self.vel_command_b[standing_ids, :] = 0.0
            if self.cfg.heading_command:
                self.heading_target[standing_ids] = 0.0

    def _update_crossing_command(self, env_ids: torch.Tensor):
        if len(env_ids) == 0:
            return

        root_xy = self.robot.data.root_pos_w[env_ids, :2]
        direction_xy_w = self.crossing_target_w[env_ids] - root_xy
        direction_w = torch.cat(
            (direction_xy_w, torch.zeros((len(env_ids), 1), device=self.device, dtype=direction_xy_w.dtype)),
            dim=-1,
        )
        direction_b = math_utils.quat_apply_inverse(
            math_utils.yaw_quat(self.robot.data.root_quat_w[env_ids]), direction_w
        )[:, :2]
        direction_norm = torch.clamp(torch.linalg.norm(direction_b, dim=-1, keepdim=True), min=1.0e-6)
        self.vel_command_b[env_ids, :2] = direction_b / direction_norm * self.crossing_speed[env_ids, None]
        self.vel_command_b[env_ids, 2] = self.crossing_yaw_rate[env_ids]

        if self.cfg.heading_command:
            heading_target = torch.atan2(direction_w[:, 1], direction_w[:, 0]) + self.crossing_heading_offset[env_ids]
            self.heading_target[env_ids] = heading_target
            heading_ids = env_ids[self.is_heading_env[env_ids]]
            if len(heading_ids) > 0:
                heading_error = math_utils.wrap_to_pi(self.heading_target[heading_ids] - self.robot.data.heading_w[heading_ids])
                self.vel_command_b[heading_ids, 2] = torch.clip(
                    self.cfg.heading_control_stiffness * heading_error,
                    min=self.cfg.ranges.ang_vel_z[0],
                    max=self.cfg.ranges.ang_vel_z[1],
                )


def _sample_uniform(value_range: tuple[float, float], shape: tuple[int, ...], device: str) -> torch.Tensor:
    lo, hi = float(value_range[0]), float(value_range[1])
    return torch.empty(shape, device=device).uniform_(lo, hi)


def _task_d_far_edge_x(env: ManagerBasedEnv) -> torch.Tensor:
    sub_cfg = env.scene.terrain.cfg.terrain_generator.sub_terrains["pit_and_platform"]
    terrain_cfg = env.scene.terrain.cfg.terrain_generator
    size_x, _ = tuple(getattr(terrain_cfg, "size", (12.0, 8.0)))
    lo, hi = tuple(getattr(sub_cfg, "pit_width_range", (1.6, 1.7)))
    terrain_levels = getattr(env.scene.terrain, "terrain_levels", None)
    if terrain_levels is None:
        difficulty = torch.ones(env.num_envs, device=env.device)
    else:
        num_rows = max(int(getattr(terrain_cfg, "num_rows", 1)), 1)
        if num_rows <= 1:
            difficulty = torch.ones(env.num_envs, device=env.device)
        else:
            difficulty = torch.clamp(terrain_levels.float() / float(num_rows - 1), 0.0, 1.0)
    pit_width = float(lo) + difficulty * (float(hi) - float(lo))
    rel_center_x = float(size_x) * 0.5 - float(size_x) * 0.15
    return env.scene.env_origins[:, 0] + rel_center_x + pit_width * 0.5


@configclass
class TaskDVelocityCommandCfg(UniformThresholdVelocityCommandCfg):
    """Configuration for TaskD standing/crossing velocity commands."""

    class_type: type = TaskDVelocityCommand

    standing_probability: float = 0.1
    walking_lin_vel_x: tuple[float, float] = (0.6, 1.4)
    walking_lin_vel_y: tuple[float, float] = (-0.12, 0.12)
    walking_ang_vel_z: tuple[float, float] = (-0.05, 0.05)
    walking_heading: tuple[float, float] = (-0.1, 0.1)
    crossing_speed: tuple[float, float] = (0.6, 1.4)
    crossing_target_x_margin: float = 0.5
    crossing_target_y_offset: tuple[float, float] = (-0.25, 0.25)


class DiscreteCommandController(CommandTerm):
    """
    Command generator that assigns discrete commands to environments.

    Commands are stored as a list of predefined integers.
    The controller maps these commands by their indices (e.g., index 0 -> 10, index 1 -> 20).
    """

    cfg: DiscreteCommandControllerCfg
    """Configuration for the command controller."""

    def __init__(self, cfg: DiscreteCommandControllerCfg, env: ManagerBasedEnv):
        """
        Initialize the command controller.

        Args:
            cfg: The configuration of the command controller.
            env: The environment object.
        """
        # Initialize the base class
        super().__init__(cfg, env)

        # Validate that available_commands is non-empty
        if not self.cfg.available_commands:
            raise ValueError("The available_commands list cannot be empty.")

        # Ensure all elements are integers
        if not all(isinstance(cmd, int) for cmd in self.cfg.available_commands):
            raise ValueError("All elements in available_commands must be integers.")

        # Store the available commands
        self.available_commands = self.cfg.available_commands

        # Create buffers to store the command
        # -- command buffer: stores discrete action indices for each environment
        self.command_buffer = torch.zeros(self.num_envs, dtype=torch.int32, device=self.device)

        # -- current_commands: stores a snapshot of the current commands (as integers)
        self.current_commands = [self.available_commands[0]] * self.num_envs  # Default to the first command

    def __str__(self) -> str:
        """Return a string representation of the command controller."""
        return (
            "DiscreteCommandController:\n"
            f"\tNumber of environments: {self.num_envs}\n"
            f"\tAvailable commands: {self.available_commands}\n"
        )

    """
    Properties
    """

    @property
    def command(self) -> torch.Tensor:
        """Return the current command buffer. Shape is (num_envs, 1)."""
        return self.command_buffer

    """
    Implementation specific functions.
    """

    def _update_metrics(self):
        """Update metrics for the command controller."""
        pass

    def _resample_command(self, env_ids: Sequence[int]):
        """Resample commands for the given environments."""
        sampled_indices = torch.randint(
            len(self.available_commands), (len(env_ids),), dtype=torch.int32, device=self.device
        )
        sampled_commands = torch.tensor(
            [self.available_commands[idx.item()] for idx in sampled_indices], dtype=torch.int32, device=self.device
        )
        self.command_buffer[env_ids] = sampled_commands

    def _update_command(self):
        """Update and store the current commands."""
        self.current_commands = self.command_buffer.tolist()


@configclass
class DiscreteCommandControllerCfg(CommandTermCfg):
    """Configuration for the discrete command controller."""

    class_type: type = DiscreteCommandController

    available_commands: list[int] = []
    """
    List of available discrete commands, where each element is an integer.
    Example: [10, 20, 30, 40, 50]
    """
