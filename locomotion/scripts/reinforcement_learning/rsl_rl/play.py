# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to play a checkpoint if an RL agent from RSL-RL."""

"""Launch Isaac Sim Simulator first."""

import argparse
import os
import sys

from isaaclab.app import AppLauncher

ROBOT_LAB_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
if ROBOT_LAB_ROOT not in sys.path:
    sys.path.insert(0, ROBOT_LAB_ROOT)

from custom_config import as_tuple, get_config_value, set_active_task_name, validate_composed_task

# local imports
import cli_args  # isort: skip

# Read --task first so task-scoped YAML values can become argparse defaults.
task_parser = argparse.ArgumentParser(add_help=False)
task_parser.add_argument("--task", type=str, default=None)
config_task, _ = task_parser.parse_known_args()
try:
    validate_composed_task(config_task.task)
except (FileNotFoundError, TypeError, ValueError) as exc:
    task_parser.error(str(exc))
set_active_task_name(config_task.task)


def _cfg(path: str, default=None):
    return get_config_value(path, default)


# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument(
    "--video",
    action="store_true",
    default=bool(_cfg("play.video.enabled", False)),
    help="Record videos during training.",
)
parser.add_argument(
    "--video_length",
    type=int,
    default=int(_cfg("play.video.length", 200)),
    help="Length of the recorded video (in steps).",
)
parser.add_argument(
    "--disable_fabric", action="store_true", default=False, help="Disable fabric and use USD I/O operations."
)
parser.add_argument(
    "--num_envs",
    type=int,
    default=_cfg("play.num_envs", None),
    help="Number of environments to simulate.",
)
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument(
    "--agent", type=str, default="rsl_rl_cfg_entry_point", help="Name of the RL agent configuration entry point."
)
parser.add_argument("--seed", type=int, default=None, help="Seed used for the environment")
parser.add_argument(
    "--use_pretrained_checkpoint",
    action="store_true",
    help="Use the pre-trained checkpoint from Nucleus.",
)
parser.add_argument("--real-time", action="store_true", default=False, help="Run in real-time, if possible.")
parser.add_argument("--keyboard", action="store_true", default=False, help="Whether to use keyboard.")
parser.add_argument(
    "--export_only",
    action="store_true",
    default=False,
    help="Only export policy artifacts (policy.pt/policy.onnx) and exit without running simulation loop.",
)
parser.add_argument(
    "--diagnose_stuck",
    action="store_true",
    default=bool(_cfg("play.diagnostics.diagnose_stuck", False)),
    help="Print and save diagnostics for commanded envs whose base velocity stays near zero.",
)
parser.add_argument(
    "--diagnostics_interval",
    type=int,
    default=int(_cfg("play.diagnostics.interval", 250)),
    help="Step interval for stuck diagnostics progress prints. Set <=0 to disable progress prints.",
)
parser.add_argument(
    "--diagnostics_warmup",
    type=int,
    default=int(_cfg("play.diagnostics.warmup_steps", 50)),
    help="Number of initial play steps ignored by stuck diagnostics.",
)
parser.add_argument(
    "--stuck_cmd_threshold",
    type=float,
    default=float(_cfg("play.diagnostics.cmd_threshold", 0.3)),
    help="XY command norm above which an env is considered commanded for diagnostics.",
)
parser.add_argument(
    "--stuck_vel_threshold",
    type=float,
    default=float(_cfg("play.diagnostics.vel_threshold", 0.15)),
    help="XY base speed below which a commanded env is counted as stuck.",
)
parser.add_argument(
    "--play_command_mode",
    type=str,
    default=_cfg("play.ablation.command_mode", "mixed"),
    choices=["mixed", "forward", "reverse", "lateral", "turn"],
    help="Play-only command override for quick A/B tests.",
)
parser.add_argument(
    "--fixed_arm",
    action="store_true",
    default=bool(_cfg("play.ablation.fixed_arm", False)),
    help="Disable Piper arm reset randomization during play.",
)
parser.add_argument(
    "--train_like_terrain",
    action="store_true",
    default=bool(_cfg("play.ablation.train_like_terrain", False)),
    help="Keep the training terrain layout/curriculum instead of the lighter random play terrain.",
)
parser.add_argument(
    "--train_like_env",
    action="store_true",
    default=bool(_cfg("play.ablation.train_like_env", False)),
    help="Keep training-time terrain, observation corruption, and environment randomization during play.",
)
parser.add_argument(
    "--upright_reset",
    action="store_true",
    default=bool(_cfg("play.ablation.upright_reset", False)),
    help="Play-only reset override: keep roll/pitch near upright, lower spawn height, and zero initial velocity.",
)
parser.add_argument(
    "--reset_height_range",
    type=float,
    nargs=2,
    default=as_tuple(_cfg("play.ablation.reset_height_range", None), (0.0, 0.03)),
    metavar=("MIN", "MAX"),
    help="Additional root z reset range used with --upright_reset.",
)
parser.add_argument(
    "--reset_roll_pitch_range",
    type=float,
    default=float(_cfg("play.ablation.reset_roll_pitch_range", 0.05)),
    help="Absolute roll/pitch reset range in radians used with --upright_reset.",
)
# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
# parse the arguments
args_cli, hydra_args = parser.parse_known_args()
set_active_task_name(args_cli.task)
if args_cli.checkpoint is None:
    args_cli.checkpoint = get_config_value("play.checkpoint", None)
# always enable cameras to record video
if args_cli.video:
    args_cli.enable_cameras = True

# clear out sys.argv for Hydra
sys.argv = [sys.argv[0]] + hydra_args

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import time

import gymnasium as gym
import torch
from rsl_rl.runners import DistillationRunner, OnPolicyRunner

from isaaclab.devices import Se2Keyboard, Se2KeyboardCfg
from isaaclab.envs import (
    DirectMARLEnv,
    DirectMARLEnvCfg,
    DirectRLEnvCfg,
    ManagerBasedRLEnvCfg,
    multi_agent_to_single_agent,
)
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.utils.assets import retrieve_file_path
from isaaclab.utils.dict import print_dict

from isaaclab_rl.rsl_rl import RslRlBaseRunnerCfg, RslRlVecEnvWrapper, export_policy_as_jit, export_policy_as_onnx
from isaaclab_rl.utils.pretrained_checkpoint import get_published_pretrained_checkpoint

from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab_tasks.utils.hydra import hydra_task_config

import robot_lab.tasks  # noqa: F401  # isort: skip
from robot_lab.rsl_rl import register_act_actor_critic  # isort: skip

register_act_actor_critic()

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from rl_utils import camera_follow

# PLACEHOLDER: Extension template (do not remove this comment)


def _disable_mixed_mode_masks(command_cfg):
    """Disable mixed-mode post masks when forcing a play command mode."""
    if hasattr(command_cfg, "forward_only_prob"):
        command_cfg.forward_only_prob = 0.0
    if hasattr(command_cfg, "lateral_only_prob"):
        command_cfg.lateral_only_prob = 0.0


def _apply_play_command_mode(env_cfg, mode: str):
    """Override command sampling for quick play-time policy probes."""
    if mode == "mixed":
        return

    command_cfg = env_cfg.commands.base_velocity
    _disable_mixed_mode_masks(command_cfg)

    mode_cfg = get_config_value(f"play.command_modes.{mode}", {})
    if not mode_cfg:
        raise ValueError(f"Unsupported play command mode: {mode}")

    command_cfg.heading_command = bool(mode_cfg.get("heading_command", False))
    command_cfg.rel_heading_envs = float(mode_cfg.get("rel_heading_envs", 0.0))
    command_cfg.ranges.heading = as_tuple(mode_cfg.get("heading"), (0.0, 0.0))
    command_cfg.ranges.lin_vel_x = as_tuple(mode_cfg.get("lin_vel_x"), command_cfg.ranges.lin_vel_x)
    command_cfg.ranges.lin_vel_y = as_tuple(mode_cfg.get("lin_vel_y"), command_cfg.ranges.lin_vel_y)
    command_cfg.ranges.ang_vel_z = as_tuple(mode_cfg.get("ang_vel_z"), command_cfg.ranges.ang_vel_z)

    print(f"[INFO]: Overriding play command mode to: {mode}")


def _apply_upright_reset(env_cfg, reset_height_range: tuple[float, float], reset_roll_pitch_range: float):
    """Keep play resets close to a normal standing spawn for init-fall diagnostics."""
    reset_event = getattr(env_cfg.events, "randomize_reset_base", None)
    if reset_event is None:
        print("[WARN]: Cannot apply upright reset because randomize_reset_base is disabled.")
        return

    pose_range = dict(reset_event.params.get("pose_range", {}))
    velocity_range = dict(reset_event.params.get("velocity_range", {}))
    roll_pitch = abs(reset_roll_pitch_range)

    pose_range["z"] = (float(reset_height_range[0]), float(reset_height_range[1]))
    pose_range["roll"] = (-roll_pitch, roll_pitch)
    pose_range["pitch"] = (-roll_pitch, roll_pitch)
    # Keep yaw random so heading robustness is still tested.
    pose_range.setdefault("yaw", (-3.14, 3.14))

    for key in ["x", "y", "z", "roll", "pitch", "yaw"]:
        velocity_range[key] = (0.0, 0.0)

    reset_event.params["pose_range"] = pose_range
    reset_event.params["velocity_range"] = velocity_range
    print(
        "[INFO]: Applied upright play reset "
        f"(z={pose_range['z']}, roll={pose_range['roll']}, pitch={pose_range['pitch']}, zero velocity)."
    )


class StuckDiagnostics:
    """Collect play-time stats for commanded envs that do not build base speed."""

    def __init__(
        self,
        env,
        log_dir: str,
        cmd_threshold: float,
        vel_threshold: float,
        warmup_steps: int,
        report_interval: int,
    ):
        self.env = env
        self.log_dir = log_dir
        self.cmd_threshold = cmd_threshold
        self.vel_threshold = vel_threshold
        self.axis_threshold = min(0.2, cmd_threshold)
        self.warmup_steps = warmup_steps
        self.report_interval = report_interval

        base_env = env.unwrapped
        self.num_envs = base_env.num_envs
        self.device = base_env.device
        self.env_commanded = torch.zeros(self.num_envs, device=self.device)
        self.env_stuck = torch.zeros(self.num_envs, device=self.device)
        self.sample_steps = 0

        self.bins = {
            "all_commanded": self._empty_bin(),
            "forward_straight": self._empty_bin(),
            "reverse_straight": self._empty_bin(),
            "pure_lateral": self._empty_bin(),
            "forward_omni": self._empty_bin(),
            "reverse_omni": self._empty_bin(),
            "other_commanded": self._empty_bin(),
            "near_zero": self._empty_bin(),
        }
        self.policy_wheel_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.policy_wheel_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.joint_wheel_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.joint_wheel_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.base_height_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.base_height_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.upness_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.upness_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.wheel_contact_count_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.wheel_contact_count_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.wheel_contact_force_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.wheel_contact_force_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.wheel_action_saturation_sum = {"commanded": 0.0, "stuck": 0.0, "moving": 0.0}
        self.wheel_action_saturation_count = {"commanded": 0, "stuck": 0, "moving": 0}
        self.arm_joint_ids = None
        self.wheel_joint_ids = None
        self.foot_body_ids = None

    @staticmethod
    def _empty_bin():
        return {"samples": 0, "stuck": 0, "cmd_sum": 0.0, "speed_sum": 0.0}

    def _resolve_joint_ids(self, asset):
        if self.arm_joint_ids is None:
            try:
                arm_joint_ids = asset.find_joints("arm_joint.*")[0]
                self.arm_joint_ids = arm_joint_ids.tolist() if hasattr(arm_joint_ids, "tolist") else list(arm_joint_ids)
            except Exception:
                self.arm_joint_ids = []
        if self.wheel_joint_ids is None:
            try:
                wheel_joint_ids = asset.find_joints(".*_foot_joint")[0]
                self.wheel_joint_ids = (
                    wheel_joint_ids.tolist() if hasattr(wheel_joint_ids, "tolist") else list(wheel_joint_ids)
                )
            except Exception:
                self.wheel_joint_ids = []
        if self.foot_body_ids is None:
            try:
                contact_sensor = self.env.unwrapped.scene.sensors["contact_forces"]
                foot_body_ids = contact_sensor.find_bodies(".*_foot")[0]
                self.foot_body_ids = foot_body_ids.tolist() if hasattr(foot_body_ids, "tolist") else list(foot_body_ids)
            except Exception:
                self.foot_body_ids = []

    def _add_bin(
        self,
        name: str,
        mask: torch.Tensor,
        stuck: torch.Tensor,
        cmd_xy_norm: torch.Tensor,
        speed_xy: torch.Tensor,
    ):
        count = int(mask.sum().item())
        if count == 0:
            return
        data = self.bins[name]
        data["samples"] += count
        data["stuck"] += int((mask & stuck).sum().item())
        data["cmd_sum"] += float(cmd_xy_norm[mask].sum().item())
        data["speed_sum"] += float(speed_xy[mask].sum().item())

    def _add_scalar_group(self, group: str, values: torch.Tensor, mask: torch.Tensor, sums: dict, counts: dict):
        count = int(mask.sum().item())
        if count == 0:
            return
        sums[group] += float(values[mask].sum().item())
        counts[group] += count

    def update(self, step: int, actions: torch.Tensor):
        if step < self.warmup_steps:
            return

        base_env = self.env.unwrapped
        asset = base_env.scene["robot"]
        self._resolve_joint_ids(asset)

        command = base_env.command_manager.get_command("base_velocity")
        cmd_xy_norm = torch.linalg.norm(command[:, :2], dim=1)
        speed_xy = torch.linalg.norm(asset.data.root_lin_vel_b[:, :2], dim=1)
        commanded = cmd_xy_norm > self.cmd_threshold
        stuck = commanded & (speed_xy < self.vel_threshold)
        moving = commanded & ~stuck

        self.sample_steps += 1
        self.env_commanded += commanded.float()
        self.env_stuck += stuck.float()

        cmd_x = command[:, 0]
        cmd_y_abs = torch.abs(command[:, 1])
        cmd_x_abs = torch.abs(cmd_x)
        near_zero = ~commanded
        forward_straight = commanded & (cmd_x > self.axis_threshold) & (cmd_y_abs <= self.axis_threshold)
        reverse_straight = commanded & (cmd_x < -self.axis_threshold) & (cmd_y_abs <= self.axis_threshold)
        pure_lateral = commanded & (cmd_x_abs <= self.axis_threshold) & (cmd_y_abs > self.axis_threshold)
        forward_omni = commanded & (cmd_x > self.axis_threshold) & (cmd_y_abs > self.axis_threshold)
        reverse_omni = commanded & (cmd_x < -self.axis_threshold) & (cmd_y_abs > self.axis_threshold)
        known = forward_straight | reverse_straight | pure_lateral | forward_omni | reverse_omni
        other_commanded = commanded & ~known

        self._add_bin("all_commanded", commanded, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("forward_straight", forward_straight, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("reverse_straight", reverse_straight, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("pure_lateral", pure_lateral, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("forward_omni", forward_omni, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("reverse_omni", reverse_omni, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("other_commanded", other_commanded, stuck, cmd_xy_norm, speed_xy)
        self._add_bin("near_zero", near_zero, stuck, cmd_xy_norm, speed_xy)

        if actions.shape[1] >= 16:
            abs_wheel_actions = torch.abs(actions[:, 12:16])
            policy_wheel = torch.mean(abs_wheel_actions, dim=1)
            policy_wheel_saturated = (torch.max(abs_wheel_actions, dim=1)[0] > 99.0).float()
            self._add_scalar_group("commanded", policy_wheel, commanded, self.policy_wheel_sum, self.policy_wheel_count)
            self._add_scalar_group("stuck", policy_wheel, stuck, self.policy_wheel_sum, self.policy_wheel_count)
            self._add_scalar_group("moving", policy_wheel, moving, self.policy_wheel_sum, self.policy_wheel_count)
            self._add_scalar_group(
                "commanded",
                policy_wheel_saturated,
                commanded,
                self.wheel_action_saturation_sum,
                self.wheel_action_saturation_count,
            )
            self._add_scalar_group(
                "stuck", policy_wheel_saturated, stuck, self.wheel_action_saturation_sum, self.wheel_action_saturation_count
            )
            self._add_scalar_group(
                "moving",
                policy_wheel_saturated,
                moving,
                self.wheel_action_saturation_sum,
                self.wheel_action_saturation_count,
            )

        if len(self.wheel_joint_ids) > 0:
            wheel_joint_vel = torch.mean(torch.abs(asset.data.joint_vel[:, self.wheel_joint_ids]), dim=1)
            self._add_scalar_group("commanded", wheel_joint_vel, commanded, self.joint_wheel_sum, self.joint_wheel_count)
            self._add_scalar_group("stuck", wheel_joint_vel, stuck, self.joint_wheel_sum, self.joint_wheel_count)
            self._add_scalar_group("moving", wheel_joint_vel, moving, self.joint_wheel_sum, self.joint_wheel_count)

        base_height = asset.data.root_pos_w[:, 2]
        upness = -asset.data.projected_gravity_b[:, 2]
        self._add_scalar_group("commanded", base_height, commanded, self.base_height_sum, self.base_height_count)
        self._add_scalar_group("stuck", base_height, stuck, self.base_height_sum, self.base_height_count)
        self._add_scalar_group("moving", base_height, moving, self.base_height_sum, self.base_height_count)
        self._add_scalar_group("commanded", upness, commanded, self.upness_sum, self.upness_count)
        self._add_scalar_group("stuck", upness, stuck, self.upness_sum, self.upness_count)
        self._add_scalar_group("moving", upness, moving, self.upness_sum, self.upness_count)

        if len(self.foot_body_ids) > 0:
            contact_sensor = base_env.scene.sensors["contact_forces"]
            wheel_contacts = (
                contact_sensor.data.net_forces_w_history[:, :, self.foot_body_ids, :].norm(dim=-1).max(dim=1)[0] > 1.0
            )
            wheel_contact_count = torch.sum(wheel_contacts.float(), dim=1)
            wheel_contact_force = torch.sum(
                torch.abs(contact_sensor.data.net_forces_w[:, self.foot_body_ids, 2]), dim=1
            )
            self._add_scalar_group(
                "commanded", wheel_contact_count, commanded, self.wheel_contact_count_sum, self.wheel_contact_count_count
            )
            self._add_scalar_group("stuck", wheel_contact_count, stuck, self.wheel_contact_count_sum, self.wheel_contact_count_count)
            self._add_scalar_group(
                "moving", wheel_contact_count, moving, self.wheel_contact_count_sum, self.wheel_contact_count_count
            )
            self._add_scalar_group(
                "commanded", wheel_contact_force, commanded, self.wheel_contact_force_sum, self.wheel_contact_force_count
            )
            self._add_scalar_group("stuck", wheel_contact_force, stuck, self.wheel_contact_force_sum, self.wheel_contact_force_count)
            self._add_scalar_group(
                "moving", wheel_contact_force, moving, self.wheel_contact_force_sum, self.wheel_contact_force_count
            )

        if self.report_interval > 0 and self.sample_steps % self.report_interval == 0:
            self._print_progress(step)

    def _bin_line(self, name: str) -> str:
        data = self.bins[name]
        samples = data["samples"]
        if samples == 0:
            return f"{name:>17}: no samples"
        stuck_rate = 100.0 * data["stuck"] / samples
        avg_cmd = data["cmd_sum"] / samples
        avg_speed = data["speed_sum"] / samples
        return (
            f"{name:>17}: samples={samples:8d}, stuck={stuck_rate:6.2f}%, "
            f"avg_cmd={avg_cmd:5.2f}, avg_speed={avg_speed:5.2f}"
        )

    def _print_progress(self, step: int):
        all_data = self.bins["all_commanded"]
        if all_data["samples"] == 0:
            print(f"[DIAG step {step}] no commanded samples yet")
            return
        stuck_rate = 100.0 * all_data["stuck"] / all_data["samples"]
        print(
            f"[DIAG step {step}] commanded stuck={stuck_rate:.2f}% "
            f"(cmd>{self.cmd_threshold:.2f}, speed<{self.vel_threshold:.2f})"
        )

    def _append_grouped_env_rates(self, lines: list[str], title: str, values: torch.Tensor):
        if values is None or values.numel() != self.num_envs:
            return
        values_cpu = values.detach().cpu().reshape(-1)
        commanded_cpu = self.env_commanded.detach().cpu()
        stuck_cpu = self.env_stuck.detach().cpu()
        lines.append("")
        lines.append(title)
        for value in torch.unique(values_cpu).tolist():
            mask = values_cpu == value
            command_samples = float(commanded_cpu[mask].sum().item())
            if command_samples <= 0:
                continue
            stuck_samples = float(stuck_cpu[mask].sum().item())
            env_count = int(mask.sum().item())
            lines.append(
                f"  {int(value):>3}: envs={env_count:4d}, stuck={100.0 * stuck_samples / command_samples:6.2f}%"
            )

    def _append_arm_buckets(self, lines: list[str]):
        base_env = self.env.unwrapped
        asset = base_env.scene["robot"]
        self._resolve_joint_ids(asset)
        if len(self.arm_joint_ids) == 0:
            return

        arm_delta = asset.data.joint_pos[:, self.arm_joint_ids] - asset.data.default_joint_pos[:, self.arm_joint_ids]
        arm_mag = torch.linalg.norm(arm_delta, dim=1).detach().cpu()
        commanded_cpu = self.env_commanded.detach().cpu()
        stuck_cpu = self.env_stuck.detach().cpu()
        if int((commanded_cpu > 0).sum().item()) == 0:
            return

        q1 = torch.quantile(arm_mag, 0.33)
        q2 = torch.quantile(arm_mag, 0.66)
        buckets = [
            ("low", arm_mag <= q1),
            ("mid", (arm_mag > q1) & (arm_mag <= q2)),
            ("high", arm_mag > q2),
        ]
        lines.append("")
        lines.append("Arm randomization buckets by ||q_arm - q_default||")
        for name, mask in buckets:
            command_samples = float(commanded_cpu[mask].sum().item())
            if command_samples <= 0:
                continue
            stuck_samples = float(stuck_cpu[mask].sum().item())
            lines.append(
                f"  {name:>4}: envs={int(mask.sum().item()):4d}, "
                f"arm_norm_mean={float(arm_mag[mask].mean().item()):5.2f}, "
                f"stuck={100.0 * stuck_samples / command_samples:6.2f}%"
            )

    def _append_action_lines(self, lines: list[str], title: str, sums: dict, counts: dict):
        lines.append("")
        lines.append(title)
        for group in ["commanded", "stuck", "moving"]:
            if counts[group] == 0:
                lines.append(f"  {group:>9}: no samples")
            else:
                lines.append(f"  {group:>9}: {sums[group] / counts[group]:7.3f}")

    def _append_persistent_stuck_lines(self, lines: list[str]):
        commanded = self.env_commanded.detach().cpu()
        stuck = self.env_stuck.detach().cpu()
        valid = commanded > 0
        if int(valid.sum().item()) == 0:
            return
        stuck_rate = stuck[valid] / commanded[valid]
        lines.append("")
        lines.append("Per-env commanded stuck-rate distribution")
        for q in [0.5, 0.75, 0.9, 0.95, 0.99]:
            lines.append(f"  p{int(q * 100):02d}: {100.0 * float(torch.quantile(stuck_rate, q).item()):6.2f}%")
        for threshold in [0.25, 0.5, 0.8]:
            count = int((stuck_rate > threshold).sum().item())
            lines.append(f"  envs stuck > {int(threshold * 100):2d}% of commanded samples: {count:4d}/{int(valid.sum().item())}")

    def finalize(self):
        lines = []
        lines.append("Stuck diagnostics")
        lines.append(
            f"cmd_threshold={self.cmd_threshold:.3f}, vel_threshold={self.vel_threshold:.3f}, "
            f"warmup_steps={self.warmup_steps}, sampled_steps={self.sample_steps}"
        )
        lines.append("")
        lines.append("Command bins")
        for name in [
            "all_commanded",
            "forward_straight",
            "reverse_straight",
            "pure_lateral",
            "forward_omni",
            "reverse_omni",
            "other_commanded",
            "near_zero",
        ]:
            lines.append(self._bin_line(name))

        self._append_action_lines(lines, "Mean abs raw policy wheel action", self.policy_wheel_sum, self.policy_wheel_count)
        self._append_action_lines(
            lines, "Fraction of samples with raw wheel action > 99", self.wheel_action_saturation_sum, self.wheel_action_saturation_count
        )
        self._append_action_lines(lines, "Mean abs simulated wheel joint velocity", self.joint_wheel_sum, self.joint_wheel_count)
        self._append_action_lines(lines, "Mean base height", self.base_height_sum, self.base_height_count)
        self._append_action_lines(lines, "Mean upness (-projected_gravity_z)", self.upness_sum, self.upness_count)
        self._append_action_lines(
            lines, "Mean wheel contact count", self.wheel_contact_count_sum, self.wheel_contact_count_count
        )
        self._append_action_lines(
            lines, "Mean total wheel vertical contact force", self.wheel_contact_force_sum, self.wheel_contact_force_count
        )
        self._append_persistent_stuck_lines(lines)

        base_env = self.env.unwrapped
        terrain = getattr(base_env.scene, "terrain", None)
        if terrain is not None:
            terrain_levels = getattr(terrain, "terrain_levels", None)
            terrain_types = getattr(terrain, "terrain_types", None)
            if terrain_levels is not None:
                self._append_grouped_env_rates(lines, "Terrain levels", terrain_levels)
            if terrain_types is not None:
                self._append_grouped_env_rates(lines, "Terrain type columns", terrain_types)

        self._append_arm_buckets(lines)

        text = "\n".join(lines)
        print("\n" + text)
        output_dir = os.path.join(self.log_dir, "videos", "play")
        os.makedirs(output_dir, exist_ok=True)
        output_path = os.path.join(output_dir, "stuck_diagnostics.txt")
        with open(output_path, "w", encoding="utf-8") as f:
            f.write(text + "\n")
        print(f"[DIAG] Saved stuck diagnostics to: {output_path}")


@hydra_task_config(args_cli.task, args_cli.agent)
def main(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg | DirectMARLEnvCfg, agent_cfg: RslRlBaseRunnerCfg):
    """Play with RSL-RL agent."""
    # grab task name for checkpoint path
    task_name = args_cli.task.split(":")[-1]

    # override configurations with non-hydra CLI arguments
    agent_cfg: RslRlBaseRunnerCfg = cli_args.update_rsl_rl_cfg(agent_cfg, args_cli)
    env_cfg.scene.num_envs = args_cli.num_envs if args_cli.num_envs is not None else 64

    # set the environment seed
    # note: certain randomizations occur in the environment initialization so we set the seed here
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device

    if args_cli.train_like_env:
        print("[INFO]: Keeping train-like environment settings for play.")
    elif args_cli.train_like_terrain:
        print("[INFO]: Keeping train-like terrain settings for play.")
    else:
        lightweight_terrain = get_config_value("play.lightweight_terrain", {})
        # spawn the robot randomly in the grid (instead of their terrain levels)
        env_cfg.scene.terrain.max_init_terrain_level = lightweight_terrain.get("max_init_terrain_level", None)
        # reduce the number of terrains to save memory
        if env_cfg.scene.terrain.terrain_generator is not None:
            env_cfg.scene.terrain.terrain_generator.num_rows = int(lightweight_terrain.get("num_rows", 5))
            env_cfg.scene.terrain.terrain_generator.num_cols = int(lightweight_terrain.get("num_cols", 5))
            env_cfg.scene.terrain.terrain_generator.curriculum = bool(lightweight_terrain.get("curriculum", False))

    if not args_cli.train_like_env:
        # disable randomization for ordinary play
        env_cfg.observations.policy.enable_corruption = False
        # remove random pushing
        env_cfg.events.randomize_apply_external_force_torque = None
        env_cfg.events.push_robot = None
        env_cfg.curriculum.command_levels_lin_vel = None
        env_cfg.curriculum.command_levels_ang_vel = None
    if args_cli.fixed_arm and hasattr(env_cfg.events, "reset_arm_joints"):
        env_cfg.events.reset_arm_joints = None
        print("[INFO]: Disabled arm reset randomization for play.")
    if args_cli.upright_reset:
        _apply_upright_reset(env_cfg, tuple(args_cli.reset_height_range), args_cli.reset_roll_pitch_range)
    _apply_play_command_mode(env_cfg, args_cli.play_command_mode)

    # Override default viewport camera: higher vantage point + 1080p resolution.
    env_cfg.viewer.eye = as_tuple(get_config_value("play.viewer.eye", None), (40.0, 40.0, 40.0))
    env_cfg.viewer.lookat = as_tuple(get_config_value("play.viewer.lookat", None), env_cfg.viewer.lookat)
    env_cfg.viewer.resolution = as_tuple(get_config_value("play.viewer.resolution", None), (2560, 1440))

    if args_cli.keyboard:
        env_cfg.scene.num_envs = 1
        env_cfg.terminations.time_out = None
        env_cfg.commands.base_velocity.debug_vis = False
        config = Se2KeyboardCfg(
            v_x_sensitivity=env_cfg.commands.base_velocity.ranges.lin_vel_x[1],
            v_y_sensitivity=env_cfg.commands.base_velocity.ranges.lin_vel_y[1],
            omega_z_sensitivity=env_cfg.commands.base_velocity.ranges.ang_vel_z[1],
        )
        controller = Se2Keyboard(config)
        env_cfg.observations.policy.velocity_commands = ObsTerm(
            func=lambda env: torch.tensor(controller.advance(), dtype=torch.float32).unsqueeze(0).to(env.device),
        )

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    if args_cli.use_pretrained_checkpoint:
        resume_path = get_published_pretrained_checkpoint("rsl_rl", task_name)
        if not resume_path:
            print("[INFO] Unfortunately a pre-trained checkpoint is currently unavailable for this task.")
            return
    elif args_cli.checkpoint:
        resume_path = retrieve_file_path(args_cli.checkpoint)
    else:
        resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)

    log_dir = os.path.dirname(resume_path)

    # set the log directory for the environment (works for all environment types)
    env_cfg.log_dir = log_dir

    # create isaac environment
    env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)

    # convert to single-agent instance if required by the RL algorithm
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)

    # wrap for video recording
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "play"),
            "step_trigger": lambda step: step == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        print("[INFO] Recording videos during training.")
        print_dict(video_kwargs, nesting=4)
        env = gym.wrappers.RecordVideo(env, **video_kwargs)

    # wrap around environment for rsl-rl
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    diagnostics = None
    if args_cli.diagnose_stuck:
        diagnostics = StuckDiagnostics(
            env=env,
            log_dir=log_dir,
            cmd_threshold=args_cli.stuck_cmd_threshold,
            vel_threshold=args_cli.stuck_vel_threshold,
            warmup_steps=args_cli.diagnostics_warmup,
            report_interval=args_cli.diagnostics_interval,
        )

    print(f"[INFO]: Loading model checkpoint from: {resume_path}")
    # load previously trained model
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")
    runner.load(resume_path)

    # obtain the trained policy for inference
    policy = runner.get_inference_policy(device=env.unwrapped.device)

    # extract the neural network module
    # we do this in a try-except to maintain backwards compatibility.
    try:
        # version 2.3 onwards
        policy_nn = runner.alg.policy
    except AttributeError:
        # version 2.2 and below
        policy_nn = runner.alg.actor_critic

    # extract the normalizer
    if hasattr(policy_nn, "actor_obs_normalizer"):
        normalizer = policy_nn.actor_obs_normalizer
    elif hasattr(policy_nn, "student_obs_normalizer"):
        normalizer = policy_nn.student_obs_normalizer
    else:
        normalizer = None

    # export policy to onnx/jit
    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy_as_jit(policy_nn, normalizer=normalizer, path=export_model_dir, filename="policy.pt")
    try:
        export_policy_as_onnx(policy_nn, normalizer=normalizer, path=export_model_dir, filename="policy.onnx")
    except Exception as exc:
        print(f"[WARN]: ONNX export failed, continuing with JIT/checkpoint policy. Error: {exc}")

    if args_cli.export_only:
        print(f"[INFO]: Export finished. Files are in: {export_model_dir}")
        env.close()
        return

    dt = env.unwrapped.step_dt

    # reset environment
    obs = env.get_observations()
    timestep = 0
    play_step = 0
    # simulate environment
    while simulation_app.is_running():
        start_time = time.time()
        # run everything in inference mode
        with torch.inference_mode():
            # agent stepping
            actions = policy(obs)
            # env stepping
            obs, _, dones, _ = env.step(actions)
            # reset recurrent states for episodes that have terminated
            policy_nn.reset(dones)
            play_step += 1
            if diagnostics is not None:
                diagnostics.update(play_step, actions)
        if args_cli.video:
            timestep += 1
            # Exit the play loop after recording one video
            if timestep == args_cli.video_length:
                break

        if args_cli.keyboard:
            camera_follow(env)

        # time delay for real-time evaluation
        sleep_time = dt - (time.time() - start_time)
        if args_cli.real_time and sleep_time > 0:
            time.sleep(sleep_time)

    if diagnostics is not None:
        diagnostics.finalize()

    # close the simulator
    env.close()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()
