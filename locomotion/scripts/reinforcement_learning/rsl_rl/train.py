# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to train RL agent with RSL-RL."""

"""Launch Isaac Sim Simulator first."""

import argparse
import os
import sys

from isaaclab.app import AppLauncher

ROBOT_LAB_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
if ROBOT_LAB_ROOT not in sys.path:
    sys.path.insert(0, ROBOT_LAB_ROOT)

from custom_config import (
    as_tuple,
    get_config_value,
    get_task_components,
    save_robot_lab_config_snapshot,
    set_active_task_name,
    validate_composed_task,
)

# local imports
import cli_args  # isort: skip

# Read --task first so robot-specific YAML values can be argparse defaults.
task_parser = argparse.ArgumentParser(add_help=False)
task_parser.add_argument("--task", type=str, default=None)
config_task, _ = task_parser.parse_known_args()
try:
    validate_composed_task(config_task.task)
except (FileNotFoundError, TypeError, ValueError) as exc:
    task_parser.error(str(exc))
set_active_task_name(config_task.task)

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--video", action="store_true", default=False, help="Record videos during training.")
parser.add_argument(
    "--video_length",
    type=int,
    default=int(get_config_value("train.video.length", 200)),
    help="Length of the recorded video (in steps).",
)
parser.add_argument(
    "--video_interval",
    type=int,
    default=int(get_config_value("train.video.interval", 2000)),
    help="Interval between video recordings (in steps).",
)
parser.add_argument(
    "--num_envs",
    type=int,
    default=get_config_value("train.num_envs", None),
    help="Number of environments to simulate.",
)
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument(
    "--agent", type=str, default="rsl_rl_cfg_entry_point", help="Name of the RL agent configuration entry point."
)
parser.add_argument("--seed", type=int, default=None, help="Seed used for the environment")
parser.add_argument(
    "--max_iterations",
    type=int,
    default=get_config_value("train.max_iterations", None),
    help="RL Policy training iterations.",
)
parser.add_argument(
    "--freeze_actor_steps",
    type=int,
    default=get_config_value("train.ppo.freeze_actor_steps", None),
    help="Freeze actor for this many PPO iterations after startup. Overrides robot_lab YAML.",
)
parser.add_argument(
    "--distributed", action="store_true", default=False, help="Run training with multiple GPUs or nodes."
)
parser.add_argument(
    "--reset_optimizer_on_resume",
    action="store_true",
    default=bool(get_config_value("train.reset_optimizer_on_resume", False)),
    help="Load resumed policy weights without restoring the optimizer state, if supported by this RSL-RL version.",
)
parser.add_argument("--export_io_descriptors", action="store_true", default=False, help="Export IO descriptors.")
parser.add_argument(
    "--ray-proc-id", "-rid", type=int, default=None, help="Automatically configured by Ray integration, otherwise None."
)
# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()
set_active_task_name(args_cli.task)
if not args_cli.resume and bool(get_config_value("train.resume", False)):
    args_cli.resume = True
if args_cli.load_run is None:
    args_cli.load_run = get_config_value("train.load_run", None)
if args_cli.checkpoint is None:
    args_cli.checkpoint = get_config_value("train.load_checkpoint", None)

# always enable cameras to record video
if args_cli.video:
    args_cli.enable_cameras = True

# clear out sys.argv for Hydra
sys.argv = [sys.argv[0]] + hydra_args

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Check for minimum supported RSL-RL version."""

import importlib.metadata as metadata
import platform

from packaging import version

# check minimum supported rsl-rl version
RSL_RL_VERSION = "3.0.1"
installed_version = metadata.version("rsl-rl-lib")
if version.parse(installed_version) < version.parse(RSL_RL_VERSION):
    if platform.system() == "Windows":
        cmd = [r".\isaaclab.bat", "-p", "-m", "pip", "install", f"rsl-rl-lib=={RSL_RL_VERSION}"]
    else:
        cmd = ["./isaaclab.sh", "-p", "-m", "pip", "install", f"rsl-rl-lib=={RSL_RL_VERSION}"]
    print(
        f"Please install the correct version of RSL-RL.\nExisting version is: '{installed_version}'"
        f" and required version is: '{RSL_RL_VERSION}'.\nTo install the correct version, run:"
        f"\n\n\t{' '.join(cmd)}\n"
    )
    exit(1)

"""Rest everything follows."""

import logging
import time
from datetime import datetime, timedelta

import gymnasium as gym
import torch
from rsl_rl.runners import DistillationRunner, OnPolicyRunner

from isaaclab.envs import (
    DirectMARLEnv,
    DirectMARLEnvCfg,
    DirectRLEnvCfg,
    ManagerBasedRLEnvCfg,
    multi_agent_to_single_agent,
)
from isaaclab.utils.dict import print_dict
from isaaclab.utils.io import dump_yaml

from isaaclab_rl.rsl_rl import RslRlBaseRunnerCfg, RslRlVecEnvWrapper

from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab_tasks.utils.hydra import hydra_task_config

import robot_lab.tasks  # noqa: F401  # isort: skip
from robot_lab.rsl_rl import register_act_actor_critic  # isort: skip

register_act_actor_critic()

# import logger
logger = logging.getLogger(__name__)

# PLACEHOLDER: Extension template (do not remove this comment)

torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True
torch.backends.cudnn.deterministic = False
torch.backends.cudnn.benchmark = False


def _recent_run_name(log_root_path: str, run_name: str | None) -> str:
    """Reuse a run directory from the last five seconds, or create the current one."""
    now = datetime.now()
    suffix = f"_{run_name}" if run_name else ""
    for seconds_ago in range(5):
        candidate = (now - timedelta(seconds=seconds_ago)).strftime("%Y-%m-%d_%H-%M-%S") + suffix
        if os.path.isdir(os.path.join(log_root_path, candidate)):
            return candidate
    return now.strftime("%Y-%m-%d_%H-%M-%S") + suffix


def _ensure_log_dir(log_dir: str):
    for _ in range(50):
        try:
            os.makedirs(log_dir, exist_ok=True)
            return
        except OSError:
            time.sleep(0.1)
    os.makedirs(log_dir, exist_ok=True)


def _install_robot_lab_custom_scalars(runner):
    """Add TensorBoard custom scalar layouts after RSL-RL creates its writer."""
    if getattr(runner, "_robot_lab_custom_scalars_installed", False):
        return
    if not hasattr(runner, "_prepare_logging_writer"):
        return

    original_prepare_logging_writer = runner._prepare_logging_writer

    def wrapped_prepare_logging_writer(*args, **kwargs):
        original_prepare_logging_writer(*args, **kwargs)
        writer = getattr(runner, "writer", None)
        if writer is None or getattr(runner, "_robot_lab_custom_scalars_added", False):
            return
        if not hasattr(writer, "add_custom_scalars"):
            return

        num_levels = int(get_config_value("terrain.curriculum.terrain_levels_histogram_bins", 10))
        terrain_level_tags = [
            f"Curriculum/terrain_levels_his/level_{level}"
            for level in range(num_levels)
        ]
        writer.add_custom_scalars(
            {
                "Curriculum": {
                    "terrain_levels_his": ["Multiline", terrain_level_tags],
                }
            }
        )
        runner._robot_lab_custom_scalars_added = True

    runner._prepare_logging_writer = wrapped_prepare_logging_writer
    runner._robot_lab_custom_scalars_installed = True


def _install_tensorwise_parameter_broadcast(runner):
    """Replace RSL-RL's CUDA state-dict object broadcast with local tensor collectives."""
    if not getattr(runner, "is_distributed", False):
        return

    alg = runner.alg
    modules = [alg.policy]
    rnd = getattr(alg, "rnd", None)
    if rnd is not None:
        modules.append(rnd.predictor)

    tensors = []
    seen = set()
    for module in modules:
        for tensor in (*module.parameters(), *module.buffers()):
            if id(tensor) not in seen:
                tensors.append(tensor)
                seen.add(id(tensor))

    def tensorwise_broadcast_parameters():
        with torch.no_grad():
            for tensor in tensors:
                torch.distributed.broadcast(tensor, src=0)

    alg.broadcast_parameters = tensorwise_broadcast_parameters
    total_mib = sum(tensor.numel() * tensor.element_size() for tensor in tensors) / (1024**2)
    print(
        f"[INFO]: Installed tensor-wise parameter broadcast for rank {runner.gpu_global_rank}: "
        f"{len(tensors)} tensors, {total_mib:.1f} MiB."
    )


def _actor_trainable_parameters(policy):
    modules = []
    for name in ("actor", "actor_obs_normalizer"):
        module = getattr(policy, name, None)
        if module is not None:
            modules.append(module)

    params = []
    seen = set()
    for module in modules:
        for param in module.parameters(recurse=True):
            if id(param) not in seen:
                params.append(param)
                seen.add(id(param))
    for name in ("std", "log_std"):
        param = getattr(policy, name, None)
        if param is not None and id(param) not in seen:
            params.append(param)
            seen.add(id(param))
    return params


def _install_freeze_actor_steps(runner, freeze_actor_steps: int):
    freeze_actor_steps = int(freeze_actor_steps)
    if freeze_actor_steps <= 0 or getattr(runner, "_robot_lab_freeze_actor_installed", False):
        return

    alg = runner.alg
    policy = alg.policy
    freeze_start_iteration = int(runner.current_learning_iteration)
    original_update = alg.update
    original_process_env_step = alg.process_env_step

    def freeze_active():
        return int(runner.current_learning_iteration) - freeze_start_iteration < freeze_actor_steps

    def wrapped_process_env_step(obs, rewards, dones, extras):
        if not freeze_active():
            return original_process_env_step(obs, rewards, dones, extras)

        original_actor_obs_normalization = getattr(policy, "actor_obs_normalization", False)
        policy.actor_obs_normalization = False
        try:
            return original_process_env_step(obs, rewards, dones, extras)
        finally:
            policy.actor_obs_normalization = original_actor_obs_normalization

    def wrapped_update():
        if not freeze_active():
            loss_dict = original_update()
            loss_dict["freeze_actor_active"] = 0.0
            return loss_dict

        params = _actor_trainable_parameters(policy)
        previous_requires_grad = [param.requires_grad for param in params]
        for param in params:
            param.requires_grad_(False)
        try:
            loss_dict = original_update()
        finally:
            for param, requires_grad in zip(params, previous_requires_grad):
                param.requires_grad_(requires_grad)
        loss_dict["freeze_actor_active"] = 1.0
        return loss_dict

    alg.process_env_step = wrapped_process_env_step
    alg.update = wrapped_update
    runner._robot_lab_freeze_actor_installed = True
    print(
        "[INFO] Freezing actor for "
        f"{freeze_actor_steps} PPO iterations starting from iteration {freeze_start_iteration}."
    )


def _natural_key(text: str):
    import re

    return [int(tok) if tok.isdigit() else tok.lower() for tok in re.split(r"(\d+)", text)]


def _linear_modules(module):
    return [(name, child) for name, child in _forward_order_modules(module) if isinstance(child, torch.nn.Linear)]


def _forward_order_modules(module):
    try:
        children = list(module)
    except TypeError:
        children = []
    if children:
        return [(str(index), child) for index, child in enumerate(children)]

    layers = []
    for name, child in module.named_modules():
        if child is module:
            continue
        if any(True for _ in child.children()):
            continue
        layers.append((name, child))
    return sorted(layers, key=lambda item: _natural_key(item[0]))


def _linear_tensors_from_state_dict(state_dict):
    layers = []
    for name, tensor in state_dict.items():
        if not name.endswith("weight") or tensor.ndim != 2:
            continue
        prefix = name[: -len("weight")]
        bias = state_dict.get(prefix + "bias")
        if bias is not None and bias.ndim != 1:
            bias = None
        layers.append((name, tensor, bias))
    return sorted(layers, key=lambda item: _natural_key(item[0]))


def _actor_state_dict_from_checkpoint(obj):
    if not isinstance(obj, dict):
        return None
    for key in ("model_state_dict", "state_dict", "policy_state_dict", "model", "policy"):
        candidate = obj.get(key)
        if isinstance(candidate, dict):
            actor_state = {
                name[len("actor.") :]: tensor
                for name, tensor in candidate.items()
                if isinstance(name, str) and name.startswith("actor.") and torch.is_tensor(tensor)
            }
            if actor_state:
                return actor_state
            if all(isinstance(name, str) and torch.is_tensor(tensor) for name, tensor in candidate.items()):
                return candidate
    actor_state = {
        name[len("actor.") :]: tensor
        for name, tensor in obj.items()
        if isinstance(name, str) and name.startswith("actor.") and torch.is_tensor(tensor)
    }
    return actor_state or None


def _load_source_actor(source_path: str, actor_device: torch.device):
    try:
        source_policy = torch.jit.load(source_path, map_location=actor_device)
        source_policy.eval()
        return source_policy, _linear_tensors_from_state_dict(source_policy.state_dict()), "torchscript"
    except Exception:
        pass

    try:
        checkpoint = torch.load(source_path, map_location="cpu", weights_only=False)
    except TypeError:
        checkpoint = torch.load(source_path, map_location="cpu")
    actor_state = _actor_state_dict_from_checkpoint(checkpoint)
    if actor_state is None:
        raise RuntimeError(f"actor_warmstart could not find actor weights in checkpoint: {source_path}")
    return None, _linear_tensors_from_state_dict(actor_state), "checkpoint"


def _forward_source_layers_like_target(source_layers, target_actor, obs: torch.Tensor) -> torch.Tensor:
    x = obs
    linear_idx = 0
    for _, module in _forward_order_modules(target_actor):
        if isinstance(module, torch.nn.Linear):
            if linear_idx >= len(source_layers):
                raise RuntimeError("actor_warmstart source forward ran out of source linear layers.")
            _, weight, bias = source_layers[linear_idx]
            weight = weight.to(device=x.device, dtype=x.dtype)
            bias = None if bias is None else bias.to(device=x.device, dtype=x.dtype)
            x = torch.nn.functional.linear(x, weight, bias)
            linear_idx += 1
        else:
            x = module(x)
    if linear_idx != len(source_layers):
        raise RuntimeError(
            f"actor_warmstart source forward used {linear_idx} linear layers, expected {len(source_layers)}."
        )
    return x


def _resolve_workspace_path(path: str) -> str:
    path = os.path.expanduser(str(path))
    if os.path.isabs(path):
        return path
    return os.path.abspath(os.path.join(ROBOT_LAB_ROOT, "..", path))


def _install_actor_warmstart(runner):
    if not bool(get_config_value("train.ppo.actor_warmstart.enabled", False)):
        return
    required_policy = get_config_value("train.ppo.actor_warmstart.policy", None)
    active_policy = get_task_components(args_cli.task).get("policy")
    if required_policy and active_policy != str(required_policy):
        print(f"[INFO] Skipping actor warm-start for policy '{active_policy}'; requires '{required_policy}'.")
        return
    if args_cli.resume and not bool(get_config_value("train.ppo.actor_warmstart.on_resume", False)):
        print("[INFO] Skipping actor warm-start on resumed training run.")
        return
    if bool(getattr(runner, "_robot_lab_actor_warmstart_installed", False)):
        return

    policy = runner.alg.policy
    if getattr(policy, "actor_obs_normalization", False):
        raise RuntimeError("actor_warmstart requires policy.actor_obs_normalization=false.")
    target_actor = getattr(policy, "actor", None)
    if target_actor is None:
        raise RuntimeError("actor_warmstart expected runner.alg.policy.actor.")
    actor_param = next(target_actor.parameters(), None)
    if actor_param is None:
        raise RuntimeError("actor_warmstart target actor has no parameters.")
    actor_device = actor_param.device

    source_path_cfg = get_config_value("train.ppo.actor_warmstart.source_policy_path", None)
    if not source_path_cfg:
        raise ValueError("actor_warmstart requires train.ppo.actor_warmstart.source_policy_path.")
    source_path = _resolve_workspace_path(source_path_cfg)
    if not os.path.isfile(source_path):
        raise FileNotFoundError(f"actor_warmstart source policy not found: {source_path}")

    source_policy, source_layers, source_format = _load_source_actor(source_path, actor_device)
    target_was_training = target_actor.training
    target_actor.eval()

    target_layers = _linear_modules(target_actor)
    if len(source_layers) != len(target_layers):
        raise RuntimeError(
            f"actor_warmstart layer count mismatch: source={len(source_layers)} target={len(target_layers)}"
        )
    if not source_layers:
        raise RuntimeError("actor_warmstart found no source linear layers.")

    source_input_dim = int(source_layers[0][1].shape[1])
    target_input_dim = int(target_layers[0][1].weight.shape[1])
    if target_input_dim < source_input_dim:
        raise RuntimeError(
            f"actor_warmstart target input dim {target_input_dim} < source input dim {source_input_dim}."
        )
    action_dim_cfg = get_config_value("train.ppo.actor_warmstart.action_dim", None)
    action_dim = int(action_dim_cfg) if action_dim_cfg is not None else int(target_layers[-1][1].out_features)
    source_output_dim = int(source_layers[-1][1].shape[0])
    if action_dim <= 0 or action_dim > source_input_dim or action_dim > target_input_dim:
        raise RuntimeError(
            "actor_warmstart invalid action_dim: "
            f"action_dim={action_dim}, source_input_dim={source_input_dim}, target_input_dim={target_input_dim}."
        )
    if source_output_dim != action_dim:
        raise RuntimeError(
            f"actor_warmstart action dim mismatch: source actor output={source_output_dim}, action_dim={action_dim}."
        )
    source_proprio_dim = source_input_dim - action_dim
    target_action_start = target_input_dim - action_dim
    if target_action_start < source_proprio_dim:
        raise RuntimeError(
            "actor_warmstart target input layout incompatible: "
            f"source_proprio_dim={source_proprio_dim}, target_action_start={target_action_start}."
        )
    inserted_input_dim = target_action_start - source_proprio_dim

    with torch.no_grad():
        for layer_idx, ((source_name, source_weight, source_bias), (target_name, target_layer)) in enumerate(
            zip(source_layers, target_layers)
        ):
            source_weight = source_weight.to(device=target_layer.weight.device, dtype=target_layer.weight.dtype)
            if layer_idx == 0:
                if target_layer.weight.shape[0] != source_weight.shape[0]:
                    raise RuntimeError(
                        f"actor_warmstart first layer out dim mismatch: {source_name} -> {target_name}"
                    )
                target_layer.weight.zero_()
                target_layer.weight[:, :source_proprio_dim].copy_(source_weight[:, :source_proprio_dim])
                target_layer.weight[:, target_action_start:].copy_(source_weight[:, source_proprio_dim:])
            else:
                if tuple(target_layer.weight.shape) != tuple(source_weight.shape):
                    raise RuntimeError(
                        f"actor_warmstart layer shape mismatch: {source_name}{tuple(source_weight.shape)} "
                        f"-> {target_name}{tuple(target_layer.weight.shape)}"
                    )
                target_layer.weight.copy_(source_weight)
            if source_bias is not None:
                if target_layer.bias is None or tuple(target_layer.bias.shape) != tuple(source_bias.shape):
                    raise RuntimeError(f"actor_warmstart bias mismatch: {source_name} -> {target_name}")
                target_layer.bias.copy_(source_bias.to(device=target_layer.bias.device, dtype=target_layer.bias.dtype))
            elif target_layer.bias is not None:
                raise RuntimeError(f"actor_warmstart source has no bias for target layer: {target_name}")

    if bool(get_config_value("train.ppo.actor_warmstart.verify_equivalence", True)):
        seed = int(get_config_value("train.ppo.actor_warmstart.verify_seed", 1234))
        batch = int(get_config_value("train.ppo.actor_warmstart.verify_batch_size", 32))
        atol = float(get_config_value("train.ppo.actor_warmstart.verify_atol", 1.0e-5))
        generator = torch.Generator(device=actor_device)
        generator.manual_seed(seed)
        base_obs = torch.randn((batch, source_input_dim), generator=generator, device=actor_device)
        full_obs = torch.randn((batch, target_input_dim), generator=generator, device=actor_device)
        full_obs[:, :source_proprio_dim] = base_obs[:, :source_proprio_dim]
        full_obs[:, target_action_start:] = base_obs[:, source_proprio_dim:]
        old_cuda_matmul_tf32 = torch.backends.cuda.matmul.allow_tf32
        old_cudnn_tf32 = torch.backends.cudnn.allow_tf32
        torch.backends.cuda.matmul.allow_tf32 = False
        torch.backends.cudnn.allow_tf32 = False
        try:
            with torch.no_grad():
                if source_policy is not None:
                    source_out = source_policy(base_obs)
                else:
                    source_out = _forward_source_layers_like_target(source_layers, target_actor, base_obs)
                target_out = target_actor(full_obs)
        finally:
            torch.backends.cuda.matmul.allow_tf32 = old_cuda_matmul_tf32
            torch.backends.cudnn.allow_tf32 = old_cudnn_tf32
        max_abs = torch.max(torch.abs(source_out - target_out)).item()
        if max_abs > atol:
            raise RuntimeError(
                f"actor_warmstart equivalence check failed: max_abs={max_abs:.8g}, atol={atol:.8g}."
            )
        print(
            "[INFO] Actor warm-start equivalence verified: "
            f"source_input_dim={source_input_dim}, target_input_dim={target_input_dim}, "
            f"inserted_input_dim={inserted_input_dim}, action_dim={action_dim}, max_abs={max_abs:.3g}."
        )

    runner._robot_lab_actor_warmstart_installed = True
    target_actor.train(target_was_training)
    print(f"[INFO] Warm-started actor from {source_format}: {source_path}")


@hydra_task_config(args_cli.task, args_cli.agent)
def main(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg | DirectMARLEnvCfg, agent_cfg: RslRlBaseRunnerCfg):
    """Train with RSL-RL agent."""
    # override configurations with non-hydra CLI arguments
    agent_cfg = cli_args.update_rsl_rl_cfg(agent_cfg, args_cli)
    env_cfg.scene.num_envs = args_cli.num_envs if args_cli.num_envs is not None else env_cfg.scene.num_envs
    agent_cfg.max_iterations = (
        args_cli.max_iterations if args_cli.max_iterations is not None else agent_cfg.max_iterations
    )

    # set the environment seed
    # note: certain randomizations occur in the environment initialization so we set the seed here
    env_cfg.seed = agent_cfg.seed
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device
    # check for invalid combination of CPU device with distributed training
    if args_cli.distributed and args_cli.device is not None and "cpu" in args_cli.device:
        raise ValueError(
            "Distributed training is not supported when using CPU device. "
            "Please use GPU device (e.g., --device cuda) for distributed training."
        )

    # multi-gpu training configuration
    if args_cli.distributed:
        env_cfg.sim.device = f"cuda:{app_launcher.local_rank}"
        agent_cfg.device = f"cuda:{app_launcher.local_rank}"

        # set seed to have diversity in different threads
        seed = agent_cfg.seed + app_launcher.local_rank
        env_cfg.seed = seed
        agent_cfg.seed = seed

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Logging experiment in directory: {log_root_path}")
    # specify directory for logging runs: {time-stamp}_{run_name}
    log_dir = _recent_run_name(log_root_path, agent_cfg.run_name)
    # The Ray Tune workflow extracts experiment name using the logging line below, hence, do not
    # change it (see PR #2346, comment-2819298849)
    print(f"Exact experiment name requested from command line: {log_dir}")
    log_dir = os.path.join(log_root_path, log_dir)
    _ensure_log_dir(log_dir)
    is_global_rank_zero = int(getattr(app_launcher, "global_rank", os.getenv("RANK", "0"))) == 0
    if is_global_rank_zero:
        config_snapshot_dir = os.path.join(log_dir, "params")
        save_robot_lab_config_snapshot(config_snapshot_dir)
        print(f"[INFO] Saved robot_lab config snapshot to: {config_snapshot_dir}")

    # set the IO descriptors export flag if requested
    if isinstance(env_cfg, ManagerBasedRLEnvCfg):
        env_cfg.export_io_descriptors = args_cli.export_io_descriptors
    else:
        logger.warning(
            "IO descriptors are only supported for manager based RL environments. No IO descriptors will be exported."
        )

    # set the log directory for the environment (works for all environment types)
    env_cfg.log_dir = log_dir

    # Override viewport camera for higher vantage + 2K resolution.
    env_cfg.viewer.eye = as_tuple(
        get_config_value("train.viewer.eye", None), (40.0, 0.0, 40.0)
    )
    env_cfg.viewer.resolution = as_tuple(
        get_config_value("train.viewer.resolution", None), (2560, 1440)
    )

    # create isaac environment
    env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)

    # convert to single-agent instance if required by the RL algorithm
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)

    # save resume path before creating a new log_dir
    if agent_cfg.resume or agent_cfg.algorithm.class_name == "Distillation":
        if agent_cfg.load_checkpoint and os.path.isfile(os.path.expanduser(agent_cfg.load_checkpoint)):
            resume_path = os.path.abspath(os.path.expanduser(agent_cfg.load_checkpoint))
        else:
            resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)

    # wrap for video recording
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "train"),
            "step_trigger": lambda step: step % args_cli.video_interval == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        print("[INFO] Recording videos during training.")
        print_dict(video_kwargs, nesting=4)
        env = gym.wrappers.RecordVideo(env, **video_kwargs)

    start_time = time.time()

    # wrap around environment for rsl-rl
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

    # create runner from rsl-rl
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=log_dir, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")
    _install_robot_lab_custom_scalars(runner)
    # write git state to logs
    runner.add_git_repo_to_log(__file__)
    # load the checkpoint
    if agent_cfg.resume or agent_cfg.algorithm.class_name == "Distillation":
        print(f"[INFO]: Loading model checkpoint from: {resume_path}")
        # load previously trained model
        if args_cli.reset_optimizer_on_resume:
            try:
                runner.load(resume_path, load_optimizer=False, map_location=agent_cfg.device)
                print("[INFO]: Loaded policy weights without optimizer state.")
            except TypeError:
                print("[WARN]: This RSL-RL version does not support load_optimizer=False; loading full checkpoint.")
                runner.load(resume_path, map_location=agent_cfg.device)
        else:
            runner.load(resume_path, map_location=agent_cfg.device)
    _install_actor_warmstart(runner)
    _install_tensorwise_parameter_broadcast(runner)
    _install_freeze_actor_steps(
        runner,
        int(
            args_cli.freeze_actor_steps
            if args_cli.freeze_actor_steps is not None
            else get_config_value("train.ppo.freeze_actor_steps", 0)
        ),
    )

    # dump the configuration into log-directory
    if is_global_rank_zero:
        dump_yaml(os.path.join(log_dir, "params", "env.yaml"), env_cfg)
        dump_yaml(os.path.join(log_dir, "params", "agent.yaml"), agent_cfg)

    # run training
    runner.learn(num_learning_iterations=agent_cfg.max_iterations, init_at_random_ep_len=True)

    print(f"Training time: {round(time.time() - start_time, 2)} seconds")

    # close the simulator
    env.close()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()
