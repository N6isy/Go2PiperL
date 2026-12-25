# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Verify actor warm-start layouts without running PPO learning.

Run from ``robot_lab`` in the Isaac/RSL-RL Python environment with the same
five-section config used by the matching train launcher.
"""

from __future__ import annotations

import argparse
import inspect
import os
import re
import sys

from isaaclab.app import AppLauncher

ROBOT_LAB_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
if ROBOT_LAB_ROOT not in sys.path:
    sys.path.insert(0, ROBOT_LAB_ROOT)

from custom_config import get_config_value  # noqa: E402

import cli_args  # isort: skip  # noqa: E402

task_parser = argparse.ArgumentParser(add_help=False)
task_parser.add_argument("--task", type=str, default=None)
config_task, _ = task_parser.parse_known_args()

parser = argparse.ArgumentParser(description="Verify RobotLab actor warm-start equivalence.")
parser.add_argument("--task", type=str, required=True)
parser.add_argument("--agent", type=str, default="rsl_rl_cfg_entry_point")
parser.add_argument("--num_envs", type=int, default=4)
parser.add_argument(
    "--source_policy_path",
    type=str,
    default=get_config_value("train.ppo.actor_warmstart.source_policy_path", None),
)
parser.add_argument("--layout", choices=("auto", "insert_before_action", "append"), default="auto")
parser.add_argument("--action_dim", type=int, default=get_config_value("train.ppo.actor_warmstart.action_dim", None))
parser.add_argument("--batch", type=int, default=32)
parser.add_argument("--seed", type=int, default=1234)
parser.add_argument("--atol", type=float, default=1.0e-5)
cli_args.add_rsl_rl_args(parser)
AppLauncher.add_app_launcher_args(parser)
args_cli, hydra_args = parser.parse_known_args()

sys.argv = [sys.argv[0]] + hydra_args
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab.envs import DirectMARLEnv, ManagerBasedRLEnvCfg, multi_agent_to_single_agent  # noqa: E402
from isaaclab_rl.rsl_rl import RslRlBaseRunnerCfg, RslRlVecEnvWrapper  # noqa: E402
from isaaclab_tasks.utils.hydra import hydra_task_config  # noqa: E402

import robot_lab.tasks  # noqa: F401,E402
from robot_lab.rsl_rl import register_act_actor_critic  # noqa: E402

register_act_actor_critic()


def _natural_key(name: str) -> list[object]:
    return [int(text) if text.isdigit() else text for text in re.split(r"(\d+)", name)]


def _linear_modules(module: torch.nn.Module) -> list[tuple[str, torch.nn.Linear]]:
    return [(name, child) for name, child in _forward_order_modules(module) if isinstance(child, torch.nn.Linear)]


def _forward_order_modules(module: torch.nn.Module) -> list[tuple[str, torch.nn.Module]]:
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


def _linear_tensors_from_state_dict(state_dict: dict[str, torch.Tensor]):
    layers = []
    for name, tensor in state_dict.items():
        if not isinstance(name, str) or not name.endswith("weight") or not torch.is_tensor(tensor) or tensor.ndim != 2:
            continue
        prefix = name[: -len("weight")]
        bias = state_dict.get(prefix + "bias")
        if bias is not None and (not torch.is_tensor(bias) or bias.ndim != 1):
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


def _resolve_workspace_path(path: str) -> str:
    path = os.path.expanduser(str(path))
    if os.path.isabs(path):
        return path
    return os.path.abspath(os.path.join(ROBOT_LAB_ROOT, "..", path))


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
        raise RuntimeError(f"Could not find actor weights in checkpoint: {source_path}")
    return None, _linear_tensors_from_state_dict(actor_state), "checkpoint"


def _forward_source_layers_like_target(source_layers, target_actor, obs: torch.Tensor) -> torch.Tensor:
    x = obs
    linear_idx = 0
    for _, module in _forward_order_modules(target_actor):
        if isinstance(module, torch.nn.Linear):
            if linear_idx >= len(source_layers):
                raise RuntimeError("source forward ran out of source linear layers.")
            _, weight, bias = source_layers[linear_idx]
            x = torch.nn.functional.linear(
                x,
                weight.to(device=x.device, dtype=x.dtype),
                None if bias is None else bias.to(device=x.device, dtype=x.dtype),
            )
            linear_idx += 1
        else:
            x = module(x)
    if linear_idx != len(source_layers):
        raise RuntimeError(f"source forward used {linear_idx} linear layers, expected {len(source_layers)}.")
    return x


def _forward_actual_modules(module: torch.nn.Module, obs: torch.Tensor) -> torch.Tensor:
    x = obs
    for _, child in _forward_order_modules(module):
        x = child(x)
    return x


def _copy_layout(
    source_layers,
    target_layers,
    layout: str,
    action_dim: int,
) -> tuple[int, int, int]:
    source_input_dim = int(source_layers[0][1].shape[1])
    target_input_dim = int(target_layers[0][1].weight.shape[1])
    source_proprio_dim = source_input_dim - action_dim
    target_action_start = target_input_dim - action_dim
    inserted_input_dim = target_input_dim - source_input_dim

    with torch.no_grad():
        for layer_idx, ((source_name, source_weight, source_bias), (target_name, target_layer)) in enumerate(
            zip(source_layers, target_layers)
        ):
            source_weight = source_weight.to(device=target_layer.weight.device, dtype=target_layer.weight.dtype)
            if layer_idx == 0:
                if target_layer.weight.shape[0] != source_weight.shape[0]:
                    raise RuntimeError(f"first layer out dim mismatch: {source_name} -> {target_name}")
                target_layer.weight.zero_()
                if layout == "append":
                    target_layer.weight[:, :source_input_dim].copy_(source_weight)
                elif layout == "insert_before_action":
                    if target_action_start < source_proprio_dim:
                        raise RuntimeError(
                            f"target_action_start={target_action_start} < source_proprio_dim={source_proprio_dim}"
                        )
                    target_layer.weight[:, :source_proprio_dim].copy_(source_weight[:, :source_proprio_dim])
                    target_layer.weight[:, target_action_start:].copy_(source_weight[:, source_proprio_dim:])
                else:
                    raise ValueError(layout)
            else:
                if tuple(target_layer.weight.shape) != tuple(source_weight.shape):
                    raise RuntimeError(
                        f"layer shape mismatch: {source_name}{tuple(source_weight.shape)} "
                        f"-> {target_name}{tuple(target_layer.weight.shape)}"
                    )
                target_layer.weight.copy_(source_weight)
            if source_bias is not None:
                if target_layer.bias is None or tuple(target_layer.bias.shape) != tuple(source_bias.shape):
                    raise RuntimeError(f"bias mismatch: {source_name} -> {target_name}")
                target_layer.bias.copy_(source_bias.to(device=target_layer.bias.device, dtype=target_layer.bias.dtype))
            elif target_layer.bias is not None:
                raise RuntimeError(f"source has no bias for target layer: {target_name}")

    return source_proprio_dim, target_action_start, inserted_input_dim


def _make_target_obs(base_obs, target_input_dim: int, layout: str, action_dim: int):
    batch, source_input_dim = base_obs.shape
    full_obs = torch.randn((batch, target_input_dim), generator=_generator(base_obs.device), device=base_obs.device)
    if layout == "append":
        full_obs[:, :source_input_dim] = base_obs
    elif layout == "insert_before_action":
        source_proprio_dim = source_input_dim - action_dim
        target_action_start = target_input_dim - action_dim
        full_obs[:, :source_proprio_dim] = base_obs[:, :source_proprio_dim]
        full_obs[:, target_action_start:] = base_obs[:, source_proprio_dim:]
    else:
        raise ValueError(layout)
    return full_obs


def _generator(device):
    generator = torch.Generator(device=device)
    generator.manual_seed(int(args_cli.seed))
    return generator


def _verify_layout(source_policy, source_layers, target_actor, target_layers, layout: str, action_dim: int):
    actor_device = next(target_actor.parameters()).device
    source_input_dim = int(source_layers[0][1].shape[1])
    target_input_dim = int(target_layers[0][1].weight.shape[1])
    _copy_layout(source_layers, target_layers, layout, action_dim)
    base_obs = torch.randn((int(args_cli.batch), source_input_dim), generator=_generator(actor_device), device=actor_device)
    full_obs = _make_target_obs(base_obs, target_input_dim, layout, action_dim)
    with torch.no_grad():
        if source_policy is not None:
            source_out = source_policy(base_obs)
        else:
            source_out = _forward_source_layers_like_target(source_layers, target_actor, base_obs)
        source_manual_out = _forward_source_layers_like_target(source_layers, target_actor, base_obs)
        target_manual_out = _forward_actual_modules(target_actor, full_obs)
        target_out = target_actor(full_obs)
        source_first = torch.nn.functional.linear(
            base_obs,
            source_layers[0][1].to(device=base_obs.device, dtype=base_obs.dtype),
            None
            if source_layers[0][2] is None
            else source_layers[0][2].to(device=base_obs.device, dtype=base_obs.dtype),
        )
        target_first = target_layers[0][1](full_obs)
    max_abs = torch.max(torch.abs(source_out - target_out)).item()
    diagnostics = {
        "source_vs_source_manual": torch.max(torch.abs(source_out - source_manual_out)).item(),
        "first_layer": torch.max(torch.abs(source_first - target_first)).item(),
        "manual_target": torch.max(torch.abs(source_manual_out - target_manual_out)).item(),
        "target_forward_vs_manual": torch.max(torch.abs(target_out - target_manual_out)).item(),
    }
    return max_abs, diagnostics


@hydra_task_config(args_cli.task, args_cli.agent)
def main(env_cfg: ManagerBasedRLEnvCfg, agent_cfg: RslRlBaseRunnerCfg):
    env_cfg.scene.num_envs = int(args_cli.num_envs)
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else env_cfg.sim.device
    agent_cfg.device = args_cli.device if args_cli.device is not None else agent_cfg.device
    agent_cfg.max_iterations = 1

    env = gym.make(args_cli.task, cfg=env_cfg)
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)

    policy = runner.alg.policy
    if getattr(policy, "actor_obs_normalization", False):
        raise RuntimeError("actor warm-start verification requires actor_obs_normalization=false.")
    target_actor = policy.actor
    target_actor.eval()
    target_layers = _linear_modules(target_actor)

    if not args_cli.source_policy_path:
        raise ValueError(
            "verify_actor_warmstart requires --source_policy_path or train.ppo.actor_warmstart.source_policy_path."
        )
    source_path = _resolve_workspace_path(args_cli.source_policy_path)
    source_policy, source_layers, source_format = _load_source_actor(source_path, next(target_actor.parameters()).device)
    if len(source_layers) != len(target_layers):
        raise RuntimeError(f"layer count mismatch: source={len(source_layers)} target={len(target_layers)}")

    action_dim = int(args_cli.action_dim) if args_cli.action_dim is not None else int(target_layers[-1][1].out_features)
    source_input_dim = int(source_layers[0][1].shape[1])
    target_input_dim = int(target_layers[0][1].weight.shape[1])
    source_output_dim = int(source_layers[-1][1].shape[0])
    if source_output_dim != action_dim:
        raise RuntimeError(f"source output dim {source_output_dim} != action_dim {action_dim}")

    print(f"[INFO] source={source_format}: {source_path}")
    print(f"[INFO] source_input_dim={source_input_dim}, target_input_dim={target_input_dim}")
    print(f"[INFO] action_dim={action_dim}, inserted_dim={target_input_dim - source_input_dim}")
    print(f"[INFO] target_actor_type={type(target_actor)}")
    try:
        print("[INFO] target_actor.forward source:")
        print(inspect.getsource(target_actor.forward))
    except Exception as exc:
        print(f"[INFO] target_actor.forward source unavailable: {type(exc).__name__}: {exc}")
    print("[INFO] source linear layers:")
    for name, weight, bias in source_layers:
        print(f"  {name}: weight={tuple(weight.shape)}, bias={None if bias is None else tuple(bias.shape)}")
    print("[INFO] target linear layers:")
    for name, layer in target_layers:
        print(f"  {name}: weight={tuple(layer.weight.shape)}, bias={None if layer.bias is None else tuple(layer.bias.shape)}")

    layouts = ("insert_before_action", "append") if args_cli.layout == "auto" else (args_cli.layout,)
    best = None
    for layout in layouts:
        try:
            max_abs, diagnostics = _verify_layout(
                source_policy, source_layers, target_actor, target_layers, layout, action_dim
            )
            print(f"[RESULT] layout={layout} max_abs={max_abs:.8g} atol={args_cli.atol:.8g}")
            print(
                "[DIAG] "
                f"source_vs_source_manual={diagnostics['source_vs_source_manual']:.8g}, "
                f"first_layer={diagnostics['first_layer']:.8g}, "
                f"manual_target={diagnostics['manual_target']:.8g}, "
                f"target_forward_vs_manual={diagnostics['target_forward_vs_manual']:.8g}"
            )
            if best is None or max_abs < best[1]:
                best = (layout, max_abs)
        except Exception as exc:
            print(f"[RESULT] layout={layout} failed: {type(exc).__name__}: {exc}")

    env.close()
    simulation_app.close()
    if best is None or best[1] > float(args_cli.atol):
        raise SystemExit(f"No warm-start layout passed. best={best}")
    print(f"[PASS] layout={best[0]} max_abs={best[1]:.8g}")


if __name__ == "__main__":
    main()
