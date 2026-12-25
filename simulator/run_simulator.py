"""Run the Go2 garbage-navigation simulation with vision and an RL policy."""

from __future__ import annotations

import argparse
import importlib.metadata
import inspect
import json
import os
import sys
import traceback
from datetime import datetime
from pathlib import Path


SIMULATOR_DIR = Path(__file__).resolve().parent
REPO_ROOT = SIMULATOR_DIR.parent
LOCOMOTION_DIR = REPO_ROOT / "locomotion"
ROBOT_LAB_SOURCE = LOCOMOTION_DIR / "source" / "robot_lab"
NAVIGATION_DIR = REPO_ROOT / "navigation"

for source_path in (REPO_ROOT, NAVIGATION_DIR, LOCOMOTION_DIR, ROBOT_LAB_SOURCE):
    if str(source_path) not in sys.path:
        sys.path.insert(0, str(source_path))

from isaaclab.app import AppLauncher


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True, help="Registered Robot Lab Go2 locomotion task.")
    parser.add_argument("--robot-lab-config", required=True, type=Path)
    parser.add_argument("--checkpoint", default="", help="RSL-RL model_*.pt; empty selects the latest run.")
    parser.add_argument("--vision-config", required=True, type=Path)
    parser.add_argument("--vision-model", required=True, type=Path)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--trash-count", type=int, default=9)
    parser.add_argument("--max-steps", type=int, default=1500)
    parser.add_argument("--warmup-steps", type=int, default=10)
    parser.add_argument("--perception-every", type=int, default=5)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--video-length", type=int, default=1500)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if args.max_steps < 1 or args.perception_every < 1 or args.warmup_steps < 0:
        parser.error("max-steps/perception-every must be positive and warmup-steps non-negative")
    return args


args_cli = parse_args()
args_cli.robot_lab_config = args_cli.robot_lab_config.expanduser().resolve()
args_cli.vision_config = args_cli.vision_config.expanduser().resolve()
args_cli.vision_model = args_cli.vision_model.expanduser().resolve()
args_cli.output_dir = args_cli.output_dir.expanduser().resolve()
for required_path in (args_cli.robot_lab_config, args_cli.vision_config, args_cli.vision_model):
    if not required_path.is_file():
        raise FileNotFoundError(f"Required simulator input does not exist: {required_path}")

usd_assets = {
    class_name: SIMULATOR_DIR / "assets" / "usd" / class_name / f"{class_name}.usd"
    for class_name in ("bowl", "yellow_cube", "zucchini")
}
missing_usd_assets = [path for path in usd_assets.values() if not path.is_file()]
if missing_usd_assets:
    missing_list = "\n".join(f"  - {path}" for path in missing_usd_assets)
    raise FileNotFoundError(
        "Preconverted simulator USD assets are missing:\n"
        f"{missing_list}\n"
        "Run `python assets/convert_to_usd.py --headless` once in the Isaac Lab environment."
    )

# Robot Lab's composed task registration reads these values during import.
os.environ["ROBOT_LAB_CONFIG"] = str(args_cli.robot_lab_config)
os.environ["ROBOT_LAB_TASK"] = args_cli.task
os.environ.setdefault("YOLO_CONFIG_DIR", str((args_cli.output_dir / "yolo_cache").resolve()))

# RGB-D is required even when overview-video recording is disabled.
args_cli.enable_cameras = True
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app


import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from rsl_rl.algorithms import PPO  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg  # noqa: E402
from isaaclab_tasks.utils import get_checkpoint_path  # noqa: E402
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry  # noqa: E402

import robot_lab.tasks  # noqa: F401,E402
from robot_lab.rsl_rl import register_act_actor_critic  # noqa: E402
from vision.perception_runtime import CameraIntrinsics, PerceptionRuntime  # noqa: E402

from scenario import configure_scene, layout_to_json, make_random_layout  # noqa: E402
from solution import AlgSolution  # noqa: E402


def resolve_checkpoint(agent_cfg) -> Path:
    if args_cli.checkpoint:
        checkpoint = Path(args_cli.checkpoint).expanduser().resolve()
        if not checkpoint.is_file():
            raise FileNotFoundError(f"Locomotion checkpoint not found: {checkpoint}")
        return checkpoint

    log_root = LOCOMOTION_DIR / "logs" / "rsl_rl" / agent_cfg.experiment_name
    try:
        return Path(
            get_checkpoint_path(
                str(log_root),
                getattr(agent_cfg, "load_run", None),
                getattr(agent_cfg, "load_checkpoint", None),
            )
        ).resolve()
    except Exception as exc:
        raise FileNotFoundError(
            "No locomotion checkpoint was supplied and no latest checkpoint could be found under "
            f"{log_root}. Set CHECKPOINT_PATH at the top of simulator/run.sh."
        ) from exc


def make_runner_config(agent_cfg) -> dict[str, object]:
    """Drop newer PPO training options unsupported by the active RSL-RL."""
    runner_cfg = agent_cfg.to_dict()
    algorithm_cfg = runner_cfg.get("algorithm")
    if isinstance(algorithm_cfg, dict) and algorithm_cfg.get("class_name") == "PPO":
        supported = set(inspect.signature(PPO.__init__).parameters)
        unsupported = sorted(
            key for key in algorithm_cfg if key != "class_name" and key not in supported
        )
        for key in unsupported:
            algorithm_cfg.pop(key)
        if unsupported:
            print(
                "[INFO] Ignoring PPO options unsupported by "
                f"rsl-rl-lib {importlib.metadata.version('rsl-rl-lib')}: {unsupported}"
            )
    return runner_cfg


def set_velocity_command(base_env, command: tuple[float, float, float]) -> None:
    command_term = base_env.command_manager.get_term("base_velocity")
    command_tensor = torch.as_tensor(command, device=base_env.device, dtype=torch.float32)
    command_term.vel_command_b[:] = command_tensor
    if hasattr(command_term, "_unlimited_vel_command_xy"):
        command_term._unlimited_vel_command_xy[:] = command_tensor[:2]
    if hasattr(command_term, "is_heading_env"):
        command_term.is_heading_env[:] = False
    if hasattr(command_term, "is_standing_env"):
        command_term.is_standing_env[:] = torch.linalg.norm(command_tensor) < 1.0e-6


def read_rgbd(base_env) -> tuple[np.ndarray, np.ndarray, CameraIntrinsics]:
    camera = base_env.scene["front_rgbd"]
    rgb = camera.data.output["rgb"][0].detach().cpu().numpy()[..., :3]
    if rgb.dtype != np.uint8:
        rgb = np.clip(rgb, 0, 255).astype(np.uint8)
    color_bgr = np.ascontiguousarray(rgb[..., ::-1])

    depth = camera.data.output["distance_to_image_plane"][0].detach().cpu().numpy()
    aligned_depth_m = np.asarray(depth, dtype=np.float32).squeeze()
    intrinsic = camera.data.intrinsic_matrices[0].detach().cpu().numpy()
    height, width = aligned_depth_m.shape
    intrinsics = CameraIntrinsics(
        fx=float(intrinsic[0, 0]),
        fy=float(intrinsic[1, 1]),
        cx=float(intrinsic[0, 2]),
        cy=float(intrinsic[1, 2]),
        width=width,
        height=height,
    )
    return color_bgr, aligned_depth_m, intrinsics


def retire_simulated_trash(
    base_env,
    completion: dict[str, object] | None,
    trash_classes: dict[str, str],
    active_trash: set[str],
) -> dict[str, object] | None:
    """Consume a completion event by moving the nearest matching USD away."""
    if completion is None:
        return None

    class_name = str(completion["class_name"])
    candidates = [
        name for name in active_trash if trash_classes.get(name) == class_name
    ]
    if not candidates:
        print(f"[WARN] No active simulated trash matches completion: {completion}")
        return None

    robot_xy = base_env.scene["robot"].data.root_pos_w[0, :2]
    chosen_name = min(
        candidates,
        key=lambda name: torch.linalg.norm(
            base_env.scene[name].data.root_pos_w[0, :2] - robot_xy
        ).item(),
    )
    trash = base_env.scene[chosen_name]
    distance_to_robot = torch.linalg.norm(
        trash.data.root_pos_w[0, :2] - robot_xy
    ).item()
    retired_pose = trash.data.root_pose_w.clone()
    retired_pose[:, 2] = -10.0
    trash.write_root_pose_to_sim(retired_pose)
    trash.write_root_velocity_to_sim(
        torch.zeros((retired_pose.shape[0], 6), device=base_env.device)
    )
    active_trash.remove(chosen_name)
    result = {
        "scene_name": chosen_name,
        "class_name": class_name,
        "distance_to_robot_m": distance_to_robot,
        "remaining_trash": len(active_trash),
    }
    print(f"[INFO] Retired simulated trash: {result}")
    return result


def main() -> None:
    args_cli.output_dir.mkdir(parents=True, exist_ok=True)
    register_act_actor_critic()

    agent_cfg = load_cfg_from_registry(args_cli.task, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(
        agent_cfg,
        importlib.metadata.version("rsl-rl-lib"),
    )
    env_cfg = load_cfg_from_registry(args_cli.task, "env_cfg_entry_point")
    if getattr(args_cli, "device", None):
        env_cfg.sim.device = args_cli.device
        agent_cfg.device = args_cli.device

    checkpoint = resolve_checkpoint(agent_cfg)
    layout = make_random_layout(args_cli.trash_count, args_cli.seed)
    trash_classes = {item.name: item.class_name for item in layout}
    active_trash = set(trash_classes)
    env_cfg.seed = args_cli.seed
    configure_scene(
        env_cfg,
        {name: str(path) for name, path in usd_assets.items()},
        layout,
        max_steps=args_cli.max_steps,
    )

    run_manifest = {
        "created_at": datetime.now().astimezone().isoformat(),
        "task": args_cli.task,
        "robot_lab_config": str(args_cli.robot_lab_config),
        "checkpoint": str(checkpoint),
        "vision_config": str(args_cli.vision_config),
        "vision_model": str(args_cli.vision_model),
        "seed": args_cli.seed,
        "trash": layout_to_json(layout),
    }
    with (args_cli.output_dir / "run_manifest.json").open("w", encoding="utf-8") as stream:
        json.dump(run_manifest, stream, ensure_ascii=False, indent=2)

    raw_env = gym.make(
        args_cli.task,
        cfg=env_cfg,
        render_mode="rgb_array" if args_cli.video else None,
    )
    if args_cli.video:
        raw_env = gym.wrappers.RecordVideo(
            raw_env,
            video_folder=str(args_cli.output_dir / "videos"),
            step_trigger=lambda step: step == 0,
            video_length=min(args_cli.video_length, args_cli.max_steps),
            disable_logger=True,
        )

    env = RslRlVecEnvWrapper(raw_env, clip_actions=agent_cfg.clip_actions)
    if agent_cfg.class_name != "OnPolicyRunner":
        raise ValueError(f"Only OnPolicyRunner checkpoints are supported, got {agent_cfg.class_name}")
    runner = OnPolicyRunner(env, make_runner_config(agent_cfg), log_dir=None, device=agent_cfg.device)
    runner.load(str(checkpoint))
    policy = runner.get_inference_policy(device=env.unwrapped.device)
    policy_nn = getattr(runner.alg, "policy", getattr(runner.alg, "actor_critic", None))

    perception = PerceptionRuntime(
        args_cli.vision_config,
        profile="dog",
        model_path=args_cli.vision_model,
    )
    solution = AlgSolution()
    current_command = (0.0, 0.0, 0.0)
    detection_log_path = args_cli.output_dir / "detections.jsonl"

    with detection_log_path.open("w", encoding="utf-8") as detection_log, torch.inference_mode():
        for step in range(args_cli.max_steps):
            if not simulation_app.is_running():
                break

            if step >= args_cli.warmup_steps and step % args_cli.perception_every == 0:
                color_bgr, depth_m, intrinsics = read_rgbd(env.unwrapped)
                detections = perception.process(color_bgr, depth_m, intrinsics)
                response = solution.predicts(detections)
                current_command = tuple(float(value) for value in response["command"])
                retired_trash = retire_simulated_trash(
                    env.unwrapped,
                    response["completion"],
                    trash_classes,
                    active_trash,
                )
                detection_log.write(
                    json.dumps(
                        {
                            "step": step,
                            "state": response["state"],
                            "target": response["target"],
                            "target_id": response["target_id"],
                            "command": current_command,
                            "completion": response["completion"],
                            "retired_trash": retired_trash,
                            "completed_count": response["completed_count"],
                            "detections": [item.to_dict() for item in detections],
                        },
                        ensure_ascii=False,
                    )
                    + "\n"
                )
                detection_log.flush()

            set_velocity_command(env.unwrapped, current_command)
            observations = env.get_observations()
            actions = policy(observations)
            _, _, dones, _ = env.step(actions)
            if policy_nn is not None and hasattr(policy_nn, "reset"):
                policy_nn.reset(dones)

    print(f"[INFO] Simulation output: {args_cli.output_dir}")
    env.close()


if __name__ == "__main__":
    try:
        main()
    except BaseException:
        # Isaac Sim's shutdown can suppress the pending Python traceback, so
        # emit it before closing the application.
        traceback.print_exc(file=sys.__stderr__)
        raise
    finally:
        simulation_app.close()
