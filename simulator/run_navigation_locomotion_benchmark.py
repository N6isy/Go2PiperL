"""Run the deterministic navigation + locomotion benchmark in Isaac Lab."""

from __future__ import annotations

import argparse
import csv
import gzip
import hashlib
import importlib.metadata
import inspect
import json
import math
import os
import subprocess
import sys
import traceback
from dataclasses import asdict, dataclass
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
    parser.add_argument("--task", required=True)
    parser.add_argument("--robot-lab-config", required=True, type=Path)
    parser.add_argument("--checkpoint", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--seeds", nargs="+", type=int, default=[42, 123, 2026])
    parser.add_argument("--command-timeout", type=float, default=0.50)
    parser.add_argument("--navigation-hz", type=float, default=10.0)
    parser.add_argument("--save-step-log", action="store_true")
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if not args.seeds:
        parser.error("at least one seed is required")
    if args.command_timeout <= 0.0 or args.navigation_hz <= 0.0:
        parser.error("command timeout and navigation frequency must be positive")
    return args


args_cli = parse_args()
args_cli.robot_lab_config = args_cli.robot_lab_config.expanduser().resolve()
args_cli.checkpoint = args_cli.checkpoint.expanduser().resolve()
args_cli.output_dir = args_cli.output_dir.expanduser().resolve()
for required_path in (args_cli.robot_lab_config, args_cli.checkpoint):
    if not required_path.is_file():
        raise FileNotFoundError(required_path)

os.environ["ROBOT_LAB_CONFIG"] = str(args_cli.robot_lab_config)
os.environ["ROBOT_LAB_TASK"] = args_cli.task
simulation_app = AppLauncher(args_cli).app


import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from rsl_rl.algorithms import PPO  # noqa: E402
from rsl_rl.runners import OnPolicyRunner  # noqa: E402

from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg  # noqa: E402
from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry  # noqa: E402

import robot_lab.tasks  # noqa: F401,E402
from robot_lab.rsl_rl import register_act_actor_critic  # noqa: E402

from go2_navigation import (  # noqa: E402
    GarbageNavigationController,
    NavigationConfig,
    NavigationFrame,
    NavigationState,
    TargetObservation,
)
from command_adapter import VelocityCommandLatch  # noqa: E402
from scenario import configure_benchmark_scene  # noqa: E402


CONTROL_CASE_COUNT = 34
TARGET_CASE_COUNT = 60
NUM_ENVS = max(CONTROL_CASE_COUNT, TARGET_CASE_COUNT)
PROFILE_SPECS = (
    ("slow", 0.10, 0.35),
    ("medium", 0.30, 0.50),
    ("nominal", 0.55, 0.80),
)
TARGET_DISTANCES_M = (0.55, 0.80, 1.50, 2.50)
TARGET_BEARINGS_DEG = (-45.0, -20.0, 0.0, 20.0, 45.0)


@dataclass(frozen=True, slots=True)
class TrackingCase:
    test_id: str
    kind: str
    command: tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class TargetCase:
    test_id: str
    profile: str
    max_forward_mps: float
    max_yaw_rps: float
    initial_distance_m: float
    initial_bearing_deg: float
    deadline_s: float


def make_runner_config(agent_cfg) -> dict[str, object]:
    config = agent_cfg.to_dict()
    algorithm = config.get("algorithm")
    if isinstance(algorithm, dict) and algorithm.get("class_name") == "PPO":
        supported = set(inspect.signature(PPO.__init__).parameters)
        for key in tuple(algorithm):
            if key != "class_name" and key not in supported:
                algorithm.pop(key)
    return config


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def git_commit() -> str:
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=REPO_ROOT,
        text=True,
        capture_output=True,
        check=False,
    )
    return result.stdout.strip() or "unknown"


def quat_to_rpy(quaternion_wxyz: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    w, x, y, z = quaternion_wxyz.unbind(dim=1)
    roll = torch.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = torch.asin(torch.clamp(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def angle_difference(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def set_velocity_commands(base_env, commands: torch.Tensor) -> None:
    if commands.shape != (base_env.num_envs, 3):
        raise ValueError(f"expected command shape {(base_env.num_envs, 3)}, got {tuple(commands.shape)}")
    term = base_env.command_manager.get_term("base_velocity")
    term.vel_command_b[:] = commands
    if hasattr(term, "_unlimited_vel_command_xy"):
        term._unlimited_vel_command_xy[:] = commands[:, :2]
    if hasattr(term, "is_heading_env"):
        term.is_heading_env[:] = False
    if hasattr(term, "is_standing_env"):
        term.is_standing_env[:] = torch.linalg.norm(commands, dim=1) < 1.0e-6


def reset_env(env, policy_nn) -> None:
    env.unwrapped.reset()
    if policy_nn is not None and hasattr(policy_nn, "reset"):
        dones = torch.ones(env.unwrapped.num_envs, device=env.unwrapped.device, dtype=torch.bool)
        policy_nn.reset(dones)


def step_env(env, policy, policy_nn, commands: torch.Tensor):
    set_velocity_commands(env.unwrapped, commands)
    observations = env.get_observations()
    actions = policy(observations)
    _, _, dones, extras = env.step(actions)
    if policy_nn is not None and hasattr(policy_nn, "reset"):
        policy_nn.reset(dones)
    return dones, extras


def settle(env, policy, policy_nn, control_dt: float, seconds: float = 1.0) -> None:
    zero = torch.zeros((env.unwrapped.num_envs, 3), device=env.unwrapped.device)
    for _ in range(round(seconds / control_dt)):
        step_env(env, policy, policy_nn, zero)


def tracking_cases() -> list[TrackingCase]:
    cases = [TrackingCase("A00", "zero", (0.0, 0.0, 0.0))]
    for speed in (0.07, 0.10, 0.20, 0.35, 0.55):
        cases.append(TrackingCase(f"A01_vx_{speed:.2f}", "simple", (speed, 0.0, 0.0)))
    for rate in (0.10, 0.22, 0.35, 0.50, 0.80):
        cases.append(TrackingCase(f"A02_wz_pos_{rate:.2f}", "simple", (0.0, 0.0, rate)))
        cases.append(TrackingCase(f"A02_wz_neg_{rate:.2f}", "simple", (0.0, 0.0, -rate)))
    for speed, rate in ((0.10, 0.22), (0.30, 0.35), (0.55, 0.50)):
        cases.append(TrackingCase(f"A03_mix_{speed:.2f}_pos_{rate:.2f}", "simple", (speed, 0.0, rate)))
        cases.append(TrackingCase(f"A03_mix_{speed:.2f}_neg_{rate:.2f}", "simple", (speed, 0.0, -rate)))
    cases.extend(
        (
            TrackingCase("A04_restart_forward", "restart", (0.35, 0.0, 0.0)),
            TrackingCase("A05_reverse_yaw", "reverse", (0.0, 0.0, 0.35)),
            TrackingCase("A06_command_timeout", "timeout", (0.35, 0.0, 0.0)),
            TrackingCase("A07_invalid_command", "invalid", (0.35, 0.0, 0.0)),
        )
    )
    for speed in (0.10, 0.30):
        cases.append(TrackingCase(f"AX1_vy_pos_{speed:.2f}", "simple", (0.0, speed, 0.0)))
        cases.append(TrackingCase(f"AX1_vy_neg_{speed:.2f}", "simple", (0.0, -speed, 0.0)))
    for lateral in (-0.10, 0.10):
        for yaw in (-0.22, 0.22):
            cases.append(TrackingCase(f"AX2_mix_vy{lateral:+.2f}_wz{yaw:+.2f}", "simple", (0.20, lateral, yaw)))
    assert len(cases) == CONTROL_CASE_COUNT
    return cases


def scheduled_command(case: TrackingCase, time_s: float) -> tuple[float, float, float]:
    zero = (0.0, 0.0, 0.0)
    if case.kind == "zero":
        return zero
    if case.kind == "simple":
        return case.command if 1.0 <= time_s < 5.0 else zero
    if case.kind == "restart":
        return case.command if 1.0 <= time_s < 3.0 or 5.0 <= time_s < 7.0 else zero
    if case.kind == "reverse":
        if 1.0 <= time_s < 3.0:
            return case.command
        if 5.0 <= time_s < 7.0:
            return (0.0, 0.0, -case.command[2])
        return zero
    if case.kind in ("timeout", "invalid"):
        return case.command if 1.0 <= time_s < 3.0 else zero
    raise ValueError(case.kind)


def first_settle_time(
    times: np.ndarray,
    measured: np.ndarray,
    expected: np.ndarray,
    onset_s: float,
    tolerances: np.ndarray,
    consecutive: int,
) -> float | None:
    axes = np.abs(expected) > 1.0e-6
    if not axes.any():
        return 0.0
    valid = np.all(np.abs(measured[:, axes] - expected[axes]) <= tolerances[axes], axis=1)
    valid &= times >= onset_s
    for index in np.flatnonzero(valid):
        if index + consecutive <= len(valid) and valid[index : index + consecutive].all():
            return float(times[index] - onset_s)
    return None


def run_tracking_tests(env, policy, policy_nn, control_dt: float, step_log) -> list[dict[str, object]]:
    print("[BENCH] A group: velocity tracking")
    cases = tracking_cases()
    reset_env(env, policy_nn)
    settle(env, policy, policy_nn, control_dt)
    robot = env.unwrapped.scene["robot"]
    initial_xy = robot.data.root_pos_w[: len(cases), :2].clone()
    initial_quat = robot.data.root_quat_w[: len(cases)].clone()
    _, _, initial_yaw_t = quat_to_rpy(initial_quat)
    histories = [dict(time=[], command=[], velocity=[], xy=[], yaw=[], roll=[], pitch=[], height=[], done=[]) for _ in cases]
    latches = [VelocityCommandLatch(args_cli.command_timeout) for _ in cases]
    invalid_sent = False
    total_steps = math.ceil(10.0 / control_dt)

    for step in range(total_steps):
        time_s = step * control_dt
        commands = torch.zeros((env.unwrapped.num_envs, 3), device=env.unwrapped.device)
        for index, case in enumerate(cases):
            desired = scheduled_command(case, time_s)
            if case.kind == "timeout":
                if 1.0 <= time_s < 3.0 and step % max(1, round(0.1 / control_dt)) == 0:
                    latches[index].update(case.command, time_s)
                desired = latches[index].sample(time_s)
            elif case.kind == "invalid":
                if 1.0 <= time_s < 3.0:
                    latches[index].update(case.command, time_s)
                elif not invalid_sent and time_s >= 3.0:
                    latches[index].update((float("nan"), 0.0, 0.0), time_s)
                    invalid_sent = True
                desired = latches[index].sample(time_s)
            commands[index] = torch.tensor(desired, device=commands.device)

        dones, _ = step_env(env, policy, policy_nn, commands)
        roll_t, pitch_t, yaw_t = quat_to_rpy(robot.data.root_quat_w[: len(cases)])
        velocity_t = torch.stack(
            (robot.data.root_lin_vel_b[: len(cases), 0], robot.data.root_lin_vel_b[: len(cases), 1], robot.data.root_ang_vel_b[: len(cases), 2]),
            dim=1,
        )
        for index in range(len(cases)):
            history = histories[index]
            history["time"].append(time_s + control_dt)
            history["command"].append(commands[index].detach().cpu().tolist())
            history["velocity"].append(velocity_t[index].detach().cpu().tolist())
            history["xy"].append(robot.data.root_pos_w[index, :2].detach().cpu().tolist())
            history["yaw"].append(float(yaw_t[index]))
            history["roll"].append(float(roll_t[index]))
            history["pitch"].append(float(pitch_t[index]))
            history["height"].append(float(robot.data.root_pos_w[index, 2]))
            history["done"].append(bool(dones[index]))
        if step_log is not None:
            step_log.write(json.dumps({
                "phase": "A",
                "step": step,
                "time_s": time_s + control_dt,
                "test_ids": [case.test_id for case in cases],
                "command": commands[: len(cases)].detach().cpu().tolist(),
                "velocity": velocity_t.detach().cpu().tolist(),
                "position_xy": robot.data.root_pos_w[: len(cases), :2].detach().cpu().tolist(),
                "rpy": torch.stack((roll_t, pitch_t, yaw_t), dim=1).detach().cpu().tolist(),
            }, separators=(",", ":")) + "\n")

    results: list[dict[str, object]] = []
    for index, (case, history) in enumerate(zip(cases, histories)):
        times = np.asarray(history["time"])
        commands = np.asarray(history["command"])
        velocity = np.asarray(history["velocity"])
        xy = np.asarray(history["xy"])
        yaw = np.unwrap(np.asarray(history["yaw"]))
        roll = np.asarray(history["roll"])
        pitch = np.asarray(history["pitch"])
        height = np.asarray(history["height"])
        fell = bool(
            bool(np.any(history["done"]))
            or float(height.min()) < 0.18
            or max(np.abs(roll).max(), np.abs(pitch).max()) > math.radians(45.0)
        )
        max_tilt_deg = math.degrees(float(max(np.abs(roll).max(), np.abs(pitch).max())))
        passed = not fell and max_tilt_deg <= 20.0
        details: dict[str, object] = {"max_tilt_deg": max_tilt_deg, "fell": fell}

        if case.kind == "zero":
            drift_m = float(np.linalg.norm(xy[-1] - xy[0]))
            yaw_drift = abs(float(yaw[-1] - yaw[0]))
            details.update(drift_m=drift_m, yaw_drift_rad=yaw_drift)
            passed &= drift_m <= 0.05 and yaw_drift <= 0.05
        else:
            if case.kind in ("simple",):
                steady = (times >= 3.0) & (times < 5.0)
                stop_onset = 5.0
            elif case.kind in ("restart", "reverse"):
                steady = ((times >= 2.0) & (times < 3.0)) | ((times >= 6.0) & (times < 7.0))
                stop_onset = 7.0
            elif case.kind == "timeout":
                steady = (times >= 2.0) & (times < 3.0)
                stop_onset = 3.0 + args_cli.command_timeout
            else:
                steady = (times >= 2.0) & (times < 3.0)
                stop_onset = 3.0

            expected = commands[steady]
            observed = velocity[steady]
            active_axes = np.max(np.abs(expected), axis=0) > 1.0e-6
            mae = np.mean(np.abs(observed - expected), axis=0)
            limits = np.maximum(np.array((0.05, 0.05, 0.08)), 0.25 * np.max(np.abs(expected), axis=0))
            sign_ok = bool(np.all(np.mean(observed[:, active_axes] * expected[:, active_axes], axis=0) > 0.0))
            tracking_ok = bool(np.all(mae[active_axes] <= limits[active_axes]))
            details.update(mae_vx=float(mae[0]), mae_vy=float(mae[1]), mae_wz=float(mae[2]), sign_ok=sign_ok)
            passed &= sign_ok and tracking_ok

            if case.kind == "simple":
                tolerance = np.maximum(np.array((0.05, 0.05, 0.08)), 0.25 * np.abs(np.asarray(case.command)))
                response_s = first_settle_time(times, velocity, np.asarray(case.command), 1.0, tolerance, max(1, round(0.2 / control_dt)))
                details["response_time_s"] = response_s
                passed &= response_s is not None and response_s <= 1.0

            stop_mask = times >= stop_onset
            planar_speed = np.linalg.norm(velocity[:, :2], axis=1)
            stopped = planar_speed < 0.05
            if abs(case.command[2]) > 1.0e-6:
                stopped &= np.abs(velocity[:, 2]) < 0.08
            stopped_indices = np.flatnonzero(stop_mask & stopped)
            if stopped_indices.size:
                stop_index = int(stopped_indices[0])
                stop_time = float(times[stop_index] - stop_onset)
                onset_index = int(np.searchsorted(times, stop_onset))
                stop_distance = float(np.linalg.norm(xy[stop_index] - xy[min(onset_index, len(xy) - 1)]))
                stop_yaw = abs(float(yaw[stop_index] - yaw[min(onset_index, len(yaw) - 1)]))
            else:
                stop_time = stop_distance = stop_yaw = float("inf")
            details.update(stop_time_s=stop_time, stop_distance_m=stop_distance, stop_yaw_rad=stop_yaw)
            passed &= stop_time <= 0.8 and stop_distance <= 0.15 and stop_yaw <= 0.15

            if case.test_id.startswith("A01"):
                steady_displacement = float(xy[np.flatnonzero(steady)[-1], 0] - xy[np.flatnonzero(steady)[0], 0])
                lateral_drift = float(np.ptp(xy[(times >= 1.0) & (times < 5.0), 1]))
                yaw_drift = float(np.ptp(yaw[(times >= 1.0) & (times < 5.0)]))
                details.update(lateral_drift_m=lateral_drift, yaw_drift_rad=yaw_drift)
                passed &= lateral_drift <= 0.10 and yaw_drift <= 0.10
                if math.isclose(case.command[0], 0.07):
                    full = (times >= 1.0) & (times < 5.0)
                    displacement = float(np.linalg.norm(xy[np.flatnonzero(full)[-1]] - xy[np.flatnonzero(full)[0]]))
                    mean_speed = float(velocity[full, 0].mean())
                    details.update(low_speed_displacement_m=displacement, low_speed_mean_mps=mean_speed)
                    passed &= displacement >= 0.14 and mean_speed <= 0.14

            if case.kind == "timeout":
                details["stop_reason"] = latches[index].stop_reason
                passed &= bool(latches[index].stop_reason and latches[index].stop_reason.startswith("velocity_command_timeout:"))
            if case.kind == "invalid":
                details["stop_reason"] = latches[index].stop_reason
                passed &= latches[index].stop_reason == "non_finite_velocity_command"

        extension = case.test_id.startswith("AX")
        results.append({
            "group": "AX" if extension else "A",
            "test_id": case.test_id,
            "blocking": not extension,
            "passed": bool(passed),
            **details,
        })
    return results


def target_cases(seed: int) -> list[TargetCase]:
    cases: list[TargetCase] = []
    for profile, max_forward, max_yaw in PROFILE_SPECS:
        for distance in TARGET_DISTANCES_M:
            for bearing in TARGET_BEARINGS_DEG:
                deadline = 8.0 + 1.6 * max(0.0, distance - 0.40) / max_forward + 1.6 * math.radians(abs(bearing)) / max_yaw
                cases.append(TargetCase(
                    test_id=f"B2_s{seed}_{profile}_d{distance:.2f}_b{bearing:+.0f}",
                    profile=profile,
                    max_forward_mps=max_forward,
                    max_yaw_rps=max_yaw,
                    initial_distance_m=distance,
                    initial_bearing_deg=bearing,
                    deadline_s=deadline,
                ))
    assert len(cases) == TARGET_CASE_COUNT
    return cases


def target_geometry(robot_xy: np.ndarray, robot_yaw: float, target_xy: np.ndarray) -> tuple[float, float]:
    delta = target_xy - robot_xy
    distance = float(np.linalg.norm(delta))
    world_angle = math.atan2(float(delta[1]), float(delta[0]))
    bearing = -math.degrees(angle_difference(world_angle, robot_yaw))
    return distance, bearing


def run_target_tests(env, policy, policy_nn, control_dt: float, seed: int, step_log) -> list[dict[str, object]]:
    print(f"[BENCH] B2 group: target matrix, seed={seed}")
    torch.manual_seed(seed)
    np.random.seed(seed)
    reset_env(env, policy_nn)
    settle(env, policy, policy_nn, control_dt)
    cases = target_cases(seed)
    robot = env.unwrapped.scene["robot"]
    start_xy = robot.data.root_pos_w[: len(cases), :2].detach().cpu().numpy().copy()
    roll_t, pitch_t, yaw_t = quat_to_rpy(robot.data.root_quat_w[: len(cases)])
    start_yaw = yaw_t.detach().cpu().numpy()
    targets = np.empty_like(start_xy)
    for index, case in enumerate(cases):
        angle = start_yaw[index] - math.radians(case.initial_bearing_deg)
        targets[index] = start_xy[index] + case.initial_distance_m * np.array((math.cos(angle), math.sin(angle)))

    controllers = [
        GarbageNavigationController(NavigationConfig(max_forward_speed_mps=case.max_forward_mps, max_yaw_rate_rps=case.max_yaw_rps))
        for case in cases
    ]
    latches = [VelocityCommandLatch(args_cli.command_timeout) for _ in cases]
    commands = np.zeros((len(cases), 3), dtype=np.float32)
    states = [NavigationState.SEARCH.value] * len(cases)
    finished = np.zeros(len(cases), dtype=bool)
    completed = np.zeros(len(cases), dtype=bool)
    fell = np.zeros(len(cases), dtype=bool)
    completion_time = np.full(len(cases), np.nan)
    terminal_distance = np.full(len(cases), np.nan)
    terminal_bearing = np.full(len(cases), np.nan)
    path_length = np.zeros(len(cases))
    min_distance = np.full(len(cases), np.inf)
    max_tilt = np.zeros(len(cases))
    accel_samples: list[list[float]] = [[] for _ in cases]
    yaw_accel_samples: list[list[float]] = [[] for _ in cases]
    previous_xy = start_xy.copy()
    previous_nav_velocity: np.ndarray | None = None
    nav_every = max(1, round(1.0 / (args_cli.navigation_hz * control_dt)))
    max_steps = math.ceil(max(case.deadline_s for case in cases) / control_dt) + 1

    for step in range(max_steps):
        time_s = step * control_dt
        active_for_path = ~finished.copy()
        xy = robot.data.root_pos_w[: len(cases), :2].detach().cpu().numpy()
        roll_t, pitch_t, yaw_t = quat_to_rpy(robot.data.root_quat_w[: len(cases)])
        yaw = yaw_t.detach().cpu().numpy()
        distances = np.empty(len(cases))
        bearings = np.empty(len(cases))
        for index in range(len(cases)):
            distances[index], bearings[index] = target_geometry(xy[index], float(yaw[index]), targets[index])
        min_distance = np.minimum(min_distance, distances)

        if step % nav_every == 0:
            nav_velocity = torch.stack(
                (robot.data.root_lin_vel_b[: len(cases), 0], robot.data.root_lin_vel_b[: len(cases), 1], robot.data.root_ang_vel_b[: len(cases), 2]),
                dim=1,
            ).detach().cpu().numpy()
            if previous_nav_velocity is not None:
                acceleration = (nav_velocity - previous_nav_velocity) * args_cli.navigation_hz
                for index in range(len(cases)):
                    accel_samples[index].append(float(np.linalg.norm(acceleration[index, :2])))
                    yaw_accel_samples[index].append(abs(float(acceleration[index, 2])))
            previous_nav_velocity = nav_velocity
            for index, case in enumerate(cases):
                if finished[index]:
                    continue
                observation = TargetObservation(
                    source_id=f"oracle_{index}",
                    class_name="benchmark_target",
                    confidence=1.0,
                    bearing_deg=float(bearings[index]),
                    distance_m=float(distances[index]),
                    status="ok",
                    mask_pixels=1000,
                )
                decision = controllers[index].update(NavigationFrame(targets=(observation,), timestamp_s=time_s))
                states[index] = decision.state.value
                latches[index].update(decision.command.as_tuple(), time_s)
                if decision.completion is not None:
                    completed[index] = True
                    finished[index] = True
                    completion_time[index] = time_s
                    terminal_distance[index] = distances[index]
                    terminal_bearing[index] = bearings[index]
                    commands[index] = 0.0

        for index, case in enumerate(cases):
            if not finished[index]:
                commands[index] = latches[index].sample(time_s)
                if latches[index].stop_reason is not None or time_s > case.deadline_s:
                    finished[index] = True
                    commands[index] = 0.0

        command_tensor = torch.zeros((env.unwrapped.num_envs, 3), device=env.unwrapped.device)
        command_tensor[: len(cases)] = torch.as_tensor(commands, device=command_tensor.device)
        dones, _ = step_env(env, policy, policy_nn, command_tensor)
        new_xy = robot.data.root_pos_w[: len(cases), :2].detach().cpu().numpy()
        path_length[active_for_path] += np.linalg.norm(new_xy - previous_xy, axis=1)[active_for_path]
        previous_xy = new_xy.copy()
        roll_t, pitch_t, yaw_t = quat_to_rpy(robot.data.root_quat_w[: len(cases)])
        tilt = torch.maximum(torch.abs(roll_t), torch.abs(pitch_t)).detach().cpu().numpy()
        max_tilt = np.maximum(max_tilt, tilt)
        height = robot.data.root_pos_w[: len(cases), 2].detach().cpu().numpy()
        fallen_now = dones[: len(cases)].detach().cpu().numpy().astype(bool) | (height < 0.18) | (tilt > math.radians(45.0))
        fell |= fallen_now & active_for_path
        finished |= fallen_now
        commands[fallen_now] = 0.0

        if step_log is not None:
            actual_velocity = torch.stack(
                (robot.data.root_lin_vel_b[: len(cases), 0], robot.data.root_lin_vel_b[: len(cases), 1], robot.data.root_ang_vel_b[: len(cases), 2]),
                dim=1,
            )
            step_log.write(json.dumps({
                "phase": "B2",
                "seed": seed,
                "step": step,
                "time_s": time_s + control_dt,
                "test_ids": [case.test_id for case in cases],
                "state": states,
                "command": commands.tolist(),
                "velocity": actual_velocity.detach().cpu().tolist(),
                "distance": distances.tolist(),
                "bearing": bearings.tolist(),
                "finished": finished.tolist(),
            }, separators=(",", ":")) + "\n")
        if bool(finished.all()):
            break

    results: list[dict[str, object]] = []
    for index, case in enumerate(cases):
        final_xy = robot.data.root_pos_w[index, :2].detach().cpu().numpy()
        _, _, final_yaw_t = quat_to_rpy(robot.data.root_quat_w[index : index + 1])
        final_distance, final_bearing = target_geometry(
            final_xy, float(final_yaw_t[0]), targets[index]
        )
        denominator = max(1.0e-6, case.initial_distance_m - 0.40)
        efficiency = float(path_length[index] / denominator)
        accel_p95 = float(np.percentile(accel_samples[index], 95)) if accel_samples[index] else 0.0
        yaw_accel_p95 = float(np.percentile(yaw_accel_samples[index], 95)) if yaw_accel_samples[index] else 0.0
        path_ok = case.initial_distance_m < 0.80 or efficiency <= (1.35 if abs(case.initial_bearing_deg) <= 20.0 else 1.60)
        passed = bool(
            completed[index]
            and not fell[index]
            and completion_time[index] <= case.deadline_s
            and 0.30 <= terminal_distance[index] <= 0.52
            and abs(terminal_bearing[index]) <= 8.0
            and min_distance[index] >= 0.25
            and path_ok
            and accel_p95 <= 3.0
            and yaw_accel_p95 <= 8.0
        )
        results.append({
            "group": "B2",
            "test_id": case.test_id,
            "blocking": True,
            "passed": passed,
            "seed": seed,
            "profile": case.profile,
            "initial_distance_m": case.initial_distance_m,
            "initial_bearing_deg": case.initial_bearing_deg,
            "deadline_s": case.deadline_s,
            "completion_time_s": None if not completed[index] else float(completion_time[index]),
            "terminal_distance_m": None if not completed[index] else float(terminal_distance[index]),
            "terminal_bearing_deg": None if not completed[index] else float(terminal_bearing[index]),
            "final_distance_m": final_distance,
            "final_bearing_deg": final_bearing,
            "min_distance_m": float(min_distance[index]),
            "path_efficiency": efficiency,
            "linear_accel_p95_mps2": accel_p95,
            "yaw_accel_p95_rps2": yaw_accel_p95,
            "max_tilt_deg": math.degrees(float(max_tilt[index])),
            "fell": bool(fell[index]),
            "stop_reason": latches[index].stop_reason,
        })
    return results


def obs(source_id: str, bearing: float, distance: float, class_name: str = "target") -> TargetObservation:
    return TargetObservation(source_id, class_name, 1.0, bearing, distance, "ok", mask_pixels=1000)


def run_state_tests() -> list[dict[str, object]]:
    print("[BENCH] B201-B207: navigation state/event cases")
    results: list[dict[str, object]] = []

    controller = GarbageNavigationController()
    empty = [controller.update(NavigationFrame(targets=())) for _ in range(50)]
    acquired = controller.update(NavigationFrame(targets=(obs("left", -20.0, 1.0), obs("right", 20.0, 1.2))))
    passed = all(item.state == NavigationState.SEARCH and item.command.forward_mps == 0.0 for item in empty) and acquired.state != NavigationState.SEARCH
    results.append({"group": "B-state", "test_id": "B201_search_then_target", "blocking": True, "passed": passed})

    controller = GarbageNavigationController()
    first = controller.update(NavigationFrame(targets=(obs("one", 10.0, 1.5),)))
    target_id = first.active_target_id
    passed = True
    for misses in (1, 2, 4):
        for _ in range(misses):
            decision = controller.update(NavigationFrame(targets=()))
            passed &= decision.state == NavigationState.REACQUIRE and decision.command.forward_mps == 0.0 and decision.active_target_id == target_id
        decision = controller.update(NavigationFrame(targets=(obs("one", 9.0, 1.4),)))
        passed &= decision.active_target_id == target_id
    results.append({"group": "B-state", "test_id": "B202_short_dropout", "blocking": True, "passed": bool(passed)})

    controller = GarbageNavigationController()
    controller.update(NavigationFrame(targets=(obs("one", 10.0, 1.5),)))
    decisions = [controller.update(NavigationFrame(targets=())) for _ in range(controller.config.max_missed_frames + 1)]
    passed = decisions[-1].state == NavigationState.SEARCH and decisions[-1].active_target_id is None
    results.append({"group": "B-state", "test_id": "B203_long_dropout", "blocking": True, "passed": passed})

    controller = GarbageNavigationController()
    selected = controller.update(NavigationFrame(targets=(obs("near", 0.0, 0.8, "near"), obs("far", 0.0, 1.2, "far"))))
    controller.update(NavigationFrame(targets=(obs("near", 0.0, 0.39, "near"),)))
    completed_decision = controller.update(NavigationFrame(targets=(obs("near", 0.0, 0.39, "near"),)))
    second = controller.update(NavigationFrame(targets=(obs("far", 0.0, 1.2, "far"),)))
    passed = selected.active_target_class == "near" and completed_decision.completion is not None and second.active_target_class == "far"
    results.append({"group": "B-state", "test_id": "B204_multiple_targets", "blocking": True, "passed": passed})

    controller = GarbageNavigationController()
    controller.update(NavigationFrame(targets=(obs("a", -20.0, 1.0), obs("b", 20.0, 1.0))))
    retained_sources = []
    trajectories = ((-16.0, 19.0), (-12.0, 18.0), (-8.0, 16.0), (-5.0, 14.0))
    for step, (a_bearing, b_bearing) in enumerate(trajectories):
        items = (obs("a", a_bearing, 1.0), obs("b", b_bearing, 1.0))
        if step % 2:
            items = tuple(reversed(items))
        controller.update(NavigationFrame(targets=items))
        retained_sources.append(controller._active.observation.source_id if controller._active else None)
    passed = all(source == "a" for source in retained_sources)
    results.append({"group": "B-state", "test_id": "B205_same_class_crossing", "blocking": True, "passed": passed, "tracked_sources": retained_sources})

    controller = GarbageNavigationController()
    completions = []
    for distance in (0.41, 0.39, 0.41, 0.39, 0.41, 0.39, 0.41, 0.39, 0.39):
        decision = controller.update(NavigationFrame(targets=(obs("one", 0.0, distance),)))
        if decision.completion is not None:
            completions.append(decision.completion)
            break
    after_removal = controller.update(NavigationFrame(targets=()))
    passed = len(completions) == 1 and after_removal.completion is None
    results.append({"group": "B-state", "test_id": "B206_completion_confirmation", "blocking": True, "passed": passed})

    controller = GarbageNavigationController()
    controller.update(NavigationFrame(targets=(obs("old", 0.0, 1.0),)))
    controller.reset()
    search = controller.update(NavigationFrame(targets=()))
    new = controller.update(NavigationFrame(targets=(obs("new", 0.0, 1.0),)))
    passed = search.state == NavigationState.SEARCH and search.completed_count == 0 and new.active_target_id == 1
    results.append({"group": "B-state", "test_id": "B207_reset", "blocking": True, "passed": passed})
    return results


def add_symmetry_results(results: list[dict[str, object]]) -> list[dict[str, object]]:
    added = []
    b2 = [item for item in results if item["group"] == "B2"]
    for seed in args_cli.seeds:
        for profile, _, _ in PROFILE_SPECS:
            for distance in TARGET_DISTANCES_M:
                for bearing in (20.0, 45.0):
                    left = next(item for item in b2 if item["seed"] == seed and item["profile"] == profile and item["initial_distance_m"] == distance and item["initial_bearing_deg"] == -bearing)
                    right = next(item for item in b2 if item["seed"] == seed and item["profile"] == profile and item["initial_distance_m"] == distance and item["initial_bearing_deg"] == bearing)
                    times = (left["completion_time_s"], right["completion_time_s"])
                    if None in times:
                        passed = False
                        relative_delta = None
                    else:
                        relative_delta = abs(float(times[0]) - float(times[1])) / max(1.0e-6, (float(times[0]) + float(times[1])) / 2.0)
                        passed = bool(left["passed"] == right["passed"] and relative_delta <= 0.15)
                    added.append({
                        "group": "B-symmetry",
                        "test_id": f"Bsym_s{seed}_{profile}_d{distance:.2f}_b{bearing:.0f}",
                        "blocking": True,
                        "passed": passed,
                        "relative_completion_time_delta": relative_delta,
                    })
    return added


def write_results(results: list[dict[str, object]], manifest: dict[str, object]) -> bool:
    args_cli.output_dir.mkdir(parents=True, exist_ok=True)
    blocking = [item for item in results if item.get("blocking", False)]
    failed = [item for item in blocking if not item["passed"]]
    summary = {
        "status": "complete",
        "passed": not failed,
        "total": len(results),
        "blocking_total": len(blocking),
        "blocking_passed": len(blocking) - len(failed),
        "blocking_failed": len(failed),
        "failed_test_ids": [item["test_id"] for item in failed],
        "groups": {},
    }
    for group in sorted({str(item["group"]) for item in results}):
        items = [item for item in results if item["group"] == group]
        summary["groups"][group] = {
            "total": len(items),
            "passed": sum(item.get("passed") is True for item in items),
            "failed": sum(item.get("passed") is False for item in items),
            "not_run": sum(item.get("passed") is None for item in items),
        }

    with (args_cli.output_dir / "manifest.json").open("w", encoding="utf-8") as stream:
        json.dump(manifest, stream, ensure_ascii=False, indent=2, default=json_default)
    with (args_cli.output_dir / "results.json").open("w", encoding="utf-8") as stream:
        json.dump(results, stream, ensure_ascii=False, indent=2, default=json_default)
    fields = sorted({key for item in results for key in item})
    with (args_cli.output_dir / "results.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for item in results:
            writer.writerow({key: json.dumps(value, ensure_ascii=False) if isinstance(value, (list, dict)) else value for key, value in item.items()})
    # Write the summary last: its complete status is the shell launcher's commit marker.
    with (args_cli.output_dir / "summary.json").open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, default=json_default)

    print("\n[BENCH] " + ("PASS" if not failed else "FAIL"))
    for group, counts in summary["groups"].items():
        print(f"  {group}: {counts['passed']}/{counts['total']}")
    if failed:
        print(f"  failed: {', '.join(summary['failed_test_ids'][:20])}")
        if len(failed) > 20:
            print(f"  ... and {len(failed) - 20} more; see results.json")
    print(f"  output: {args_cli.output_dir}")
    return not failed


def json_default(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"Object of type {type(value).__name__} is not JSON serializable")


def main() -> int:
    args_cli.output_dir.mkdir(parents=True, exist_ok=True)
    register_act_actor_critic()
    agent_cfg = load_cfg_from_registry(args_cli.task, "rsl_rl_cfg_entry_point")
    agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, importlib.metadata.version("rsl-rl-lib"))
    if agent_cfg.class_name != "OnPolicyRunner":
        raise ValueError(f"Only OnPolicyRunner is supported, got {agent_cfg.class_name}")
    env_cfg = load_cfg_from_registry(args_cli.task, "env_cfg_entry_point")
    if getattr(args_cli, "device", None):
        env_cfg.sim.device = args_cli.device
        agent_cfg.device = args_cli.device
    configure_benchmark_scene(env_cfg, num_envs=NUM_ENVS, max_steps=3000)
    env_cfg.seed = args_cli.seeds[0]
    raw_env = gym.make(args_cli.task, cfg=env_cfg)
    env = RslRlVecEnvWrapper(raw_env, clip_actions=agent_cfg.clip_actions)
    runner = OnPolicyRunner(env, make_runner_config(agent_cfg), log_dir=None, device=agent_cfg.device)
    runner.load(str(args_cli.checkpoint))
    policy = runner.get_inference_policy(device=env.unwrapped.device)
    policy_nn = getattr(runner.alg, "policy", getattr(runner.alg, "actor_critic", None))
    control_dt = float(env.unwrapped.step_dt)
    actual_hz = 1.0 / control_dt
    if not math.isclose(actual_hz, 50.0, rel_tol=0.05):
        raise RuntimeError(f"benchmark expects a 50 Hz policy loop, got {actual_hz:.3f} Hz")

    manifest = {
        "created_at": datetime.now().astimezone().isoformat(),
        "git_commit": git_commit(),
        "task": args_cli.task,
        "robot_lab_config": str(args_cli.robot_lab_config),
        "checkpoint": str(args_cli.checkpoint),
        "checkpoint_sha256": sha256(args_cli.checkpoint),
        "seeds": args_cli.seeds,
        "num_envs": NUM_ENVS,
        "policy_hz": actual_hz,
        "navigation_hz": args_cli.navigation_hz,
        "command_timeout_s": args_cli.command_timeout,
        "rsl_rl_version": importlib.metadata.version("rsl-rl-lib"),
        "save_step_log": args_cli.save_step_log,
    }

    step_log = gzip.open(args_cli.output_dir / "steps.jsonl.gz", "wt", encoding="utf-8") if args_cli.save_step_log else None
    try:
        with torch.inference_mode():
            results = run_tracking_tests(env, policy, policy_nn, control_dt, step_log)
            for seed in args_cli.seeds:
                results.extend(run_target_tests(env, policy, policy_nn, control_dt, seed, step_log))
            results.extend(run_state_tests())
            results.extend(add_symmetry_results(results))
            results.append({
                "group": "C",
                "test_id": "C_rgbd_regression",
                "blocking": False,
                "passed": None,
                "status": "not_run",
                "reason": "camera-free navigation/locomotion benchmark; run simulator/run.sh for the vision regression",
            })
    finally:
        if step_log is not None:
            step_log.close()
        env.close()
    return 0 if write_results(results, manifest) else 1


if __name__ == "__main__":
    try:
        exit_code = main()
    except BaseException:
        traceback.print_exc(file=sys.__stderr__)
        raise
    finally:
        simulation_app.close()
    raise SystemExit(exit_code)
