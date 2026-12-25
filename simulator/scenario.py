"""ATEC Task-B-inspired Go2 RGB-D scene configuration."""

from __future__ import annotations

import math
import random
from dataclasses import asdict, dataclass
from pathlib import Path


TRASH_CLASSES = ("bowl", "yellow_cube", "zucchini")


@dataclass(frozen=True, slots=True)
class TrashPlacement:
    name: str
    class_name: str
    position: tuple[float, float, float]
    rotation: tuple[float, float, float, float]


def make_random_layout(count: int, seed: int) -> list[TrashPlacement]:
    """Place visible-scale trash randomly around the Go2 start position."""
    if count < 1:
        raise ValueError("trash count must be positive")

    rng = random.Random(seed)
    classes = list(TRASH_CLASSES[: min(count, len(TRASH_CLASSES))])
    classes.extend(rng.choice(TRASH_CLASSES) for _ in range(count - len(classes)))
    rng.shuffle(classes)

    xy_positions: list[tuple[float, float]] = []
    placements: list[TrashPlacement] = []
    for index, class_name in enumerate(classes):
        for _ in range(200):
            radius = rng.uniform(1.2, 3.2)
            angle = rng.uniform(-math.pi, math.pi)
            x = radius * math.cos(angle)
            y = radius * math.sin(angle)
            if all(math.hypot(x - px, y - py) >= 0.45 for px, py in xy_positions):
                xy_positions.append((x, y))
                break
        else:
            raise RuntimeError("Could not sample non-overlapping trash positions")

        yaw = rng.uniform(-math.pi, math.pi)
        placements.append(
            TrashPlacement(
                name=f"trash_{index:02d}",
                class_name=class_name,
                position=(x, y, 0.02),
                rotation=(math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)),
            )
        )

    return placements


def layout_to_json(layout: list[TrashPlacement]) -> list[dict[str, object]]:
    return [asdict(item) for item in layout]


def configure_scene(
    env_cfg,
    usd_assets: dict[str, str],
    layout: list[TrashPlacement],
    *,
    max_steps: int,
):
    """Apply the smallest scene-only changes to an existing Go2 policy env."""
    import isaaclab.sim as sim_utils
    from isaaclab.assets import RigidObjectCfg
    from isaaclab.sensors import CameraCfg

    env_cfg.scene.num_envs = 1
    env_cfg.scene.env_spacing = 0.0

    # Keep the locomotion task and policy observations intact, but replace the
    # training terrain with the flat Task-B workspace.
    env_cfg.scene.terrain.terrain_type = "plane"
    env_cfg.scene.terrain.terrain_generator = None
    env_cfg.scene.terrain.max_init_terrain_level = None
    env_cfg.scene.terrain.physics_material.restitution = 0.0
    env_cfg.scene.robot = env_cfg.scene.robot.replace(
        init_state=env_cfg.scene.robot.init_state.replace(
            pos=(0.0, 0.0, 0.4),
            rot=(1.0, 0.0, 0.0, 0.0),
        )
    )

    # Disable play-time disturbances and base-pose randomization. Joint reset is
    # retained because it places Go2 in its normal standing configuration.
    for event_name in (
        "randomize_apply_external_force_torque",
        "randomize_reset_base",
        "randomize_push_robot",
        "push_robot",
    ):
        if hasattr(env_cfg.events, event_name):
            setattr(env_cfg.events, event_name, None)
    env_cfg.observations.policy.enable_corruption = False
    for curriculum_name in ("terrain_levels", "terrain_levels_his"):
        if hasattr(env_cfg.curriculum, curriculum_name):
            setattr(env_cfg.curriculum, curriculum_name, None)

    # The standalone runner owns the episode length and intentionally has no
    # Task-B score, success termination, or object-removal behavior.
    env_cfg.episode_length_s = max(
        float(max_steps) * float(env_cfg.decimation) * float(env_cfg.sim.dt) + 1.0,
        10.0,
    )
    for termination_name in ("time_out", "terrain_out_of_bounds"):
        if hasattr(env_cfg.terminations, termination_name):
            setattr(env_cfg.terminations, termination_name, None)

    setattr(
        env_cfg.scene,
        "front_rgbd",
        CameraCfg(
            prim_path="{ENV_REGEX_NS}/Robot/base/front_rgbd",
            update_period=0.0,
            height=480,
            width=640,
            data_types=["rgb", "distance_to_image_plane"],
            depth_clipping_behavior="max",
            spawn=sim_utils.PinholeCameraCfg(
                focal_length=2.80,
                horizontal_aperture=3.90,
                focus_distance=400.0,
                clipping_range=(0.15, 10.0),
            ),
            offset=CameraCfg.OffsetCfg(
                pos=(0.32, 0.0, 0.10),
                # About 10 degrees downward from the Go2 forward axis.
                rot=(0.9961947, 0.0, 0.0871557, 0.0),
                convention="world",
            ),
        ),
    )

    for item in layout:
        setattr(
            env_cfg.scene,
            item.name,
            RigidObjectCfg(
                # RigidObject spawning requires every parent prim to already
                # exist. The environment namespace exists; a separate Trash
                # Xform does not, so spawn each object directly beneath it.
                prim_path=f"{{ENV_REGEX_NS}}/{item.name}",
                spawn=sim_utils.UsdFileCfg(
                    usd_path=str(Path(usd_assets[item.class_name]).resolve()),
                    semantic_tags=[("class", item.class_name)],
                ),
                init_state=RigidObjectCfg.InitialStateCfg(
                    pos=item.position,
                    rot=item.rotation,
                ),
            ),
        )

    env_cfg.commands.base_velocity.debug_vis = False
    env_cfg.commands.base_velocity.heading_command = False
    env_cfg.commands.base_velocity.rel_heading_envs = 0.0
    env_cfg.commands.base_velocity.rel_standing_envs = 0.0
    env_cfg.commands.base_velocity.resampling_time_range = (1.0e9, 1.0e9)
    if hasattr(env_cfg.commands.base_velocity, "restrict_pits"):
        env_cfg.commands.base_velocity.restrict_pits = False
    env_cfg.viewer.eye = (6.0, -6.0, 5.0)
    env_cfg.viewer.lookat = (0.0, 0.0, 0.0)
    env_cfg.viewer.resolution = (1280, 720)
    return env_cfg


def configure_benchmark_scene(env_cfg, *, num_envs: int, max_steps: int):
    """Configure a camera-free vectorized flat scene for nav/locomotion tests."""
    if num_envs < 1 or max_steps < 1:
        raise ValueError("num_envs and max_steps must be positive")

    env_cfg.scene.num_envs = int(num_envs)
    env_cfg.scene.env_spacing = 7.0
    env_cfg.scene.terrain.terrain_type = "plane"
    env_cfg.scene.terrain.terrain_generator = None
    env_cfg.scene.terrain.max_init_terrain_level = None
    env_cfg.scene.terrain.physics_material.restitution = 0.0
    env_cfg.scene.robot = env_cfg.scene.robot.replace(
        init_state=env_cfg.scene.robot.init_state.replace(
            pos=(0.0, 0.0, 0.4),
            rot=(1.0, 0.0, 0.0, 0.0),
        )
    )

    # Evaluate the checkpoint itself, not training-time domain randomization.
    for event_name in (
        "randomize_rigid_body_material",
        "randomize_rigid_body_mass_base",
        "randomize_rigid_body_mass_others",
        "randomize_com_positions",
        "randomize_apply_external_force_torque",
        "randomize_actuator_gains",
        "randomize_reset_base",
        "randomize_push_robot",
        "push_robot",
    ):
        if hasattr(env_cfg.events, event_name):
            setattr(env_cfg.events, event_name, None)

    env_cfg.observations.policy.enable_corruption = False
    for curriculum_name in (
        "terrain_levels",
        "terrain_levels_his",
        "command_levels_lin_vel",
        "command_levels_ang_vel",
    ):
        if hasattr(env_cfg.curriculum, curriculum_name):
            setattr(env_cfg.curriculum, curriculum_name, None)

    env_cfg.episode_length_s = max(
        float(max_steps) * float(env_cfg.decimation) * float(env_cfg.sim.dt) + 1.0,
        10.0,
    )
    for termination_name in ("time_out", "terrain_out_of_bounds", "illegal_contact", "stuck"):
        if hasattr(env_cfg.terminations, termination_name):
            setattr(env_cfg.terminations, termination_name, None)

    env_cfg.commands.base_velocity.debug_vis = False
    env_cfg.commands.base_velocity.heading_command = False
    env_cfg.commands.base_velocity.rel_heading_envs = 0.0
    env_cfg.commands.base_velocity.rel_standing_envs = 0.0
    env_cfg.commands.base_velocity.resampling_time_range = (1.0e9, 1.0e9)
    if hasattr(env_cfg.commands.base_velocity, "restrict_pits"):
        env_cfg.commands.base_velocity.restrict_pits = False
    env_cfg.viewer.eye = (8.0, -8.0, 7.0)
    env_cfg.viewer.lookat = (0.0, 0.0, 0.0)
    return env_cfg
