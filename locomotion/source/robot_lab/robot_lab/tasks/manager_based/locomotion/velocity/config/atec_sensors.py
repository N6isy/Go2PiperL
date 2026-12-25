# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Optional ATEC-compatible exteroceptive sensors for RobotLab velocity tasks."""

from __future__ import annotations

import isaaclab.sim as sim_utils
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.sensors import CameraCfg, RayCasterCfg, patterns
from isaaclab.utils import configclass

import robot_lab.tasks.manager_based.locomotion.velocity.mdp as mdp

try:
    from custom_config import get_config_value
except ModuleNotFoundError:

    def get_config_value(path, default=None):
        return default


ATEC_LIDAR_SCAN_DIM = 16 * 360


def move_last_action_observation_to_end(obs_group):
    """Keep ``last_action`` as the final concatenated observation term."""

    if not hasattr(obs_group, "actions"):
        return
    actions = getattr(obs_group, "actions")
    delattr(obs_group, "actions")
    setattr(obs_group, "actions", actions)


def move_height_scan_before_last_action(obs_group):
    """Place height scan after existing observations and immediately before last action."""

    if not hasattr(obs_group, "height_scan") or getattr(obs_group, "height_scan") is None:
        return
    height_scan = getattr(obs_group, "height_scan")
    delattr(obs_group, "height_scan")
    setattr(obs_group, "height_scan", height_scan)
    move_last_action_observation_to_end(obs_group)


@configclass
class AtecImageObservationsCfg(ObsGroup):
    """ATEC image observation group with per-camera RGBD terms."""

    head_rgb = ObsTerm(
        func=mdp.image,
        params={"sensor_cfg": SceneEntityCfg("head_camera"), "data_type": "rgb", "normalize": False},
    )
    head_depth = ObsTerm(
        func=mdp.image,
        params={"sensor_cfg": SceneEntityCfg("head_camera"), "data_type": "depth"},
    )
    ee_rgb = ObsTerm(
        func=mdp.image,
        params={"sensor_cfg": SceneEntityCfg("ee_camera"), "data_type": "rgb", "normalize": False},
    )
    ee_depth = ObsTerm(
        func=mdp.image,
        params={"sensor_cfg": SceneEntityCfg("ee_camera"), "data_type": "depth"},
    )
    ee_dual_rgb = ObsTerm(
        func=mdp.image,
        params={"sensor_cfg": SceneEntityCfg("ee_dual_camera"), "data_type": "rgb", "normalize": False},
    )
    ee_dual_depth = ObsTerm(
        func=mdp.image,
        params={"sensor_cfg": SceneEntityCfg("ee_dual_camera"), "data_type": "depth"},
    )

    def __post_init__(self):
        self.enable_corruption = False
        self.concatenate_terms = False


def make_atec_height_scanner(prim_path: str, mesh_prim_paths=None):
    """Create the ATEC task-base 16-channel 360-degree lidar sensor."""

    if mesh_prim_paths is None:
        mesh_prim_paths = ["/World/ground"]
    return RayCasterCfg(
        prim_path=prim_path,
        update_period=0.1,
        pattern_cfg=patterns.LidarPatternCfg(
            vertical_fov_range=(-20.0, 20.0),
            horizontal_fov_range=(-180.0, 180.0),
            horizontal_res=1.0,
            channels=16,
        ),
        max_distance=10.0,
        debug_vis=False,
        mesh_prim_paths=mesh_prim_paths,
    )


def apply_atec_height_scan(env_cfg, base_link_name: str, policy: bool = True, critic: bool = True):
    """Install the ATEC lidar with the finite height-scan preprocessing used for policy training."""

    base_path = "{ENV_REGEX_NS}/Robot"
    env_cfg.scene.height_scanner = make_atec_height_scanner(base_path + "/" + base_link_name)
    if policy:
        env_cfg.observations.policy.height_scan = ObsTerm(
            func=mdp.height_scan,
            params={"sensor_cfg": SceneEntityCfg("height_scanner")},
            clip=(-1.0, 1.0),
            scale=1.0,
        )
        move_height_scan_before_last_action(env_cfg.observations.policy)
    else:
        env_cfg.observations.policy.height_scan = None
    if critic:
        env_cfg.observations.critic.height_scan = ObsTerm(
            func=mdp.height_scan,
            params={"sensor_cfg": SceneEntityCfg("height_scanner")},
            clip=(-1.0, 1.0),
            scale=1.0,
        )
        move_height_scan_before_last_action(env_cfg.observations.critic)
    else:
        env_cfg.observations.critic.height_scan = None


def make_atec_head_camera(prim_path: str):
    return CameraCfg(
        prim_path=prim_path,
        update_period=0.1,
        height=480,
        width=640,
        data_types=["rgb", "depth"],
        spawn=sim_utils.PinholeCameraCfg(
            focal_length=24.0,
            focus_distance=400.0,
            horizontal_aperture=20.955,
            clipping_range=(0.05, 50.0),
        ),
        offset=CameraCfg.OffsetCfg(
            pos=(0.4216099977493286, 0.02500000037252903, 0.06185099855065346),
            rot=(0.9659258262890683, 0.0, 0.25881904510252074, 0.0),
            convention="world",
        ),
    )


def make_atec_ee_camera(prim_path: str):
    return CameraCfg(
        prim_path=prim_path,
        update_period=0.1,
        height=480,
        width=640,
        data_types=["rgb", "depth"],
        spawn=sim_utils.PinholeCameraCfg(
            focal_length=15.0,
            horizontal_aperture=20.955,
            clipping_range=(0.05, 50.0),
        ),
        offset=CameraCfg.OffsetCfg(
            pos=(-0.05, 0.0, 0.06),
            rot=(0.7071067811865476, 0.0, 0.0, -0.7071067811865475),
            convention="ros",
        ),
    )


def apply_optional_atec_sensors(env_cfg, base_link_name: str, ee_link_name: str = "gripper_base"):
    """Enable ATEC-compatible sensors based on YAML flags.

    Defaults are all disabled. Enabling height scan replaces the RobotLab grid scanner used by
    policy/critic height_scan terms with ATEC's lidar-style scan.
    """

    enable_height_scan = bool(get_config_value("robot.observations.atec_height_scan.enabled", False))
    enable_height_policy = bool(
        get_config_value("robot.observations.atec_height_scan.policy", enable_height_scan)
    )
    enable_height_critic = bool(
        get_config_value("robot.observations.atec_height_scan.critic", enable_height_scan)
    )
    enable_rgbd = bool(get_config_value("robot.observations.atec_rgbd.enabled", False))

    if enable_height_scan:
        apply_atec_height_scan(
            env_cfg,
            base_link_name,
            policy=enable_height_policy,
            critic=enable_height_critic,
        )

    if not enable_rgbd:
        return

    base_path = "{ENV_REGEX_NS}/Robot"
    env_cfg.scene.head_camera = make_atec_head_camera(base_path + "/" + base_link_name + "/head_camera")
    env_cfg.scene.ee_camera = make_atec_ee_camera(base_path + "/" + ee_link_name + "/ee_camera")
    env_cfg.scene.ee_dual_camera = make_atec_ee_camera(base_path + "/" + ee_link_name + "/ee_dual_camera")
    env_cfg.observations.image = AtecImageObservationsCfg()
