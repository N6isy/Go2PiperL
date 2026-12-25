# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Terrain wrappers used by composed robot_terrain_policy tasks."""

import copy

from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass

from custom_config import as_tuple, get_config_value
import robot_lab.tasks.manager_based.locomotion.velocity.mdp as mdp
from robot_lab.tasks.manager_based.locomotion.velocity.config.atec_sensors import (
    move_last_action_observation_to_end,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.humanoid.unitree_g1.rough_env_cfg import (
    UnitreeG1RoughEnvCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.humanoid.unitree_h1.rough_env_cfg import (
    UnitreeH1RoughEnvCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_a1.rough_env_cfg import (
    UnitreeA1RoughEnvCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_b2.rough_env_cfg import (
    UnitreeB2RoughEnvCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_b2_piper.rough_env_cfg import (
    UnitreeB2PiperRoughEnvCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.quadruped.unitree_go2.rough_env_cfg import (
    UnitreeGo2RoughEnvCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.wheeled.unitree_go2w.rough_env_cfg import (
    UnitreeGo2WRoughEnvCfg,
)

from .atec_commands import AtecTrainVelocityCommandCfg
from .atec_events import reset_root_state_atec_train
from .atec_terrains import ATEC_TASK_A_TERRAIN_CFG, ATEC_TASK_D_TERRAIN_CFG


def _terrain_cfg(path: str, default=None):
    return get_config_value(f"terrain.{path}", default)


def _terrain_tuple(path: str, default: tuple):
    return as_tuple(_terrain_cfg(path, default), default)


def _robot_root_height(env, fallback: float) -> float:
    init_state = getattr(env.scene.robot, "init_state", None)
    pos = getattr(init_state, "pos", None)
    if pos is None or len(pos) < 3:
        return float(fallback)
    return float(pos[2])


class AtecATerrainMixin:
    """Apply the ATEC-A course to an existing rough locomotion env."""

    def __post_init__(self):
        super().__post_init__()

        root_height = float(_terrain_cfg("reset.root_height", _robot_root_height(self, 0.78)))
        self.scene.terrain = copy.deepcopy(ATEC_TASK_A_TERRAIN_CFG)
        self.scene.terrain.max_init_terrain_level = 0
        self.scene.terrain.terrain_generator.curriculum = False
        self.sim.physics_material = self.scene.terrain.physics_material
        self.scene.robot = self.scene.robot.replace(
            init_state=self.scene.robot.init_state.replace(pos=(-1.0, 0.0, root_height))
        )

        terrain_generator = self.scene.terrain.terrain_generator
        block_size_x = float(terrain_generator.size[0])
        num_rows = int(terrain_generator.num_rows)

        if self.events.randomize_reset_base is not None:
            self.events.randomize_reset_base.func = reset_root_state_atec_train
            self.events.randomize_reset_base.params = {
                "asset_cfg": SceneEntityCfg("robot"),
                "mode": str(_terrain_cfg("reset.mode", "nearest")),
                "block_size": block_size_x,
                "num_rows": num_rows,
                "root_height": root_height,
                "center_y": float(_terrain_cfg("reset.center_y", 0.0)),
                "use_terrain_height": bool(_terrain_cfg("reset.use_terrain_height", True)),
                "boundary_height_mode": str(_terrain_cfg("reset.boundary_height_mode", "max")),
                "include_block_centers": bool(_terrain_cfg("reset.include_block_centers", True)),
                "include_boundaries": bool(_terrain_cfg("reset.include_boundaries", True)),
            }

        if self.terminations.terrain_out_of_bounds is not None:
            self.terminations.terrain_out_of_bounds.params["distance_buffer"] = float(
                _terrain_cfg("terminations.terrain_out_of_bounds.distance_buffer", 0.0)
            )

        forward_range = _terrain_tuple("commands.forward.lin_vel_x", (2.0, 4.0))
        random_x = as_tuple(
            _terrain_cfg("commands.random.lin_vel_x", None),
            _terrain_tuple("commands.ranges.lin_vel_x", (-2.0, 4.0)),
        )
        random_y = as_tuple(
            _terrain_cfg("commands.random.lin_vel_y", None),
            _terrain_tuple("commands.ranges.lin_vel_y", (-2.0, 2.0)),
        )
        random_yaw = as_tuple(
            _terrain_cfg("commands.random.ang_vel_z", None),
            _terrain_tuple("commands.ranges.ang_vel_z", (-1.5, 1.5)),
        )
        command_max = max(abs(v) for v in (*forward_range, *random_x, *random_y, *random_yaw))
        self.commands.base_velocity = AtecTrainVelocityCommandCfg(
            asset_name="robot",
            resampling_time_range=_terrain_tuple("commands.resampling_time_range", (20.0, 20.0)),
            rel_standing_envs=0.0,
            rel_heading_envs=0.0,
            heading_command=False,
            debug_vis=bool(_terrain_cfg("commands.debug_vis", True)),
            ranges=AtecTrainVelocityCommandCfg.Ranges(
                lin_vel_x=(-command_max, command_max),
                lin_vel_y=(-command_max, command_max),
                ang_vel_z=(-command_max, command_max),
                heading=None,
            ),
            forward_only_prob=float(_terrain_cfg("commands.forward_only_prob", 0.5)),
            forward_lin_vel_x=forward_range,
            random_lin_vel_x=random_x,
            random_lin_vel_y=random_y,
            random_ang_vel_z=random_yaw,
        )

        self.curriculum.terrain_levels = None
        self.curriculum.terrain_levels_his = None
        self.curriculum.command_levels_lin_vel = None
        self.curriculum.command_levels_ang_vel = None

        feet_air_time_variance = getattr(self.rewards, "feet_air_time_variance", None)
        if feet_air_time_variance is not None:
            feet_air_time_variance.params["sensor_cfg"].body_names = [self.foot_link_name]

        self.disable_zero_weight_rewards()


class AtecDTerrainMixin:
    """Apply the ATEC-D pit/platform course to an existing rough locomotion env."""

    task_d_root_height = 0.78

    def __post_init__(self):
        super().__post_init__()

        def cfg(path, default):
            return _terrain_cfg(path, default)

        def cfg_tuple(path, default):
            return as_tuple(cfg(path, default), default)

        curriculum_enabled = bool(cfg("curriculum.enabled", True))
        self.scene.terrain = copy.deepcopy(ATEC_TASK_D_TERRAIN_CFG)
        terrain_cfg = self.scene.terrain.terrain_generator
        pit_cfg = terrain_cfg.sub_terrains["pit_and_platform"]
        ditch_width_range = cfg_tuple("terrain.ditch_width_range", (0.0, 1.7))
        width_step = max(float(cfg("curriculum.width_step", 0.1)), 1.0e-6)
        width_span = max(float(ditch_width_range[1]) - float(ditch_width_range[0]), 0.0)
        num_rows = int(round(width_span / width_step)) + 1 if width_span > 0.0 else 1
        terrain_cfg.num_rows = int(cfg("curriculum.num_levels", num_rows))
        terrain_cfg.num_cols = int(cfg("terrain.num_cols", 1))
        terrain_cfg.size = cfg_tuple("terrain.size", terrain_cfg.size)
        terrain_cfg.use_cache = bool(cfg("terrain.use_cache", False))
        pit_cfg.pit_width_range = ditch_width_range
        pit_cfg.pit_depth = float(cfg("terrain.pit_depth", pit_cfg.pit_depth))
        pit_cfg.platform_height_range = cfg_tuple("terrain.platform_height_range", pit_cfg.platform_height_range)
        pit_cfg.border_width = float(cfg("terrain.border_width", pit_cfg.border_width))
        max_init_terrain_level = cfg("curriculum.max_init_terrain_level", 0 if curriculum_enabled else None)
        self.scene.terrain.max_init_terrain_level = (
            None if max_init_terrain_level is None else int(max_init_terrain_level)
        )
        self.scene.terrain.terrain_generator.curriculum = bool(cfg("terrain.generate_curriculum", True))
        self.sim.physics_material = self.scene.terrain.physics_material
        root_height = float(cfg("reset.root_height", _robot_root_height(self, self.task_d_root_height)))
        self.scene.robot = self.scene.robot.replace(
            init_state=self.scene.robot.init_state.replace(pos=(-3.0, 0.0, root_height))
        )

        if self.events.randomize_reset_base is not None:
            self.events.randomize_reset_base.func = mdp.task_d_reset_root_state
            self.events.randomize_reset_base.params = {
                "distance_to_near_edge_range": cfg_tuple("reset.spawn.distance_to_near_edge_range", (0.5, 2.5)),
                "y_margin": float(cfg("reset.spawn.y_margin", 1.0)),
                "z_range": cfg_tuple("reset.spawn.z_range", (0.0, 0.03)),
                "roll_range": cfg_tuple("reset.spawn.roll_range", (-0.05, 0.05)),
                "pitch_range": cfg_tuple("reset.spawn.pitch_range", (-0.05, 0.05)),
                "yaw_range": cfg_tuple("reset.spawn.yaw_range", (-0.1, 0.1)),
                "velocity_range": {
                    "x": cfg_tuple("reset.base_velocity_range.x", (-0.1, 0.1)),
                    "y": cfg_tuple("reset.base_velocity_range.y", (-0.1, 0.1)),
                    "z": cfg_tuple("reset.base_velocity_range.z", (0.0, 0.0)),
                    "roll": cfg_tuple("reset.base_velocity_range.roll", (-0.1, 0.1)),
                    "pitch": cfg_tuple("reset.base_velocity_range.pitch", (-0.1, 0.1)),
                    "yaw": cfg_tuple("reset.base_velocity_range.yaw", (-0.1, 0.1)),
                },
                "asset_cfg": SceneEntityCfg("robot"),
            }

        if bool(cfg("observations.task_d_state", True)):
            self.observations.critic.task_d_state = ObsTerm(func=mdp.task_d_state_obs, clip=(-100.0, 100.0), scale=1.0)
        if bool(cfg("observations.feet_contact", True)):
            self.observations.critic.task_d_feet_contact = ObsTerm(
                func=mdp.task_d_feet_contact_obs,
                params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=[self.foot_link_name])},
                clip=(0.0, 1.0),
                scale=1.0,
            )
        if bool(cfg("observations.feet_pos_b", True)):
            self.observations.critic.task_d_feet_pos_b = ObsTerm(
                func=mdp.task_d_feet_pos_b_obs,
                params={"asset_cfg": SceneEntityCfg("robot", body_names=[self.foot_link_name])},
                clip=(-5.0, 5.0),
                scale=1.0,
            )
        if bool(cfg("observations.feet_vel_b", True)):
            self.observations.critic.task_d_feet_vel_b = ObsTerm(
                func=mdp.task_d_feet_vel_b_obs,
                params={"asset_cfg": SceneEntityCfg("robot", body_names=[self.foot_link_name])},
                clip=(-10.0, 10.0),
                scale=0.2,
            )
        move_last_action_observation_to_end(self.observations.policy)
        move_last_action_observation_to_end(self.observations.critic)

        self.terminations.terrain_out_of_bounds = None
        self.terminations.ditch_failure = DoneTerm(
            func=mdp.TaskDDitchFailure,
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                "z_threshold": float(cfg("terminations.ditch_failure.z_threshold", 0.2)),
            },
        )
        self.terminations.cell_bounds_failure = DoneTerm(
            func=mdp.TaskDCellBoundsFailure,
            params={
                "asset_cfg": SceneEntityCfg("robot"),
                "x_range": cfg_tuple("terminations.cell_bounds.x_range", (-1.5, 10.0)),
                "y_range": cfg_tuple("terminations.cell_bounds.y_range", (-3.8, 3.8)),
            },
        )
        self.terminations.task_d_success = DoneTerm(
            func=mdp.TaskDSuccessTermination,
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                "margin": float(cfg("terminations.success.margin", 0.25)),
            },
        )
        if not bool(cfg("terminations.stuck.enabled", False)):
            self.terminations.stuck = None
        feet_air_time_variance = getattr(self.rewards, "feet_air_time_variance", None)
        if feet_air_time_variance is not None:
            feet_air_time_variance.params["sensor_cfg"].body_names = [self.foot_link_name]

        reward_cfg = cfg("rewards", {})

        def reward_weight(name, default):
            return float(reward_cfg.get(name, default))

        for name, default in (
            ("is_terminated", 0.0),
            ("lin_vel_z_l2", -1.0),
            ("ang_vel_xy_l2", -0.03),
            ("flat_orientation_l2", 0.0),
            ("joint_torques_l2", -1.0e-5),
            ("joint_vel_l2", 0.0),
            ("joint_acc_l2", -1.0e-7),
            ("joint_pos_limits", -5.0),
            ("joint_power", -1.0e-5),
            ("stand_still", -2.0),
            ("joint_pos_penalty", -0.5),
            ("action_rate_l2", -0.01),
            ("undesired_contacts", -1.0),
            ("contact_forces", -1.0e-4),
            ("track_lin_vel_xy_exp", 0.3),
            ("track_ang_vel_z_exp", 0.2),
            ("feet_air_time", 0.0),
            ("feet_contact_without_cmd", 0.1),
            ("feet_slide", 0.0),
            ("feet_height", 0.0),
            ("upward", 1.0),
        ):
            reward_term = getattr(self.rewards, name, None)
            if reward_term is not None:
                reward_term.weight = reward_weight(name, default)

        if self.rewards.track_lin_vel_xy_exp is not None:
            self.rewards.track_lin_vel_xy_exp.func = mdp.task_d_track_lin_vel_xy_jump_exp
            self.rewards.track_lin_vel_xy_exp.params = {
                "command_name": "base_velocity",
                "speed_std": float(reward_cfg.get("task_d_track_speed_std", 0.5)),
                "direction_std": float(reward_cfg.get("task_d_track_direction_std", 0.5)),
                "command_threshold": float(cfg("commands.command_threshold", 0.1)),
                "airborne_height_threshold": float(reward_cfg.get("task_d_airborne_height_threshold", 0.85)),
                "airborne_min_elapsed_s": float(reward_cfg.get("task_d_airborne_min_elapsed_s", 0.1)),
                "contact_threshold": float(reward_cfg.get("task_d_contact_threshold", 1.0)),
                "asset_cfg": SceneEntityCfg("robot"),
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=[self.foot_link_name]),
            }
        if self.rewards.lin_vel_z_l2 is not None:
            self.rewards.lin_vel_z_l2.func = mdp.task_d_lin_vel_z_l2_jump_aware
            self.rewards.lin_vel_z_l2.params = {
                "airborne_height_threshold": float(reward_cfg.get("task_d_airborne_height_threshold", 0.85)),
                "airborne_min_elapsed_s": float(reward_cfg.get("task_d_airborne_min_elapsed_s", 0.1)),
                "contact_threshold": float(reward_cfg.get("task_d_contact_threshold", 1.0)),
                "asset_cfg": SceneEntityCfg("robot"),
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=[self.foot_link_name]),
            }
        if self.rewards.ang_vel_xy_l2 is not None:
            self.rewards.ang_vel_xy_l2.func = mdp.task_d_ang_vel_xy_l2_jump_aware
            self.rewards.ang_vel_xy_l2.params = {
                "airborne_height_threshold": float(reward_cfg.get("task_d_airborne_height_threshold", 0.85)),
                "airborne_min_elapsed_s": float(reward_cfg.get("task_d_airborne_min_elapsed_s", 0.1)),
                "contact_threshold": float(reward_cfg.get("task_d_contact_threshold", 1.0)),
                "asset_cfg": SceneEntityCfg("robot"),
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=[self.foot_link_name]),
            }

        self.rewards.task_d_progress = RewTerm(
            func=mdp.TaskDProgressReward,
            weight=reward_weight("task_d_progress", 8.0),
            params={
                "command_name": "base_velocity",
                "command_threshold": float(cfg("commands.command_threshold", 0.1)),
                "max_delta": float(reward_cfg.get("task_d_progress_max_delta", 0.08)),
                "asset_cfg": SceneEntityCfg("robot"),
            },
        )
        self.rewards.task_d_max_height = RewTerm(
            func=mdp.TaskDMaxHeightReward,
            weight=reward_weight("task_d_max_height", 1.0),
            params={
                "height_threshold": float(reward_cfg.get("task_d_max_height_threshold", 0.85)),
                "min_elapsed_s": float(reward_cfg.get("task_d_airborne_min_elapsed_s", 0.1)),
                "command_name": "base_velocity",
                "command_threshold": float(cfg("commands.command_threshold", 0.1)),
                "asset_cfg": SceneEntityCfg("robot"),
            },
        )
        self.rewards.task_d_all_feet_airborne = RewTerm(
            func=mdp.TaskDAllFeetAirborneReward,
            weight=reward_weight("task_d_all_feet_airborne", 2.0),
            params={
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=[self.foot_link_name]),
                "threshold": float(reward_cfg.get("task_d_contact_threshold", 1.0)),
                "min_elapsed_s": float(reward_cfg.get("task_d_airborne_min_elapsed_s", 0.1)),
                "height_threshold": float(reward_cfg.get("task_d_airborne_height_threshold", 0.85)),
                "command_name": "base_velocity",
                "command_threshold": float(cfg("commands.command_threshold", 0.1)),
                "asset_cfg": SceneEntityCfg("robot"),
            },
        )
        self.rewards.task_d_far_side_contact = RewTerm(
            func=mdp.TaskDFarSideContactReward,
            weight=reward_weight("task_d_far_side_contact", 1.0),
            params={
                "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*"),
                "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                "threshold": float(reward_cfg.get("task_d_contact_threshold", 1.0)),
                "margin": float(reward_cfg.get("task_d_far_side_contact_margin", 0.0)),
                "command_name": "base_velocity",
                "command_threshold": float(cfg("commands.command_threshold", 0.1)),
            },
        )
        self.rewards.task_d_final_crossing = RewTerm(
            func=mdp.TaskDFinalCrossingReward,
            weight=reward_weight("task_d_final_crossing", 10.0),
            params={
                "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
                "margin": float(reward_cfg.get("task_d_final_crossing_margin", 0.25)),
                "command_name": "base_velocity",
                "command_threshold": float(cfg("commands.command_threshold", 0.1)),
            },
        )
        self.rewards.task_d_ditch_failure = RewTerm(
            func=mdp.task_d_ditch_failure_penalty,
            weight=reward_weight("task_d_ditch_failure", -3.0),
        )

        self.curriculum.terrain_levels = None
        num_levels = int(self.scene.terrain.terrain_generator.num_rows)
        self.curriculum.terrain_levels_his = None
        if curriculum_enabled:
            self.curriculum.terrain_levels = CurrTerm(
                func=mdp.task_d_pit_width_curriculum,
                params={
                    "failure_demote": bool(cfg("curriculum.failure_demote", True)),
                    "command_name": "base_velocity",
                    "command_threshold": float(cfg("commands.command_threshold", 0.1)),
                },
            )
        if curriculum_enabled and bool(cfg("curriculum.log_level_histogram", True)):
            self.curriculum.terrain_levels_his = CurrTerm(func=mdp.terrain_levels_his, params={"num_levels": num_levels})
        self.curriculum.command_levels_lin_vel = None
        self.curriculum.command_levels_ang_vel = None

        command_cfg = cfg("commands", {})
        self.commands.base_velocity = mdp.TaskDVelocityCommandCfg(
            asset_name="robot",
            resampling_time_range=as_tuple(command_cfg.get("resampling_time_range"), (20.0, 20.0)),
            rel_standing_envs=0.0,
            rel_heading_envs=float(command_cfg.get("rel_heading_envs", 1.0)),
            heading_command=bool(command_cfg.get("heading_command", True)),
            heading_control_stiffness=float(command_cfg.get("heading_control_stiffness", 0.5)),
            debug_vis=bool(command_cfg.get("debug_vis", True)),
            ranges=mdp.TaskDVelocityCommandCfg.Ranges(
                lin_vel_x=as_tuple(command_cfg.get("walking_lin_vel_x"), (0.6, 1.4)),
                lin_vel_y=as_tuple(command_cfg.get("walking_lin_vel_y"), (-0.12, 0.12)),
                ang_vel_z=as_tuple(command_cfg.get("walking_ang_vel_z"), (-0.05, 0.05)),
                heading=as_tuple(command_cfg.get("walking_heading"), (-0.1, 0.1)),
            ),
            standing_probability=float(command_cfg.get("standing_probability", 0.1)),
            walking_lin_vel_x=as_tuple(command_cfg.get("walking_lin_vel_x"), (0.6, 1.4)),
            walking_lin_vel_y=as_tuple(command_cfg.get("walking_lin_vel_y"), (-0.12, 0.12)),
            walking_ang_vel_z=as_tuple(command_cfg.get("walking_ang_vel_z"), (-0.05, 0.05)),
            walking_heading=as_tuple(command_cfg.get("walking_heading"), (-0.1, 0.1)),
            crossing_speed=as_tuple(command_cfg.get("crossing_speed"), (0.6, 1.4)),
            crossing_target_x_margin=float(command_cfg.get("crossing_target_x_margin", 0.5)),
            crossing_target_y_offset=as_tuple(command_cfg.get("crossing_target_y_offset"), (-0.25, 0.25)),
            small_command_threshold=float(command_cfg.get("small_command_threshold", 0.0)),
            restrict_pits=False,
        )

        self.episode_length_s = float(cfg("episode_length_s", 20.0))
        self.disable_zero_weight_rewards()

        self.viewer.origin_type = "world"
        self.viewer.eye = cfg_tuple("viewer.eye", (-10.0, 8.0, 8.0))
        self.viewer.lookat = cfg_tuple("viewer.lookat", (-1.0, 0.0, 0.8))


_BASE_ROBOT_CLASSES = {
    "UnitreeA1": UnitreeA1RoughEnvCfg,
    "UnitreeB2": UnitreeB2RoughEnvCfg,
    "UnitreeGo2": UnitreeGo2RoughEnvCfg,
    "UnitreeG1": UnitreeG1RoughEnvCfg,
    "UnitreeH1": UnitreeH1RoughEnvCfg,
    "UnitreeGo2W": UnitreeGo2WRoughEnvCfg,
    "UnitreeB2Piper": UnitreeB2PiperRoughEnvCfg,
}


for _robot_name, _base_cls in _BASE_ROBOT_CLASSES.items():
    globals()[f"{_robot_name}AtecAEnvCfg"] = configclass(
        type(f"{_robot_name}AtecAEnvCfg", (AtecATerrainMixin, _base_cls), {"__module__": __name__})
    )
    globals()[f"{_robot_name}AtecDEnvCfg"] = configclass(
        type(f"{_robot_name}AtecDEnvCfg", (AtecDTerrainMixin, _base_cls), {"__module__": __name__})
    )
