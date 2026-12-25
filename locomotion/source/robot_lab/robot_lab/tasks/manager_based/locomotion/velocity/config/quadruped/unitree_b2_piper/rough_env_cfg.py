# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass

import robot_lab.tasks.manager_based.locomotion.velocity.mdp as mdp
from robot_lab.tasks.manager_based.locomotion.velocity.velocity_env_cfg import (
    ActionsCfg,
    EventCfg,
    LocomotionVelocityRoughEnvCfg,
    RewardsCfg,
)
from robot_lab.tasks.manager_based.locomotion.velocity.config.atec_sensors import apply_optional_atec_sensors

try:
    from custom_config import as_tuple, get_config_value
except ModuleNotFoundError:
    def get_config_value(path, default=None):
        return default

    def as_tuple(value, default):
        if isinstance(value, list):
            return tuple(value)
        if isinstance(value, tuple):
            return value
        return default

##
# Pre-defined configs
##
from robot_lab.assets.unitree import UNITREE_B2_PIPER_CFG  # isort: skip


@configclass
class UnitreeB2PiperActionsCfg(ActionsCfg):
    """Action specifications for the MDP."""

    joint_pos = mdp.JointPositionActionCfg(
        asset_name="robot", joint_names=[""], scale=0.25, use_default_offset=True, clip=None, preserve_order=True
    )

@configclass
class UnitreeB2PiperEventsCfg(EventCfg):
    """Event specifications for the MDP."""

    reset_arm_joints = EventTerm(
        func=mdp.reset_arm_joints,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=[]),
            "position_range": (-1.5, 1.5),
            "velocity_range": (0.0, 0.0),
        },
    )


@configclass
class UnitreeB2PiperRoughEnvCfg(LocomotionVelocityRoughEnvCfg):
    actions: UnitreeB2PiperActionsCfg = UnitreeB2PiperActionsCfg()
    rewards: RewardsCfg = RewardsCfg()
    events: UnitreeB2PiperEventsCfg = UnitreeB2PiperEventsCfg()

    base_link_name = "base_link"
    foot_link_name = ".*_foot"

    # fmt: off
    leg_joint_names = [
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    ]
    arm_joint_names = [
        "arm_joint1", "arm_joint2", "arm_joint3", "arm_joint4",
        "arm_joint5", "arm_joint6", "arm_joint7", "arm_joint8",
    ]
    joint_names = leg_joint_names + arm_joint_names
    # fmt: on

    def __post_init__(self):
        # post init of parent
        super().__post_init__()
        def robot_cfg(path, default):
            return get_config_value(f"robot.{path}", default)

        def terrain_cfg(path, default):
            return get_config_value(f"terrain.{path}", default)

        def train_cfg(path, default):
            return get_config_value(f"train.{path}", default)

        def robot_tuple(path, default):
            return as_tuple(robot_cfg(path, default), default)

        def terrain_tuple(path, default):
            return as_tuple(terrain_cfg(path, default), default)

        def terrain_section(path):
            value = terrain_cfg(path, {})
            return value if isinstance(value, dict) else {}

        # ------------------------------Sence------------------------------
        self.scene.robot = UNITREE_B2_PIPER_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
        self.scene.height_scanner.prim_path = "{ENV_REGEX_NS}/Robot/" + self.base_link_name
        self.scene.height_scanner_base.prim_path = "{ENV_REGEX_NS}/Robot/" + self.base_link_name

        # Adjust terrain type proportions and block size (deepcopy to avoid mutating the shared config).
        import copy
        tg = copy.deepcopy(self.scene.terrain.terrain_generator)
        tg.size = terrain_tuple("generator.block_size", (20.0, 20.0))
        for terrain_name, proportion in terrain_section("generator.proportions").items():
            if terrain_name in tg.sub_terrains:
                tg.sub_terrains[terrain_name].proportion = float(proportion)
        tg.curriculum = bool(terrain_cfg("curriculum.enabled", True))
        self.scene.terrain.terrain_generator = tg
        # Keep sufficient PhysX capacity for large vectorized Piper training jobs.
        self.sim.physx.gpu_collision_stack_size = int(train_cfg("sim.physx.gpu_collision_stack_size", 2**28))
        self.sim.physx.gpu_heap_capacity = int(train_cfg("sim.physx.gpu_heap_capacity", 2**28))
        self.sim.physx.gpu_max_rigid_patch_count = int(train_cfg("sim.physx.gpu_max_rigid_patch_count", 2**20))

        # ------------------------------Observations------------------------------
        self.observations.policy.base_lin_vel.scale = float(robot_cfg("observations.base_lin_vel_scale", 2.0))
        self.observations.policy.base_ang_vel.scale = float(robot_cfg("observations.base_ang_vel_scale", 0.25))
        self.observations.policy.joint_pos.scale = float(robot_cfg("observations.joint_pos_scale", 1.0))
        self.observations.policy.joint_vel.scale = float(robot_cfg("observations.joint_vel_scale", 0.05))
        # Asymmetric critic: policy gets no height_scan, critic keeps privileged terrain info
        if not bool(robot_cfg("observations.policy_height_scan", False)):
            self.observations.policy.height_scan = None

        self.observations.policy.joint_pos.params["asset_cfg"].joint_names = self.joint_names
        self.observations.policy.joint_vel.params["asset_cfg"].joint_names = self.joint_names
        self.observations.critic.joint_pos.params["asset_cfg"].joint_names = self.joint_names
        self.observations.critic.joint_vel.params["asset_cfg"].joint_names = self.joint_names
        apply_optional_atec_sensors(self, self.base_link_name)

        # ------------------------------Actions------------------------------
        # reduce action scale (leg joints only, arm joints locked via PD)
        self.actions.joint_pos.scale = {
            ".*_hip_joint": float(robot_cfg("actions.leg_position_scale.hip", 0.125)),
            "^(?!.*_hip_joint).*": float(robot_cfg("actions.leg_position_scale.non_hip", 0.25)),
        }
        # Keep raw policy actions in a physically sane range.
        self.actions.joint_pos.clip = {".*": robot_tuple("actions.raw_clip.leg", (-4.0, 4.0))}
        self.actions.joint_pos.joint_names = self.leg_joint_names

        # ------------------------------Events------------------------------
        # Randomize arm joints each reset and lock via PD (not in action space).
        self.events.reset_arm_joints.params["asset_cfg"].joint_names = self.arm_joint_names
        self.events.reset_arm_joints.params["position_range"] = robot_tuple(
            "reset.arm_joint_position_range", (-1.5, 1.5)
        )
        self.events.reset_arm_joints.params["velocity_range"] = robot_tuple(
            "reset.arm_joint_velocity_range", (0.0, 0.0)
        )
        # Disable the base randomize_reset_joints which would overwrite arm positions
        # with default values (it does scale-by-1.0 on ALL joints including arms).
        if bool(robot_cfg("reset.disable_default_reset_joints", True)):
            self.events.randomize_reset_joints = None
        self.events.randomize_reset_base.params = {
            "pose_range": {
                "x": terrain_tuple("reset.base_pose_range.x", (-0.5, 0.5)),
                "y": terrain_tuple("reset.base_pose_range.y", (-0.5, 0.5)),
                # Keep locomotion resets near upright. Large roll/pitch drops create
                # many fallen episodes and train recovery more than velocity tracking.
                "z": terrain_tuple("reset.base_pose_range.z", (0.0, 0.05)),
                "roll": terrain_tuple("reset.base_pose_range.roll", (-0.10, 0.10)),
                "pitch": terrain_tuple("reset.base_pose_range.pitch", (-0.10, 0.10)),
                "yaw": terrain_tuple("reset.base_pose_range.yaw", (-3.14, 3.14)),
            },
            "velocity_range": {
                "x": terrain_tuple("reset.base_velocity_range.x", (-0.2, 0.2)),
                "y": terrain_tuple("reset.base_velocity_range.y", (-0.2, 0.2)),
                "z": terrain_tuple("reset.base_velocity_range.z", (0.0, 0.0)),
                "roll": terrain_tuple("reset.base_velocity_range.roll", (-0.1, 0.1)),
                "pitch": terrain_tuple("reset.base_velocity_range.pitch", (-0.1, 0.1)),
                "yaw": terrain_tuple("reset.base_velocity_range.yaw", (-0.2, 0.2)),
            },
        }
        self.events.randomize_rigid_body_mass_base.params["asset_cfg"].body_names = [self.base_link_name]
        self.events.randomize_rigid_body_mass_others.params["asset_cfg"].body_names = [
            f"^(?!.*{self.base_link_name}).*"
        ]
        self.events.randomize_com_positions.params["asset_cfg"].body_names = [self.base_link_name]
        self.events.randomize_apply_external_force_torque.params["asset_cfg"].body_names = [self.base_link_name]
        self.events.randomize_rigid_body_mass_base.params["mass_distribution_params"] = robot_tuple(
            "domain_randomization.base_mass_add_range", (-1.0, 3.0)
        )
        self.events.randomize_rigid_body_mass_others.params["mass_distribution_params"] = robot_tuple(
            "domain_randomization.other_body_mass_scale_range", (0.7, 1.3)
        )
        self.events.randomize_apply_external_force_torque.params["force_range"] = robot_tuple(
            "domain_randomization.external_force_range", (-30.0, 30.0)
        )
        self.events.randomize_apply_external_force_torque.params["torque_range"] = robot_tuple(
            "domain_randomization.external_torque_range", (-10.0, 10.0)
        )

        # ------------------------------Rewards------------------------------
        reward_cfg = terrain_section("rewards")

        def reward_weight(name, default):
            return float(reward_cfg.get(name, default))

        # General
        self.rewards.is_terminated.weight = reward_weight("is_terminated", 0.0)

        # Root penalties
        self.rewards.lin_vel_z_l2.weight = reward_weight("lin_vel_z_l2", -2.0)
        self.rewards.ang_vel_xy_l2.weight = reward_weight("ang_vel_xy_l2", -0.05)
        self.rewards.flat_orientation_l2.weight = reward_weight("flat_orientation_l2", 0.0)
        self.rewards.base_height_l2.weight = reward_weight("base_height_l2", 0.0)
        self.rewards.base_height_l2.params["target_height"] = float(reward_cfg.get("base_height_target", 0.60))
        self.rewards.base_height_l2.params["asset_cfg"].body_names = [self.base_link_name]
        self.rewards.body_lin_acc_l2.weight = reward_weight("body_lin_acc_l2", 0.0)
        self.rewards.body_lin_acc_l2.params["asset_cfg"].body_names = [self.base_link_name]

        # Joint penalties
        self.rewards.joint_torques_l2.weight = reward_weight("joint_torques_l2", -1e-5)
        self.rewards.joint_torques_l2.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.joint_vel_l2.weight = reward_weight("joint_vel_l2", 0.0)
        self.rewards.joint_vel_l2.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.joint_acc_l2.weight = reward_weight("joint_acc_l2", -1e-7)
        self.rewards.joint_acc_l2.params["asset_cfg"].joint_names = self.leg_joint_names
        # self.rewards.create_joint_deviation_l1_rewterm("joint_deviation_hip_l1", -0.2, [".*_hip_joint"])
        self.rewards.joint_pos_limits.weight = reward_weight("joint_pos_limits", -5.0)
        self.rewards.joint_pos_limits.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.joint_vel_limits.weight = reward_weight("joint_vel_limits", 0.0)
        self.rewards.joint_vel_limits.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.joint_power.weight = reward_weight("joint_power", -1e-5)
        self.rewards.joint_power.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.stand_still.weight = reward_weight("stand_still", -2.0)
        self.rewards.stand_still.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.stuck_penalty.weight = reward_weight("stuck_penalty", -1.0)
        self.rewards.stuck_penalty.params["command_threshold"] = float(
            reward_cfg.get("stuck_command_threshold", 1.0)
        )
        self.rewards.stuck_penalty.params["velocity_threshold"] = float(
            reward_cfg.get("stuck_velocity_threshold", 0.2)
        )
        self.rewards.stuck_penalty.params["delay_s"] = float(reward_cfg.get("stuck_duration_s", 5.0))
        self.rewards.joint_pos_penalty.weight = reward_weight("joint_pos_penalty", -1.0)
        self.rewards.joint_pos_penalty.params["asset_cfg"].joint_names = self.leg_joint_names
        self.rewards.wheel_vel_penalty = None
        self.rewards.joint_mirror.weight = reward_weight("joint_mirror", -0.05)
        self.rewards.joint_mirror.params["mirror_joints"] = [
            ["FR_(hip|thigh|calf).*", "RL_(hip|thigh|calf).*"],
            ["FL_(hip|thigh|calf).*", "RR_(hip|thigh|calf).*"],
        ]

        # Action penalties
        self.rewards.action_rate_l2.weight = reward_weight("action_rate_l2", -0.01)

        # Contact sensor
        self.rewards.undesired_contacts.weight = reward_weight("undesired_contacts", -1.0)
        self.rewards.undesired_contacts.params["sensor_cfg"].body_names = [f"^(?!.*{self.foot_link_name}).*"]
        self.rewards.contact_forces.weight = reward_weight("contact_forces", -1.5e-4)
        self.rewards.contact_forces.params["sensor_cfg"].body_names = [self.foot_link_name]

        # Velocity-tracking rewards
        self.rewards.track_lin_vel_xy_exp.weight = reward_weight("track_lin_vel_xy_exp", 4.0)
        self.rewards.track_ang_vel_z_exp.weight = reward_weight("track_ang_vel_z_exp", 2.0)

        # Others
        self.rewards.feet_air_time.weight = reward_weight("feet_air_time", 0.0)
        self.rewards.feet_air_time.params["threshold"] = float(reward_cfg.get("feet_air_time_threshold", 0.5))
        self.rewards.feet_air_time.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_contact.weight = reward_weight("feet_contact", 0.0)
        self.rewards.feet_contact.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_contact_without_cmd.weight = reward_weight("feet_contact_without_cmd", 0.1)
        self.rewards.feet_contact_without_cmd.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_stumble.weight = reward_weight("feet_stumble", 0.0)
        self.rewards.feet_stumble.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_slide.weight = reward_weight("feet_slide", 0.0)
        self.rewards.feet_slide.params["sensor_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_slide.params["asset_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_height.weight = reward_weight("feet_height", 0.0)
        self.rewards.feet_height.params["target_height"] = float(reward_cfg.get("feet_height_target", 0.1))
        self.rewards.feet_height.params["asset_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_height_body.weight = reward_weight("feet_height_body", 0.0)
        self.rewards.feet_height_body.params["target_height"] = float(reward_cfg.get("feet_height_body_target", -0.4))
        self.rewards.feet_height_body.params["asset_cfg"].body_names = [self.foot_link_name]
        self.rewards.feet_gait.weight = reward_weight("feet_gait", 0.0)
        self.rewards.feet_gait.params["synced_feet_pair_names"] = (("FL_foot", "RR_foot"), ("FR_foot", "RL_foot"))
        self.rewards.upward.weight = reward_weight("upward", 3.0)

        # If the weight of rewards is 0, set rewards to None
        if self.__class__.__name__ == "UnitreeB2PiperRoughEnvCfg":
            self.disable_zero_weight_rewards()

        # ------------------------------Terminations------------------------------
        # self.terminations.illegal_contact.params["sensor_cfg"].body_names = [self.base_link_name, ".*_hip"]
        self.terminations.illegal_contact = None
        flipped_cfg = terrain_section("terminations.flipped_gravity")
        if bool(flipped_cfg.get("enabled", True)):
            self.terminations.flipped_gravity = DoneTerm(
                func=mdp.DelayedProjectedGravityFlip,
                params={
                    "asset_cfg": SceneEntityCfg("robot"),
                    "gravity_z_threshold": float(flipped_cfg.get("gravity_z_threshold", 0.0)),
                    "delay_s": float(flipped_cfg.get("delay_s", 5.0)),
                },
            )
        else:
            self.terminations.flipped_gravity = None
        self.terminations.stuck = DoneTerm(
            func=mdp.DelayedStuck,
            params={
                "command_name": "base_velocity",
                "command_threshold": float(reward_cfg.get("stuck_command_threshold", 1.0)),
                "velocity_threshold": float(reward_cfg.get("stuck_velocity_threshold", 0.2)),
                "delay_s": float(reward_cfg.get("stuck_duration_s", 5.0)),
                "asset_cfg": SceneEntityCfg("robot"),
            },
        )

        # ------------------------------Curriculums------------------------------
        # Use our custom terrain_levels_vel with difficulty_scale > 1.0 for faster progression.
        # ROUGH_TERRAINS_CFG has num_rows=10 (levels 0-9). Default threshold is size[0]/2 = 4.0m.
        # With difficulty_scale=1.2, threshold becomes 3.33m.
        if bool(terrain_cfg("curriculum.enabled", True)):
            self.curriculum.terrain_levels = CurrTerm(
                func=mdp.terrain_levels_vel,
                params={"difficulty_scale": float(terrain_cfg("curriculum.terrain_difficulty_scale", 1.0))},
            )
            self.curriculum.terrain_levels_his = CurrTerm(
                func=mdp.terrain_levels_his,
                params={"num_levels": int(terrain_cfg("curriculum.terrain_levels_histogram_bins", 10))},
            )
        else:
            self.curriculum.terrain_levels = None
            self.curriculum.terrain_levels_his = None
        # self.curriculum.command_levels_lin_vel.params["range_multiplier"] = (0.2, 1.0)
        # self.curriculum.command_levels_ang_vel.params["range_multiplier"] = (0.2, 1.0)
        if terrain_cfg("curriculum.command_levels_lin_vel", None) is None:
            self.curriculum.command_levels_lin_vel = None
        if terrain_cfg("curriculum.command_levels_ang_vel", None) is None:
            self.curriculum.command_levels_ang_vel = None

        # ------------------------------Commands------------------------------
        # Mixed-mode velocity commands: 70% omni-directional, 20% forward-only, 10% lateral-only.
        # Forward range biased toward positive (forward) speeds.
        from robot_lab.tasks.manager_based.locomotion.velocity.mdp.commands import MixedModeVelocityCommandCfg
        command_cfg = terrain_section("commands")
        command_ranges_cfg = terrain_section("commands.ranges")
        mixed_mode_cfg = terrain_section("commands.mixed_mode")
        quantization_cfg = terrain_section("commands.quantization")
        pit_cfg = terrain_section("commands.pit_restriction")
        self.commands.base_velocity = MixedModeVelocityCommandCfg(
            asset_name="robot",
            resampling_time_range=as_tuple(command_cfg.get("resampling_time_range"), (10.0, 10.0)),
            rel_standing_envs=float(command_cfg.get("rel_standing_envs", 0.02)),
            rel_heading_envs=float(command_cfg.get("rel_heading_envs", 1.0)),
            heading_command=bool(command_cfg.get("heading_command", True)),
            heading_control_stiffness=float(command_cfg.get("heading_control_stiffness", 0.5)),
            debug_vis=bool(command_cfg.get("debug_vis", True)),
            ranges=MixedModeVelocityCommandCfg.Ranges(
                lin_vel_x=as_tuple(command_ranges_cfg.get("lin_vel_x"), (-2.0, 4.0)),
                lin_vel_y=as_tuple(command_ranges_cfg.get("lin_vel_y"), (-2.0, 2.0)),
                ang_vel_z=as_tuple(command_ranges_cfg.get("ang_vel_z"), (-1.5, 1.5)),
                heading=as_tuple(command_ranges_cfg.get("heading"), (-3.14, 3.14)),
            ),
            forward_only_prob=float(mixed_mode_cfg.get("forward_only_prob", 0.2)),
            lateral_only_prob=float(mixed_mode_cfg.get("lateral_only_prob", 0.1)),
            round_1_decimal_prob=float(quantization_cfg.get("round_1_decimal_prob", 0.15)),
            round_integer_prob=float(quantization_cfg.get("round_integer_prob", 0.05)),
            small_command_threshold=float(command_cfg.get("small_command_threshold", 0.2)),
            restrict_pits=bool(pit_cfg.get("enabled", True)),
            pit_forward_speed_range=as_tuple(pit_cfg.get("forward_speed_range"), (0.3, 0.6)),
        )

        # ------------------------------Episode length------------------------------
        self.episode_length_s = float(terrain_cfg("episode_length_s", 60.0))
