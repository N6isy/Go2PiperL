"""Go2 EDU + 背负 PiPER-L Phase 1 & Phase 2 Isaac Lab 环境配置。

特点：
- RTX 5070 8GB 显存友好：默认 num_envs=1024；
- 1~2 cm 低幅随机微粗糙地面（防踢线缆、防地砖缝）；
- 18% 零速静站指令采样 + 零速静站门控；
- 强 Sim2Real 域随机化：质量 [-1.0, +2.0] kg、质心 XYZ ±4 cm、惯量 ±20%、PD ±15%、摩擦 [0.25, 1.25]、10~25ms 延迟。
"""

from __future__ import annotations

import math

import isaaclab.envs.mdp as isaac_mdp
import isaaclab.sim as sim_utils
import isaaclab.terrains as terrain_gen
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.terrains import TerrainGeneratorCfg, TerrainImporterCfg
from isaaclab.utils import configclass

from ..contract import ACTION_SCALE_12, DECIMATION_SIM, DEFAULT_BASE_HEIGHT_M, LEG_JOINT_NAMES, SIM_DT
from . import mdp_terms
from .robot_cfg import make_go2_piper_robot_cfg


MICRO_ROUGH_TERRAINS_CFG = TerrainGeneratorCfg(
    size=(8.0, 8.0),
    border_width=10.0,
    num_rows=6,
    num_cols=6,
    horizontal_scale=0.1,
    vertical_scale=0.002,
    slope_threshold=0.75,
    use_cache=False,
    sub_terrains={
        "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.45),
        "micro_rough_1cm": terrain_gen.HfRandomUniformTerrainCfg(
            proportion=0.35,
            noise_range=(0.0, 0.012),
            noise_step=0.003,
            border_width=0.25,
        ),
        "micro_rough_2cm": terrain_gen.HfRandomUniformTerrainCfg(
            proportion=0.20,
            noise_range=(0.0, 0.020),
            noise_step=0.004,
            border_width=0.25,
        ),
    },
)


@configclass
class Go2PiperSceneCfg(InteractiveSceneCfg):
    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=MICRO_ROUGH_TERRAINS_CFG,
        max_init_terrain_level=None,
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=0.8,
            dynamic_friction=0.8,
            restitution=0.0,
        ),
        debug_vis=False,
    )
    robot: ArticulationCfg = make_go2_piper_robot_cfg().replace(prim_path="{ENV_REGEX_NS}/Robot")
    contact_forces = ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/.*",
        history_length=3,
        track_air_time=True,
    )
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DistantLightCfg(color=(0.9, 0.9, 0.9), intensity=2500.0),
    )


@configclass
class CommandsCfg:
    base_velocity = isaac_mdp.UniformVelocityCommandCfg(
        asset_name="robot",
        resampling_time_range=(6.0, 10.0),
        rel_standing_envs=0.20,  # 20% 零速静站指令采样，彻底根除原地踏步
        rel_heading_envs=0.0,
        heading_command=False,
        debug_vis=False,
        ranges=isaac_mdp.UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(-0.45, 0.65),
            lin_vel_y=(-0.32, 0.32),
            ang_vel_z=(-0.65, 0.65),
        ),
    )


@configclass
class ActionsCfg:
    joint_pos = isaac_mdp.JointPositionActionCfg(
        asset_name="robot",
        joint_names=list(LEG_JOINT_NAMES),
        preserve_order=True,
        scale={".*_hip_joint": float(ACTION_SCALE_12[0]), "^(?!.*_hip_joint).*": float(ACTION_SCALE_12[1])},
        use_default_offset=True,
        clip={".*": (-6.0, 6.0)},
    )


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        # 严格单 Term 输出 53×5=265 维历史观测
        history_53x5 = ObsTerm(
            func=mdp_terms.ActorHistory53x5Obs,
            params={"phase": 1, "enable_noise": True, "history_len": 5},
        )

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    @configclass
    class CriticCfg(ObsGroup):
        history_53x5 = ObsTerm(
            func=mdp_terms.ActorHistory53x5Obs,
            params={"phase": 1, "enable_noise": False, "history_len": 5},
        )
        privileged = ObsTerm(
            func=mdp_terms.critic_privileged_obs,
            params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot")},
        )

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class EventCfg:
    randomize_friction = EventTerm(
        func=isaac_mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.25, 1.25),
            "dynamic_friction_range": (0.25, 1.15),
            "restitution_range": (0.0, 0.05),
            "num_buckets": 64,
        },
    )
    randomize_base_mass = EventTerm(
        func=isaac_mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=["base"]),
            "mass_distribution_params": (-1.0, 3.5),
            "operation": "add",
            "recompute_inertia": True,
        },
    )
    randomize_link_mass_inertia = EventTerm(
        func=isaac_mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="^(?!base$).*"),
            "mass_distribution_params": (0.80, 1.20),
            "operation": "scale",
            "recompute_inertia": True,
        },
    )
    randomize_base_com = EventTerm(
        func=isaac_mdp.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=["base"]),
            "com_range": {"x": (-0.04, 0.04), "y": (-0.04, 0.04), "z": (-0.04, 0.04)},
        },
    )
    randomize_pd_gains = EventTerm(
        func=isaac_mdp.randomize_actuator_gains,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=list(LEG_JOINT_NAMES)),
            "stiffness_distribution_params": (0.85, 1.25),
            "damping_distribution_params": (0.75, 1.35),
            "operation": "scale",
            "distribution": "uniform",
        },
    )
    reset_base = EventTerm(
        func=isaac_mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (-0.3, 0.3), "y": (-0.3, 0.3), "yaw": (-math.pi, math.pi)},
            "velocity_range": {
                "x": (-0.1, 0.1),
                "y": (-0.1, 0.1),
                "z": (0.0, 0.0),
                "roll": (0.0, 0.0),
                "pitch": (0.0, 0.0),
                "yaw": (-0.1, 0.1),
            },
        },
    )
    reset_joints = EventTerm(
        func=isaac_mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=list(LEG_JOINT_NAMES)),
            "position_range": (-0.08, 0.08),
            "velocity_range": (0.0, 0.0),
        },
    )
    push_robot = EventTerm(
        func=isaac_mdp.push_by_setting_velocity,
        mode="interval",
        interval_range_s=(8.0, 14.0),
        params={"velocity_range": {"x": (-0.35, 0.35), "y": (-0.35, 0.35)}},
    )


@configclass
class RewardsCfg:
    # 速度追踪主导（指数+L2双跟踪彻底消除中低速欠速并保住零偏航，alive 仅保留 0.15）
    alive = RewTerm(func=isaac_mdp.is_alive, weight=0.15)
    track_lin_vel_xy = RewTerm(func=mdp_terms.track_lin_vel_xy_exp, weight=8.5, params={"std": 0.22})
    track_lin_vel_xy_l2 = RewTerm(
        func=mdp_terms.track_lin_vel_xy_err_l2,
        weight=-3.0,
        params={"zero_cmd_threshold": 0.03},
    )
    track_ang_vel_z = RewTerm(func=mdp_terms.track_ang_vel_z_exp, weight=3.5, params={"std": 0.20})
    straight_zero_yaw = RewTerm(
        func=mdp_terms.straight_walk_zero_yaw_penalty,
        weight=-2.0,
        params={"wz_cmd_deadband": 0.12},
    )

    # 2.0Hz 显式相位时钟驱动的纯净对角 Trot（零 Bound、零 5Hz、零白嫖）
    gait_phase_contact = RewTerm(
        func=mdp_terms.gait_phase_contact_match,
        weight=4.5,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot"),
            "margin": 0.06,
            "zero_cmd_threshold": 0.03,
        },
    )
    gait_phase_swing = RewTerm(
        func=mdp_terms.gait_phase_swing_clearance,
        weight=3.0,
        params={
            "foot_asset_cfg": SceneEntityCfg("robot", body_names=".*_foot"),
            "peak_height": 0.075,
            "base_height": 0.020,
            "zero_cmd_threshold": 0.03,
        },
    )
    stand_still_joint_dev = RewTerm(
        func=mdp_terms.stand_still_joint_deviation_l2,
        weight=-2.5,
        params={"zero_cmd_threshold": 0.03},
    )
    stand_still_action = RewTerm(
        func=mdp_terms.stand_still_action_l2,
        weight=-3.0,
        params={"zero_cmd_threshold": 0.03},
    )
    stand_still_anti_step = RewTerm(
        func=mdp_terms.stand_still_anti_step_and_slip,
        weight=-2.8,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot"),
            "foot_asset_cfg": SceneEntityCfg("robot", body_names=".*_foot"),
            "zero_cmd_threshold": 0.03,
        },
    )

    # 姿态与高度稳定（加重俯仰与角速度抑制，杜绝起步低头前栽）
    lin_vel_z_l2 = RewTerm(func=isaac_mdp.lin_vel_z_l2, weight=-2.0)
    ang_vel_xy_l2 = RewTerm(func=isaac_mdp.ang_vel_xy_l2, weight=-0.15)
    base_pitch_orientation = RewTerm(func=mdp_terms.base_pitch_tracking_l2, weight=-12.0)
    base_height = RewTerm(
        func=mdp_terms.base_height_tracking_l2,
        weight=-2.5,
        params={"target_height": DEFAULT_BASE_HEIGHT_M},
    )

    # 后髋降温、前后腿力矩均衡与供电平滑（加严动作变化率与关节加速度，杜绝真机高频颤振）
    dof_torques_l2 = RewTerm(
        func=isaac_mdp.joint_torques_l2,
        weight=-2.0e-5,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=list(LEG_JOINT_NAMES))},
    )
    front_rear_torque_balance = RewTerm(func=mdp_terms.front_rear_torque_balance_l2, weight=-6.0e-5)
    mechanical_power = RewTerm(func=mdp_terms.positive_mechanical_power, weight=-1.5e-4)
    dof_acc_l2 = RewTerm(
        func=isaac_mdp.joint_acc_l2,
        weight=-2.0e-7,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=list(LEG_JOINT_NAMES))},
    )
    action_rate_l2 = RewTerm(func=isaac_mdp.action_rate_l2, weight=-0.020)
    dof_pos_limits = RewTerm(
        func=isaac_mdp.joint_pos_limits,
        weight=-5.0,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=list(LEG_JOINT_NAMES))},
    )

    # 接触与足端防滑
    feet_slide = RewTerm(
        func=mdp_terms.feet_slide_penalty,
        weight=-0.35,
        params={
            "sensor_cfg": SceneEntityCfg("contact_forces", body_names=".*_foot"),
            "foot_asset_cfg": SceneEntityCfg("robot", body_names=".*_foot"),
        },
    )
    undesired_contacts = RewTerm(
        func=isaac_mdp.undesired_contacts,
        weight=-1.0,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names="base|.*_hip|.*_thigh"), "threshold": 1.0},
    )


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=isaac_mdp.time_out, time_out=True)
    base_contact = DoneTerm(
        func=isaac_mdp.illegal_contact,
        params={"sensor_cfg": SceneEntityCfg("contact_forces", body_names="base"), "threshold": 1.0},
    )
    bad_orientation = DoneTerm(func=isaac_mdp.bad_orientation, params={"limit_angle": math.radians(55.0)})


@configclass
class Go2PiperPhase1EnvCfg(ManagerBasedRLEnvCfg):
    scene: Go2PiperSceneCfg = Go2PiperSceneCfg(num_envs=1024, env_spacing=2.5)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()

    def __post_init__(self):
        self.decimation = DECIMATION_SIM
        self.episode_length_s = 20.0
        self.sim.dt = SIM_DT
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15
        self.scene.contact_forces.update_period = self.sim.dt


@configclass
class Go2PiperPhase2EnvCfg(Go2PiperPhase1EnvCfg):
    """Phase 2 环境：零改动网络输入 (265 维)，解锁 body_pitch/base_height 与实时挥臂抗扰动。"""

    def __post_init__(self):
        super().__post_init__()
        self.observations.policy.history_53x5.params["phase"] = 2
        self.observations.critic.history_53x5.params["phase"] = 2
        self.events.phase2_arm_and_posture = EventTerm(
            func=mdp_terms.randomize_phase2_arm_and_posture,
            mode="interval",
            interval_range_s=(3.0, 6.0),
            params={"pitch_range": (-0.25, 0.35), "height_range": (0.22, 0.33), "arm_delta_rad": 0.55},
        )
