"""Go2 EDU + 背负 PiPER-L 复合模型 Isaac Lab ArticulationCfg 配置。"""

from __future__ import annotations

from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg, ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

from ..contract import (
    ARM_JOINT_NAMES,
    DEFAULT_KD_12,
    DEFAULT_KP_12,
    DEFAULT_LEG_Q_12,
    LEG_JOINT_NAMES,
    STOWED_ARM_Q_RAD,
)


PKG_ROOT = Path(__file__).resolve().parents[2]
COMPOSITE_URDF_PATH = PKG_ROOT / "assets/urdf/go2_piper_composite.urdf"


def make_go2_piper_robot_cfg(urdf_path: Path | str | None = None) -> ArticulationCfg:
    """构建带载 Go2 + PiPER-L 复合机器人 ArticulationCfg（12 腿关节 + 6 机械臂关节）。"""
    resolved_urdf = str(Path(urdf_path) if urdf_path is not None else COMPOSITE_URDF_PATH)

    init_joint_pos: dict[str, float] = {
        name: float(q) for name, q in zip(LEG_JOINT_NAMES, DEFAULT_LEG_Q_12)
    }
    for name, q in zip(ARM_JOINT_NAMES, STOWED_ARM_Q_RAD):
        init_joint_pos[name] = float(q)

    return ArticulationCfg(
        spawn=sim_utils.UrdfFileCfg(
            fix_base=False,
            merge_fixed_joints=True,
            replace_cylinders_with_capsules=False,
            asset_path=resolved_urdf,
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=4,
                solver_velocity_iteration_count=1,
            ),
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.0, damping=0.0)
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.315),
            joint_pos=init_joint_pos,
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=0.9,
        actuators={
            "legs_hip_thigh": DCMotorCfg(
                joint_names_expr=[".*_(hip|thigh)_joint"],
                effort_limit=23.7,
                saturation_effort=23.7,
                velocity_limit=30.1,
                stiffness=float(DEFAULT_KP_12[0]),
                damping=float(DEFAULT_KD_12[0]),
                friction=0.04,
                armature=0.01,
            ),
            "legs_calf": DCMotorCfg(
                joint_names_expr=[".*_calf_joint"],
                effort_limit=45.43,
                saturation_effort=45.43,
                velocity_limit=15.7,
                stiffness=float(DEFAULT_KP_12[2]),
                damping=float(DEFAULT_KD_12[2]),
                friction=0.04,
                armature=0.01,
            ),
            "piper_arm": ImplicitActuatorCfg(
                joint_names_expr=["piper_joint[1-6]"],
                effort_limit_sim=100.0,
                velocity_limit_sim=5.0,
                stiffness=400.0,
                damping=20.0,
                friction=0.01,
                armature=0.02,
            ),
        },
    )
