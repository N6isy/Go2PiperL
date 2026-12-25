from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

from d1_moveit_config.planning_description import load_planning_description


def build_moveit_config(arm_serial: str):
    description = Path(
        get_package_share_directory("d1_constrained_description")
    ) / "urdf" / "d1_description.urdf"
    config = (
        MoveItConfigsBuilder(
            "d1_constrained_description",
            package_name="d1_moveit_config",
        )
        .robot_description(file_path=str(description))
        .robot_description_semantic(file_path="config/d1.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    config.robot_description = {
        "robot_description": load_planning_description(description, arm_serial)
    }
    return config


def _launch_setup(context):
    arm_serial = LaunchConfiguration("arm_serial").perform(context).strip()
    moveit_config = build_moveit_config(arm_serial)
    target_x = LaunchConfiguration("target_x_m")
    target_y = LaunchConfiguration("target_y_m")
    target_z = LaunchConfiguration("target_z_m")
    return [
        Node(
            package="d1_workspace_analysis",
            executable="observation_candidate_diagnostic",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "target_x_m": ParameterValue(target_x, value_type=float),
                    "target_y_m": ParameterValue(target_y, value_type=float),
                    "target_z_m": ParameterValue(target_z, value_type=float),
                    "arm_serial": arm_serial,
                    "output_csv": LaunchConfiguration("output_csv"),
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_serial",
                default_value="",
                description="Explicit physical D1 serial for per-unit joint limits",
            ),
            DeclareLaunchArgument("target_x_m", default_value="0.0"),
            DeclareLaunchArgument("target_y_m", default_value="-0.26"),
            DeclareLaunchArgument("target_z_m", default_value="-0.20"),
            DeclareLaunchArgument(
                "output_csv",
                default_value="/tmp/d1_observation_candidates.csv",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
