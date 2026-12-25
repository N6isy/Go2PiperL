"""Launch a visualization-only calibration check; no controller is started."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo
from launch_ros.actions import Node


HERE = Path(__file__).resolve().parent


def generate_launch_description():
    description = (
        Path(get_package_share_directory("d1_constrained_description"))
        / "urdf"
        / "d1_description.urdf"
    ).read_text(encoding="utf-8")
    return LaunchDescription(
        [
            LogInfo(msg="STATIC CALIBRATION VIEW ONLY: no controller or motion node is launched"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": description}],
                output="screen",
            ),
            ExecuteProcess(
                cmd=["python3", str(HERE / "publish_static_validation.py")],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(HERE / "static_validation.rviz")],
                output="screen",
            ),
        ]
    )

