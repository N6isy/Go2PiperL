"""Forward-biased (not forward-only) planner comparison; no motion nodes."""

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    directory = Path(__file__).resolve().parent / "config"
    return LaunchDescription([
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[
                str(directory / "drop_return_planner.yaml"),
                str(directory / "forward_bias_plan_only_override.yaml"),
            ],
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_return_forward_bias_plan_only",
            parameters=[{
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["planner_server"],
            }],
            output="screen",
        ),
    ])
