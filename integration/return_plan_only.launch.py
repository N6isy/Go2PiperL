"""Planner-only Nav2 process: no controller, behavior server or Sport bridge."""

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    config = Path(__file__).resolve().parent / "config" / "drop_return_planner.yaml"
    return LaunchDescription([
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[str(config)],
            output="screen",
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_return_plan_only",
            parameters=[{
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["planner_server"],
            }],
            output="screen",
        ),
    ])
