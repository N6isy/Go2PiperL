"""Start localization and bounded Nav2 for payload return to the fixed basket."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    integration_dir = Path(__file__).resolve().parent
    explorer_dir = Path(get_package_share_directory("go2_frontier_explorer"))
    slam_dir = Path(get_package_share_directory("go2_slam"))
    config_file = integration_dir / "config" / "drop_return_navigation.yaml"
    planner_config_file = integration_dir / "config" / "drop_return_planner.yaml"
    controller_config_file = (
        integration_dir / "config" / "drop_return_controller.yaml"
    )

    bt_xml_file = integration_dir / "config" / "navigate_quadruped_return.xml"

    speed = LaunchConfiguration("speed")
    angular_speed = LaunchConfiguration("angular_speed")
    use_rviz = LaunchConfiguration("use_rviz")
    use_existing_localization = LaunchConfiguration("use_existing_localization")
    boundary_file = LaunchConfiguration("boundary_file")

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(integration_dir / "front_basket_localization.launch.py")
        ),
        launch_arguments={
            "use_rviz": "false",
            "use_rl_odom": LaunchConfiguration("use_rl_odom"),
        }.items(),
        condition=UnlessCondition(use_existing_localization),
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(integration_dir / "nav2_return_stack.launch.py")
        ),
        launch_arguments={
            "speed": speed,
            "angular_speed": angular_speed,
            "goal_xy_tolerance": LaunchConfiguration("goal_xy_tolerance"),
            "planner_params_file": str(planner_config_file),
            "controller_params_file": LaunchConfiguration("controller_params_file"),
            "nav_to_pose_bt_xml": str(bt_xml_file),
        }.items(),
    )

    # The return goal may leave the pickup polygon to reach the basket, while
    # the follow-on patrol selects targets in the operator-recorded pickup
    # region, but treats its edges as a search hint, not a keep-out wall.
    # The planner therefore consumes the full
    # saved /map. The dedicated return client validates the initial Smac path
    # against the transport polygon, and this explorer independently
    # selects patrol targets inside the pickup polygon. Obstacle costmaps
    # remain authoritative for paths outside that approximate region. Reaching the basket
    # through localized Nav2 has already verified map localization, so a
    # second RViz initial-pose click is not required before patrol starts.
    # Full-laboratory scene (lab_full_v1): four-point boundary file is optional
    # and empty by default. Obstacle costmaps remain authoritative.
    pickup_boundary_override = {
        "boundary_file": boundary_file,
        "require_initial_pose": False,
    }
    return LaunchDescription([
        DeclareLaunchArgument("speed", default_value="0.14"),
        DeclareLaunchArgument("angular_speed", default_value="0.22"),
        DeclareLaunchArgument("goal_xy_tolerance", default_value="0.25"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_existing_localization", default_value="true"),
        DeclareLaunchArgument(
            "boundary_file",
            default_value="",
            description="Optional pickup boundary JSON path; empty disables four-point polygon.",
        ),
        DeclareLaunchArgument("enable_motion_bridge", default_value="true",
                             description="False for stationary data-chain diagnostics only."),
        DeclareLaunchArgument("use_rl_odom", default_value="false",
                             description="Forward use_rl_odom to front_basket_localization when launched here."),
        DeclareLaunchArgument("controller_params_file", default_value=str(controller_config_file),
                             description="Nav2 controller parameter file (use drop_return_controller_rl.yaml for RL)."),
        slam,
        Node(
            package="go2_twist_bridge_py",
            executable="twist_bridge",
            name="go2_drop_return_twist_bridge",
            condition=IfCondition(LaunchConfiguration("enable_motion_bridge")),
            output="screen",
            parameters=[{
                "max_linear_x": ParameterValue(speed, value_type=float),
                "max_linear_y": 0.0,
                "max_angular_z": ParameterValue(angular_speed, value_type=float),
                "command_timeout": 0.50,
            }],
        ),
        Node(
            package="go2_frontier_explorer",
            executable="safety_manager",
            output="screen",
            parameters=[str(config_file)],
        ),
        # The coverage node is stopped in this dedicated return launch.  Do not
        # call its normal pause callback: that callback emits STOPMOVE even
        # when it has no active goal, racing the Nav2 command stream.
        ExecuteProcess(
            cmd=[
                "/usr/bin/python3",
                str(integration_dir / "return_navigation_pause_guard.py"),
            ],
            output="screen",
        ),
        # Read-only diagnostics make commanded-versus-measured motion visible
        # in the per-run log. This node has no publishers and cannot move Go2.
        ExecuteProcess(
            cmd=[
                "/usr/bin/python3",
                str(integration_dir / "return_motion_diagnostics.py"),
            ],
            output="screen",
        ),
        # auto_start=false: retain the explorer for the patrol phase, but it
        # never begins autonomous coverage during payload return.
        Node(
            package="go2_frontier_explorer",
            executable="frontier_explorer",
            output="screen",
            parameters=[str(config_file), pickup_boundary_override],
        ),
        # Clients already wait for actions, lifecycle ACTIVE and fresh TF/scan.
        # Launch now instead of adding an unconditional eight-second delay.
        nav2,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(slam_dir / "rviz" / "go2_nav_clean.rviz")],
            condition=IfCondition(use_rviz),
        ),
    ])
