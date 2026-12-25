"""Dedicated return Nav2 stack with curvature-preserving velocity limits.

Reuse the installed navigation package's other settings without changing its
general-purpose launch or the pickup visual-follow control chain.
"""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node


def setup(context):
    package = Path(get_package_share_directory('mycar_navigation2'))
    here = Path(__file__).resolve().parent
    speed = max(0.05, min(0.50, float(context.launch_configurations['speed'])))
    angular = max(0.20, min(1.00, float(context.launch_configurations['angular_speed'])))
    configs = context.launch_configurations
    # Only basket return selects 0.10 m. Patrol retains the 0.25 m default.
    sys.path.insert(0, str(here))
    from return_arrival_policy import validated_xy_tolerance
    xy_tolerance = validated_xy_tolerance(configs['goal_xy_tolerance'])

    def server(package_name, executable, name, parameters, remappings=None):
        return Node(package=package_name, executable=executable, name=name,
                    output='screen', parameters=parameters,
                    remappings=remappings or [])

    nodes = [
        server('nav2_planner', 'planner_server', 'planner_server',
               [configs['planner_params_file']]),
        server('nav2_controller', 'controller_server', 'controller_server',
               [configs['controller_params_file'], {
                   'FollowPath.desired_linear_vel': speed,
                   'FollowPath.rotate_to_heading_angular_vel': angular,
                   'general_goal_checker.xy_goal_tolerance': xy_tolerance,
               }], [('cmd_vel', '/return/cmd_vel_raw')]),
        server('nav2_behaviors', 'behavior_server', 'behavior_server',
               [str(package / 'params/behavior.yaml')],
               [('cmd_vel', '/return/cmd_vel_raw')]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen',
             parameters=[str(package / 'params/waypoint.yaml')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[
                 str(package / 'params/velocity.yaml'), {
                     'max_velocity': [speed, 0.0, angular],
                     'min_velocity': [0.0, 0.0, -angular],
                     'scale_velocities': True,
                 }], remappings=[('cmd_vel', '/cmd_vel_nav'),
                                 ('cmd_vel_smoothed', '/cmd_vel')]),
        server('nav2_smoother', 'smoother_server', 'smoother_server',
               [str(package / 'params/smoother.yaml')]),
        server('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', [
            str(package / 'params/bt.yaml'), {
                'default_nav_to_pose_bt_xml': configs['nav_to_pose_bt_xml'],
                'default_nav_through_poses_bt_xml': str(
                    package / 'bts/bt_planner_controller_behavior_poses.xml'),
            }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', parameters=[{
                 'use_sim_time': False, 'autostart': True,
                 'node_names': ['planner_server', 'controller_server',
                                'behavior_server', 'bt_navigator',
                                'waypoint_follower', 'velocity_smoother',
                                'smoother_server'],
             }]),
        # Run the local script directly, independent of colcon installation.
        # Missing limiter output trips the existing smoother/bridge watchdogs.
        ExecuteProcess(cmd=[
            '/usr/bin/python3', str(here / 'return_velocity_limiter.py'),
            '--ros-args', '-p', f'max_linear:={min(speed, 0.16)}',
            '-p', f'max_angular:={angular}',
        ], output='screen'),
    ]
    return nodes


def generate_launch_description():
    here = Path(__file__).resolve().parent
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='0.14'),
        DeclareLaunchArgument('angular_speed', default_value='0.22'),
        DeclareLaunchArgument('goal_xy_tolerance', default_value='0.25',
                             description='Map goal tolerance; basket return explicitly uses 0.18 m'),
        DeclareLaunchArgument('planner_params_file', default_value=str(here / 'config/drop_return_planner.yaml')),
        DeclareLaunchArgument('controller_params_file', default_value=str(here / 'config/drop_return_controller.yaml')),
        DeclareLaunchArgument('nav_to_pose_bt_xml', default_value=str(here / 'config/navigate_quadruped_return.xml')),
        OpaqueFunction(function=setup),
    ])
