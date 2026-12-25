"""PLAN-ONLY MoveIt with official meshes; no controllers, CAN or real driver."""
import os
import sys
import json
from pathlib import Path

from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument, TimerAction,OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).parent
sys.path.insert(0, str(ROOT))
from piper_l_task.offline_scene import descriptions


def setup_nodes(context):
    if os.environ.get("ROS_DOMAIN_ID") != "51":
        raise RuntimeError("offline launch requires ROS_DOMAIN_ID=51")
    profile=LaunchConfiguration('tcp_profile').perform(context)
    camera_profile=LaunchConfiguration('camera_profile').perform(context)
    tcp=json.loads(Path(profile).read_text())['flange_from_tcp'] if profile else None
    camera=json.loads(Path(camera_profile).read_text()) if camera_profile else None
    urdf, srdf = descriptions(tcp,camera)
    visualize=LaunchConfiguration('visualize')
    python_env={"PYTHONPATH": str(ROOT)+os.pathsep+os.environ.get("PYTHONPATH", "")}
    parameters = {
        "robot_description": urdf,
        "robot_description_semantic": srdf,
        "robot_description_kinematics": {"arm": {
            "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
            "kinematics_solver_timeout": .1}},
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {"planning_plugin": "ompl_interface/OMPLPlanner",
                 "request_adapters": "default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStatePathConstraints",
                 "start_state_max_bounds_error": .01,
                 "planner_configs": {"RRTConnect": {"type": "geometric::RRTConnect", "range": 0.}},
                 "arm": {"planner_configs": ["RRTConnect"]}},
        "allow_trajectory_execution": False,
        "disable_capabilities": "move_group/MoveGroupExecuteTrajectoryAction",
        "moveit_manage_controllers": False,
        "publish_robot_description_semantic": True,
        "planning_scene_monitor_options": {"publish_planning_scene": True,
            "publish_geometry_updates": True, "publish_state_updates": True,
            "publish_transforms_updates": True},
    }
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace="piper_l", parameters=[{"robot_description": urdf}],
             remappings=[("joint_states", "control/joint_states")]),
        Node(package="moveit_ros_move_group", executable="move_group", namespace="piper_l",
             parameters=[parameters], remappings=[("joint_states", "control/joint_states")], output="screen"),
        ExecuteProcess(cmd=[sys.executable, "-m", "piper_l_task.mock_joint_source"],
                       additional_env=python_env, condition=UnlessCondition(visualize), output="screen"),
        ExecuteProcess(cmd=[sys.executable,"-m","piper_l_task.mock_joint_source","--animate"],
                       additional_env=python_env,condition=IfCondition(visualize),output='screen'),
        Node(package='rviz2',executable='rviz2',namespace='piper_l',
             arguments=['-d',str(ROOT/'config/preview.rviz')],
             parameters=[{'robot_description':urdf}], condition=IfCondition(visualize),output='screen'),
        TimerAction(period=8.,actions=[ExecuteProcess(
            cmd=[sys.executable,'-m','piper_l_task.visual_demo'],additional_env=python_env,
            condition=IfCondition(visualize),output='screen')]),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('visualize',default_value='false'),
        DeclareLaunchArgument('tcp_profile',default_value=''),
        DeclareLaunchArgument('camera_profile',default_value=''),OpaqueFunction(function=setup_nodes)])
