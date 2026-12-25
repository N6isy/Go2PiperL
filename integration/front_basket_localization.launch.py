"""Motionless lab_full_v1 localization with bounded fresh LiDAR input."""

from pathlib import Path
import hashlib
import math

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    integration_dir = Path(__file__).resolve().parent
    slam_dir = Path(get_package_share_directory("go2_slam"))
    desc_dir = Path(get_package_share_directory("go2_description"))
    driver_dir = Path(get_package_share_directory("go2_driver_py"))
    graph = Path("/home/liuzeqi/EAI/go2/config/lab_full_v1")
    if not graph.with_suffix(".posegraph").is_file() or not graph.with_suffix(".data").is_file():
        raise RuntimeError(f"lab_full_v1 pose graph is missing: {graph}")

    seed = [0.0, 0.0, 0.0]
    fixed_start = False
    boot_file = integration_dir / "config" / "fixed_boot_pose.local.yaml"
    if boot_file.is_file():
        boot = (yaml.safe_load(boot_file.read_text()) or {}).get("fixed_boot_pose", {})
        if boot.get("enabled", False):
            if (boot.get("frame_id") != "map" or boot.get("validation") !=
                    "operator_aligned_stationary_scan_matching"):
                raise RuntimeError(f"Unvalidated fixed boot pose: {boot_file}")
            for suffix, key in ((".posegraph", "pose_graph_sha256"),
                                (".data", "pose_graph_data_sha256")):
                digest = hashlib.sha256(graph.with_suffix(suffix).read_bytes()).hexdigest()
                if boot.get(key) != digest:
                    raise RuntimeError("Fixed boot pose belongs to a different map; recalibrate it")
            seed = [float(boot["x_m"]), float(boot["y_m"]),
                    math.radians(float(boot["yaw_deg"]))]
            if not all(math.isfinite(value) for value in seed):
                raise RuntimeError("Fixed boot pose must contain finite coordinates")
            fixed_start = True

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "use_rl_odom", default_value="false",
            description="When true, disable go2_driver_py TF and run fresh_lidar_cloud in RL mode.",
        ),
        DeclareLaunchArgument(
            "initial_pose", default_value=str(seed),
            description="Map starting pose [x metres, y metres, yaw radians].",
        ),
        DeclareLaunchArgument(
            "use_fixed_start", default_value="true" if fixed_start else "false",
            description="Automatically accept the marked boot pose after live scan matching.",
        ),
        Node(
            package="slam_toolbox",
            executable="localization_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            remappings=[("/map", "/slam_map")],
            parameters=[
                str(slam_dir / "config" / "mapper_params_online_async.yaml"),
                {
                    "use_sim_time": False,
                    "mode": "localization",
                    "map_file_name": str(graph),
                    "map_start_pose": LaunchConfiguration("initial_pose"),
                    # Humble 2.6.10 rejects scans before matching when the
                    # translation threshold is not met, even if yaw drifts.
                    # Match at rest as well; fresh input and the time gate
                    # bound work to at most four scans per second.
                    "minimum_travel_heading": 0.0,
                    "minimum_travel_distance": 0.0,
                    "minimum_time_interval": 0.25,
                },
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "yaml_filename": "/home/liuzeqi/EAI/go2/maps/lab_full_v1.yaml",
            }],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization_map",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "autostart": True,
                "node_names": ["map_server"],
            }],
        ),
        ExecuteProcess(
            cmd=["/usr/bin/python3", str(integration_dir / "initial_pose_gate.py"),
                 "--ros-args", "-p", ["auto_initialize:=", LaunchConfiguration("use_fixed_start")],
                 "-p", f"expected_x:={seed[0]}", "-p", f"expected_y:={seed[1]}",
                 "-p", f"expected_yaw:={seed[2]}"],
            output="screen",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(desc_dir / "launch" / "display.launch.py")),
            launch_arguments={"use_joint_state_publisher": "false"}.items(),
        ),
        Node(
            package="go2_driver_py",
            executable="driver",
            parameters=[str(driver_dir / "params" / "go2_driver.yaml")],
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("use_rl_odom")),
        ),
        Node(
            package="go2_driver_py",
            executable="driver",
            parameters=[str(driver_dir / "params" / "go2_driver.yaml"), {"publish_tf": False}],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_rl_odom")),
        ),
        ExecuteProcess(
            cmd=["/usr/bin/python3", str(integration_dir / "fresh_lidar_cloud.py")],
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("use_rl_odom")),
        ),
        ExecuteProcess(
            cmd=["/usr/bin/python3", str(integration_dir / "fresh_lidar_cloud.py"),
                 "--ros-args", "-p", "rl_mode:=true"],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_rl_odom")),
        ),
        Node(
            package="go2_perception",
            executable="pointcloud_to_laserscan_node",
            name="basket_localization_laserscan",
            remappings=[
                ("cloud_in", "/basket_localization/fresh_cloud"),
                ("scan", "/scan"),
            ],
            parameters=[{
                "target_frame": "base",
                "transform_tolerance": 0.1,
                "queue_size": 4,
                "min_height": 0.2,
                "max_height": 0.8,
                "angle_min": -3.14,
                "angle_max": 3.14,
                "angle_increment": 0.0087,
                "scan_time": 0.25,
                "range_min": 0.35,
                "range_max": 5.0,
                "use_inf": True,
                "inf_epsilon": 1.0,
            }],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(slam_dir / "rviz" / "go2.rviz")],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
