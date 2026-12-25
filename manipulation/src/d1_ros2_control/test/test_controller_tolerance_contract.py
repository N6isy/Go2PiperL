from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = PACKAGE_ROOT.parents[1]


def load_yaml(path: Path):
    with path.open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def test_arm_goal_tolerances_are_stricter_than_moveit_start_tolerance():
    controllers = load_yaml(PACKAGE_ROOT / "config" / "controllers.yaml")
    moveit = load_yaml(
        WORKSPACE_ROOT / "src" / "d1_moveit_config" / "config" /
        "moveit_controllers.yaml"
    )

    constraints = controllers["arm_controller"]["ros__parameters"]["constraints"]
    allowed_start = float(moveit["trajectory_execution"]["allowed_start_tolerance"])

    for joint_index in range(6):
        joint_name = f"Joint{joint_index}"
        goal_tolerance = float(constraints[joint_name]["goal"])
        assert 0.0 < goal_tolerance < allowed_start, (
            f"{joint_name} goal tolerance {goal_tolerance} must be positive and "
            f"strictly below MoveIt allowed_start_tolerance {allowed_start}"
        )
