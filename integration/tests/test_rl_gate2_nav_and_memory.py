from __future__ import annotations

import math
from pathlib import Path
import sys
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "integration"))

import return_payload_to_drop_zone as rpdz  # noqa: E402
from integration.open_trash.spatial_trash_memory import classify_motion_tier  # noqa: E402
from integration.open_trash.tf_memory_collector import motion_state_from_rl_status  # noqa: E402


def test_rl_nav2_controller_yaml_valid_and_above_stepping_floor():
    p = REPO_ROOT / "integration" / "config" / "drop_return_controller_rl.yaml"
    assert p.is_file()
    cfg = yaml.safe_load(p.read_text(encoding="utf-8"))
    fp = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    assert fp["desired_linear_vel"] >= 0.24
    assert fp["min_approach_linear_velocity"] >= 0.20
    assert fp["regulated_linear_scaling_min_speed"] >= 0.20
    assert fp["rotate_to_heading_angular_vel"] >= 0.35
    assert fp["use_rotate_to_heading"] is False
    assert "local_costmap" in cfg


def test_return_launch_declares_rl_arguments_without_breaking_defaults():
    p = REPO_ROOT / "integration" / "return_to_drop_navigation.launch.py"
    txt = p.read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument("use_rl_odom", default_value="false"' in txt
    assert 'DeclareLaunchArgument("controller_params_file"' in txt
    assert '"use_rl_odom": LaunchConfiguration("use_rl_odom")' in txt
    assert '"controller_params_file": LaunchConfiguration("controller_params_file")' in txt


def test_rl_bridge_state_is_stationary_gates():
    now = 1000.0
    good = {"tel_fresh": True, "wall_ts": 999.9, "odom_vx": 0.01, "odom_vy": -0.02, "yaw_rate_rps": 0.03}
    assert rpdz.rl_bridge_state_is_stationary(good, now) is True

    # Stale wall_ts
    assert rpdz.rl_bridge_state_is_stationary({**good, "wall_ts": 999.0}, now) is False
    # tel_fresh False
    assert rpdz.rl_bridge_state_is_stationary({**good, "tel_fresh": False}, now) is False
    # Moving linearly
    assert rpdz.rl_bridge_state_is_stationary({**good, "odom_vx": 0.15}, now) is False
    # Rotating fast
    assert rpdz.rl_bridge_state_is_stationary({**good, "yaw_rate_rps": 0.25}, now) is False
    # Non-finite
    assert rpdz.rl_bridge_state_is_stationary({**good, "odom_vx": math.nan}, now) is False


def test_tf_memory_collector_rl_status_mapping():
    st_still = motion_state_from_rl_status(
        {"tel_fresh": True, "fsm": 2, "odom_vx": 0.01, "odom_vy": 0.0, "yaw_rate_rps": 0.01}
    )
    assert st_still is not None and st_still.mode == 1
    assert classify_motion_tier(st_still) == "STATIC"

    st_walk = motion_state_from_rl_status(
        {"tel_fresh": True, "fsm": 2, "odom_vx": 0.25, "odom_vy": 0.0, "yaw_rate_rps": 0.05}
    )
    assert st_walk is not None and st_walk.mode == 1
    assert classify_motion_tier(st_walk) in ("DYNAMIC", "BLOCKED")

    for non_active_fsm in (0, 1, 3, 4):
        st_blocked = motion_state_from_rl_status(
            {"tel_fresh": True, "fsm": non_active_fsm, "odom_vx": 0.0, "odom_vy": 0.0, "yaw_rate_rps": 0.0}
        )
        assert st_blocked is not None and st_blocked.mode == 7
        assert classify_motion_tier(st_blocked) == "BLOCKED"

    assert motion_state_from_rl_status({"tel_fresh": False, "fsm": 2}) is None
