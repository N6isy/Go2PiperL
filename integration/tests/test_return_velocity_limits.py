import math
from pathlib import Path

import pytest
import yaml

from return_velocity_limits import (
    closed_loop_walk_velocity,
    entry_heading,
    limit_velocity,
    quadruped_gait_velocity,
)


@pytest.mark.parametrize('vx,wz', [(0.056, 0.423), (-0.074, 0.423),
                                  (0.2, -0.1), (-0.2, -0.7)])
def test_limits_preserve_requested_curvature(vx, wz):
    limited_v, limited_w = limit_velocity(vx, wz, 0.08, 0.20)
    assert abs(limited_v) <= 0.08
    assert abs(limited_w) <= 0.20
    assert math.isclose(limited_w / limited_v, wz / vx)
    assert limited_v * vx > 0
    assert limited_w * wz > 0


def test_recorded_failure_command_slows_translation_too():
    vx, wz = limit_velocity(0.056, 0.423, 0.08, 0.20)
    assert vx == pytest.approx(0.056 * 0.20 / 0.423)
    assert wz == pytest.approx(0.20)


@pytest.mark.parametrize('vx,wz', [(0, 0), (0.04, -0.1), (-0.06, 0.1)])
def test_in_range_commands_unchanged(vx, wz):
    assert limit_velocity(vx, wz, 0.08, 0.20) == (vx, wz)


def test_rotation_and_straight_motion():
    assert limit_velocity(0, -0.4, 0.08, 0.20) == (0, -0.20)
    assert limit_velocity(-0.16, 0, 0.08, 0.20) == (-0.08, 0)


@pytest.mark.parametrize('values', [(math.nan, 0, .08, .2),
                                   (0, math.inf, .08, .2),
                                   (.1, .2, 0, .2), (.1, .2, .08, -.2)])
def test_invalid_commands_stop(values):
    assert limit_velocity(*values) == (0, 0)


def test_obstacle_distance_matches_inflation():
    config = yaml.safe_load((Path(__file__).parents[1] /
                             'config/drop_return_controller.yaml').read_text())
    follow = config['controller_server']['ros__parameters']['FollowPath']
    inflation = config['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
    assert follow['cost_scaling_dist'] <= inflation['inflation_radius']
    assert follow['use_collision_detection'] is True
    assert follow['allow_reversing'] is False
    assert follow['use_rotate_to_heading'] is False


def test_quadruped_gait_velocity_avoids_stepping_deadzone():
    # Moderate heading correction keeps clean minimum walking speed (>= 0.06 m/s)
    vx, wz = quadruped_gait_velocity(0.08, -0.30, 0.14, 0.22, min_walk_vx=0.06)
    assert vx == pytest.approx(0.06)
    assert wz == pytest.approx(-0.22)
    # Huge yaw demand switches cleanly to pure in-place turn (vx = 0)
    vx_turn, wz_turn = quadruped_gait_velocity(0.06, -0.60, 0.14, 0.22, min_walk_vx=0.06)
    assert vx_turn == 0.0
    assert wz_turn == pytest.approx(-0.22)


def test_patrol_heading_uses_approach_not_old_fixed_orientation():
    yaw = entry_heading((-1.56, 0.36, -1.64), (-1.10, 0.10, 10.55))
    assert math.degrees(yaw) == pytest.approx(-29.475889, abs=0.0001)


def test_entry_heading_at_goal_keeps_original_orientation():
    assert entry_heading((0, 0, 0), (0, 0, 10)) == math.radians(10)


def test_small_speed_increase_preserves_curvature_and_reverse_limit():
    vx, wz = limit_velocity(-.15, .4, .10, .25)
    assert abs(vx) <= .10 and abs(wz) <= .25
    assert wz / vx == pytest.approx(.4 / -.15)


def test_mission_launchers_use_same_explicit_speed_settings():
    here = Path(__file__).parents[1]
    for name in ('run_integrated_real_task.sh', 'run_commissioning_return_only.sh'):
        source = (here/name).read_text()
        assert 'NAV_LINEAR_SPEED="0.14"' in source
        assert 'NAV_ANGULAR_SPEED="0.22"' in source
        assert 'speed:=0.08 angular_speed:=0.20' not in source


def test_closed_loop_walk_velocity_damps_overspeed_never_boosts():
    # 未超速时绝不额外加速
    vx_ok, wz_ok = closed_loop_walk_velocity(0.14, -0.05, 0.14, 0.22, measured_vx=0.10)
    assert vx_ok == pytest.approx(0.14)
    assert wz_ok == pytest.approx(-0.05)

    # 背臂重心前倾导致实测 0.23 m/s > 0.14 m/s -> 自动收油压速
    vx_damped, _ = closed_loop_walk_velocity(0.14, 0.0, 0.14, 0.22, measured_vx=0.23, speed_feedback_gain=0.65)
    assert vx_damped == pytest.approx(0.14 - 0.65 * 0.09, abs=1e-6)
    assert 0.0 < vx_damped < 0.10

    # 极端超速时钳位至 0.0，绝不输出反向负速度
    vx_zero, _ = closed_loop_walk_velocity(0.14, 0.0, 0.14, 0.22, measured_vx=0.50, speed_feedback_gain=0.65)
    assert vx_zero == 0.0
