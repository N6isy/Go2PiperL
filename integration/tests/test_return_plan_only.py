from pathlib import Path

from types import SimpleNamespace

from check_return_plan_only import direction_stats, inside_polygon, reverse_segments


ROOT = Path(__file__).resolve().parents[1]


def test_polygon_boundary_rule():
    polygon = [[-2.0, -2.0], [1.0, -2.0], [1.0, 1.0], [-2.0, 1.0]]
    assert inside_polygon(-1.0, 0.0, polygon)
    assert not inside_polygon(2.0, 0.0, polygon)


def test_plan_only_entry_has_no_motion_actions():
    launcher = (ROOT / "return_plan_only.launch.py").read_text(encoding="utf-8")
    client = (ROOT / "check_return_plan_only.py").read_text(encoding="utf-8")
    assert 'executable="planner_server"' in launcher
    assert '"node_names": ["planner_server"]' in launcher
    for unsafe in ("twist_bridge", "controller_server", "behavior_server", "velocity_smoother"):
        assert unsafe not in launcher
    for unsafe in ("FollowPath", "NavigateToPose", "cmd_vel", "/api/sport/request"):
        assert unsafe not in client


def test_forward_only_planner_is_separate_from_live_motion_config():
    launcher = (ROOT / "return_forward_plan_only.launch.py").read_text(encoding="utf-8")
    override = (ROOT / "config" / "forward_plan_only_override.yaml").read_text(encoding="utf-8")
    live = (ROOT / "config" / "drop_return_planner.yaml").read_text(encoding="utf-8")
    assert 'executable="planner_server"' in launcher
    assert '"node_names": ["planner_server"]' in launcher
    assert "forward_plan_only_override.yaml" in launcher
    assert "motion_model_for_search: DUBIN" in override
    assert "motion_model_for_search: REEDS_SHEPP" in live
    for unsafe in ("twist_bridge", "controller_server", "behavior_server", "/api/sport/request"):
        assert unsafe not in launcher


def test_reverse_segment_detector():
    def sample(x, y, yaw):
        import math
        return SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=y),
            orientation=SimpleNamespace(x=0.0, y=0.0,
                                        z=math.sin(yaw / 2), w=math.cos(yaw / 2))))

    assert reverse_segments([sample(0, 0, 0), sample(0.1, 0, 0)]) == []
    assert len(reverse_segments([sample(0, 0, 0), sample(-0.1, 0, 0)])) == 1
    reverse_m, switches, first = direction_stats([
        sample(0, 0, 0), sample(-0.1, 0, 0), sample(0.1, 0, 0)])
    assert round(reverse_m, 3) == 0.1
    assert switches == 1
    assert first == "reverse"


def test_forward_bias_comparison_is_plan_only():
    launcher = (ROOT / "return_forward_bias_plan_only.launch.py").read_text(encoding="utf-8")
    override = (ROOT / "config" / "forward_bias_plan_only_override.yaml").read_text(encoding="utf-8")
    assert 'executable="planner_server"' in launcher
    assert '"node_names": ["planner_server"]' in launcher
    assert "motion_model_for_search: REEDS_SHEPP" in override
    assert "reverse_penalty: 4.0" in override
    assert "change_penalty: 0.5" in override
    for unsafe in ("twist_bridge", "controller_server", "behavior_server", "/api/sport/request"):
        assert unsafe not in launcher


def test_real_return_uses_fresh_localization_entry():
    launcher = (ROOT / "return_to_drop_navigation.launch.py").read_text(encoding="utf-8")
    assert 'front_basket_localization.launch.py' in launcher
    assert 'go2_slamtoolbox.launch.py' not in launcher
    assert 'condition=UnlessCondition(use_existing_localization)' in launcher
    assert 'DeclareLaunchArgument("use_existing_localization", default_value="true")' in launcher
    assert 'initial_pose_gate.py' in (ROOT / "front_basket_localization.launch.py").read_text(encoding="utf-8")


def test_attended_candidate_entry_does_not_enable_normal_return():
    wrapper = (ROOT / "run_commissioning_return_only.sh").read_text(encoding="utf-8")
    assert '--use-existing-localization' in wrapper
    assert 'use_existing_localization:=true' in wrapper
    assert '--commissioning-no-payload --commissioning-accept-candidate' in wrapper
    assert '--adaptive-start-maneuver' not in wrapper


def test_attended_return_owns_and_restores_independent_avoidance():
    wrapper = (ROOT / "run_commissioning_return_only.sh").read_text(encoding="utf-8")
    guard = (ROOT / "manage_return_obstacle_avoidance.py").read_text(encoding="utf-8")
    assert wrapper.index("check_nav_ready_without_motion | tee") < wrapper.index(
        "manage_independent_avoidance prepare-disable ATTENDED_RETURN_AVOIDANCE_OFF | tee"
    )
    assert wrapper.index("avoidance_lease=true") < wrapper.index(
        "manage_independent_avoidance prepare-disable ATTENDED_RETURN_AVOIDANCE_OFF | tee"
    )
    assert "manage_independent_avoidance stop-and-restore RESTORE_AVOIDANCE_AND_STOP" in wrapper
    assert "node.stop()" in guard
    assert "node.set_enabled(True)" in guard
    assert "node.set_enabled(False)" in guard


def test_visual_handoff_stops_nav_before_direct_sport():
    wrapper = (ROOT / "run_commissioning_return_only.sh").read_text(encoding="utf-8")
    assert "--visual-handoff" in wrapper
    assert wrapper.index('stop_group "$navigation_pid"', wrapper.index('nav_result=$?')) < wrapper.index(
        "run_autonomous_basket_docking.sh"
    )
    assert "handoff STOP_BEFORE_VISUAL_HANDOFF" in wrapper
    assert "stop-and-restore RESTORE_AVOIDANCE_AND_STOP" in wrapper
