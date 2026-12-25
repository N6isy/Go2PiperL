from pathlib import Path


PACKAGE = Path(__file__).parents[1]


def test_stowed_recovery_preserves_checked_waypoints_instead_of_endpoint_shortcut():
    source = (PACKAGE / "src" / "pick_object_server.cpp").read_text()
    recovery = source.split("bool recoverToStowed(", 1)[1].split("void requestCancel", 1)[0]
    ensure = source.split("bool ensureStowed(", 1)[1].split("bool recoverToStowed", 1)[0]
    executor = source.split("bool executeRecoveryPlan(", 1)[1].split("bool executePlan(", 1)[0]
    assert "executeRecoveryPlan(plan)" in recovery
    assert "executePlan(plan)" not in recovery
    assert "return recoverToStowed(detail)" in ensure
    assert "async_send_goal" not in ensure
    assert "for (const auto& point : trajectory.points)" in executor
    assert "validate_leg(*state, actual, targets[index])" in executor
    assert "ExecutionOptions::commonArrival()" in executor
    assert "if (!executePlan(segment" in executor
    assert "if (!settled)" in executor
    assert "StateValidityResult::valid" in executor


def test_top_observation_separates_planning_and_execution_failures():
    server = (PACKAGE / "src" / "pick_object_server.cpp").read_text()
    assert "no IK-valid top observation pose among" in server
    assert "but MoveIt found no collision-free plan" in server
    assert "top observation planning succeeded, but execution failed:" in server

    for strategy in (
        "yellow_cube_pick_strategy.cpp",
        "zucchini_pick_strategy.cpp",
        "bowl_pick_strategy.cpp",
    ):
        source = (PACKAGE / "src" / strategy).read_text()
        assert "moveCameraTopDown" in source
        assert "top observation pose is not plannable" not in source


def test_no_motion_diagnostic_reports_observations_without_root_cause_claim():
    controller = (
        PACKAGE.parent / "d1_ros2_control" / "src" / "d1_joint_segment_controller.cpp"
    ).read_text()
    assert "fresh joint feedback continued" in controller
    assert "target-directed progress" in controller
    assert "root cause undetermined" in controller
