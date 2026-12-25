"""Regression contracts for operator recovery: no unchecked endpoint fallback."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_cli_only_uses_checked_recovery_service():
    source = (ROOT / "d1_bringup/d1_bringup/recover_stowed.py").read_text()
    assert "/arm/internal/recover_empty_stowed_checked" in source
    assert "FollowJointTrajectory" not in source
    assert "no direct-endpoint fallback" in source
    assert "SetBool.Request(data=False)" in source
    assert 'choices=["STOWED_MOVE"]' in source


def test_startup_endpoint_recovery_is_opt_in():
    source = (ROOT / "d1_manipulation/src/arm_task_state_manager.cpp").read_text()
    assert '"allow_startup_endpoint_recovery", false' in source
    assert "if (allow_startup_endpoint_recovery_ && feedback_received_" in source


def test_operator_service_reuses_checked_executor_without_resetting_fault():
    source = (ROOT / "d1_manipulation/src/pick_object_server.cpp").read_text()
    section = source.split('"/arm/internal/recover_empty_stowed_checked",', 1)[1].split(
        "if (enable_commissioning_api_)", 1)[0]
    assert "recoverToStowed(response->message)" in section
    assert "PAYLOAD_HELD" in section
    assert "compare_exchange_strong" in section
    assert "requestCancel()" in section
    assert "task_state_client_.apply" not in section
