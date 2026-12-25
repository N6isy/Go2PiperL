from pathlib import Path

import pytest

from piper_l_task.terminal_status import explain_failure


@pytest.fixture
def prepare(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'tools'))
    from run_empty_gripper_test import prepare_recovery_watchdog
    return prepare_recovery_watchdog


def test_slow_offline_check_does_not_start_control_deadline(prepare):
    now=[6310.]
    events=[]

    def screen():
        now[0]+=8.923  # Measured board collision check took almost nine seconds.
        events.append('screened')
        return (.0471,.0965)

    opening,watchdog=prepare(screen,lambda:events.append('fresh feedback'),clock=lambda:now[0])
    assert events==['screened','fresh feedback']
    assert opening==(.0471,.0965)
    watchdog.begin('move_gripper_m',now=now[0]+.02)
    watchdog.end(now=now[0]+.03)
    assert watchdog.poll(now=now[0]+.6)=='control heartbeat timeout'


def test_recovery_does_not_arm_watchdog_after_stale_feedback(prepare):
    def stale():
        raise RuntimeError('feedback source lost')
    with pytest.raises(RuntimeError,match='feedback source lost'):
        prepare(lambda:(.0471,.0965),stale,clock=lambda:pytest.fail('control armed'))


def test_terminal_shows_gripper_failure_instead_of_command_arguments(tmp_path):
    detail='{"argv":["run_empty_gripper_test.py"]}\n'
    detail+='FAILED_ARM_HOLD_NOT_CHANGED "RuntimeError(\'control heartbeat timeout\')"'
    result=explain_failure(tmp_path,detail,'run_empty_gripper_test.py')
    assert result['code']=='GRIPPER_PREPARATION_FAILED'
    assert 'control heartbeat timeout' in result['cause']
    assert 'argv' not in result['cause']
