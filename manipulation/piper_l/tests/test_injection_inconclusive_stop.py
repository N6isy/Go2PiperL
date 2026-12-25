import json
import time
import pytest
from test_protected_speed_hold import Rig
from piper_l_task.bench_failure import stop_injected_speed_fault,InjectedJ5SpeedFault
from piper_l_task.motion_latch import require_motion_latch_clear

def test_twenty_hz_history_cannot_verify_injection_but_uses_normal_hold():
    r=Rig();r.history=[r.state(r.t-.1),r.state(r.t-.05),r.state(r.t,True)]
    r.set_speed_percent=lambda v:None;r.set_motion_mode=lambda v:None
    held,verified=stop_injected_speed_fault(InjectedJ5SpeedFault(),r.history,r.read,r,
        clock=lambda:r.t,sleep=r.sleep,emit=lambda event,data:r.events.append(event))
    assert held and not verified
    assert r.targets==[[0.]*6]
    assert 'TRACKING_STOP_POSITION_HOLD_VERIFIED_NO_DAMPING' in r.events
    assert 'SPEED_FAULT_POSITION_HOLD_VERIFIED_TASK_STOPPED' not in r.events

def test_physical_contact_latch_rejects_motion_without_changing_config(tmp_path):
    f=tmp_path/'state.json';f.write_text(json.dumps(dict(all_bench_motion_suspended=True)))
    with pytest.raises(ValueError,match='table contact'):require_motion_latch_clear(f)
    assert json.loads(f.read_text())['all_bench_motion_suspended'] is True

def test_supported_recovery_does_not_unlock_grasp_or_expired_confirmation(tmp_path):
    f=tmp_path/'state.json'
    state=dict(all_bench_motion_suspended=True,supported_contact_recovery=dict(
        contact_cleared_and_supported=True,confirmed_wall_s=time.time()))
    f.write_text(json.dumps(state));require_motion_latch_clear(f,stage='restart-prepare')
    with pytest.raises(ValueError):require_motion_latch_clear(f,stage='protected-first-grasp')
    with pytest.raises(ValueError):require_motion_latch_clear(f,stage='tabletop-hover')
    state['supported_contact_recovery']['confirmed_wall_s']-=901;f.write_text(json.dumps(state))
    with pytest.raises(ValueError):require_motion_latch_clear(f,stage='restart-prepare')


def test_no_contact_task_permission_cannot_unlock_descent_grasp_or_reset(tmp_path):
    f=tmp_path/'state.json';state=dict(all_bench_motion_suspended=True,
        supervised_no_contact_task=dict(scene_cleared=True,recovery_evidence_reviewed=True,
                                        confirmed_wall_s=time.time()))
    f.write_text(json.dumps(state))
    for stage in ('tabletop-observe','tabletop-hover'):require_motion_latch_clear(f,stage=stage)
    for stage in ('tabletop-descent','protected-first-grasp','cube-approach','restart-prepare'):
        with pytest.raises(ValueError):require_motion_latch_clear(f,stage=stage)
    state['supervised_no_contact_task']['confirmed_wall_s']-=1801;f.write_text(json.dumps(state))
    with pytest.raises(ValueError):require_motion_latch_clear(f,stage='tabletop-hover')
