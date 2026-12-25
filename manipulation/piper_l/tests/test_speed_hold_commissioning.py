from dataclasses import replace
import pytest
from test_protected_speed_hold import Rig
from piper_l_task.speed_hold_commissioning import run

def policy():
    r=Rig();r.port=r;r.speed_percent=1;r.wrote=False
    r.clock=lambda:r.t
    r.emit=lambda event,data:r.events.append((event,data))
    return r

def test_injected_speed_is_isolated_from_actual_feedback_and_holds_once():
    r=policy();run(r,.533)
    injection=next(data for event,data in r.events if event=='SOFTWARE_ONLY_J5_SPEED_FAULT_INJECTED')
    assert injection['actual_velocities'][4]==0
    assert injection['injected_velocities'][4]==.533
    assert r.read('actual').velocities[4]==0
    assert r.targets==[[0.]*6]
    assert r.events[-1][0]=='J5_INJECTED_SPEED_FAULT_HOLD_VERIFIED_NOT_REAL_OVERSPEED_CERTIFIED'

@pytest.mark.parametrize('kind',['real_speed','motion','driver'])
def test_actual_fault_or_motion_cannot_enter_injection(kind):
    r=policy();original=r.read;start=r.t
    def read(phase):
        s=original(phase)
        if kind=='real_speed':return r.state(r.t,True)
        if kind=='driver':return replace(s,driver_fault=True)
        return replace(s,motors=((r.t-start)*.1,)*6)
    r.read=read
    with pytest.raises((ValueError,RuntimeError)):run(r,.533)
    assert not r.targets
    assert not any(e=='SOFTWARE_ONLY_J5_SPEED_FAULT_INJECTED' for e,d in r.events)
