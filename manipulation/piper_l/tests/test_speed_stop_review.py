import math
from dataclasses import replace
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.speed_stop_review import review_speed_stop

def trace():
    out=[]
    for i in range(8):
        t=10+i*.02;v=(0.,)*4+(math.radians(28 if i==7 else 0),0.)
        out.append(Snapshot((t,)*16,(0.,)*6,(0.,)*6,v,(True,)*6,ctrl_mode=1,motion_mode=1))
    return out

def test_speed_disagreement_can_only_propose_a_hold_never_approve_or_resume():
    s=trace();r=review_speed_stop(s,10.14)
    assert r['hold_candidate']
    assert r['task_must_stop'] and not r['next_target_permitted'] and not r['hardware_execution_permitted']

@pytest.mark.parametrize('fault',['moving','disabled','status','stale','short','no_speed'])
def test_real_motion_and_missing_feedback_cannot_qualify_as_stationary(fault):
    s=trace()
    if fault=='moving':s[-1]=replace(s[-1],motors=(0.,)*4+(math.radians(.3),0.))
    if fault=='disabled':s[-1]=replace(s[-1],enabled=(False,)*6)
    if fault=='status':s[-1]=replace(s[-1],arm_status=1)
    if fault=='stale':s[-1]=replace(s[-1],source_times=(1.,)*16)
    if fault=='short':s=s[-2:]
    if fault=='no_speed':s[-1]=replace(s[-1],velocities=(0.,)*6)
    r=review_speed_stop(s,10.14)
    assert not r['hold_candidate'] and not r['hardware_execution_permitted']
