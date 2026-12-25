from copy import deepcopy
from dataclasses import asdict
import math
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.restart_signature import first_target_resync_candidate,require_resync_start


def rows():
    q=tuple(math.radians(v) for v in (90,-2,1,-17,27,19))
    origin=asdict(Snapshot((10.,)*16,q,q,(0.,)*6,(True,)*6,ctrl_mode=1))
    jump=deepcopy(origin)
    jump['joints']=tuple(v+math.radians(d) for v,d in zip(q,(0,-.72,.475,0,.49,0)))
    return [dict(phase='command',data=dict(api='move_j')),
        dict(phase='boundary_correction',data=origin),dict(phase='boundary_correction',data=jump),
        dict(phase='FAILED_NO_AUTOMATIC_RETRY',data="RuntimeError('incremental controller envelope exceeded')")]


def test_exact_first_goal_signature_is_a_candidate_not_a_cause_diagnosis():
    assert first_target_resync_candidate(rows())


@pytest.mark.parametrize('case',['motor_motion','fault','disabled','wrong_jump','nan','second_goal','other_error','drift','short'])
def test_unknown_or_unsafe_event_never_enters_the_one_recovery_branch(case):
    a=rows();s=a[2]['data']
    if case=='motor_motion':s['motors']=(.1,)*6
    if case=='fault':s['driver_fault']=True
    if case=='disabled':s['enabled']=(False,)*6
    if case=='wrong_jump':s['joints']=a[1]['data']['joints']
    if case=='nan':s['joints']=(float('nan'),)*6
    if case=='second_goal':a.insert(0,dict(phase='command',data=dict(api='move_j')))
    if case=='other_error':a[-1]['data']="RuntimeError('feedback timeout')"
    if case=='drift':
        drift=deepcopy(a[2]);drift['data']['joints']=tuple(v+.01 for v in s['joints']);a.insert(3,drift)
    if case=='short':s['motors']=()
    assert not first_target_resync_candidate(a)


def stopped():
    evidence=rows();evidence[-1]['monotonic']=11.
    state=deepcopy(evidence[2]['data'])
    state.update(source_times=(12.,)*16,ctrl_mode=0,arm_status=1)
    return evidence,state


def test_resync_requires_new_stopped_feedback_at_the_recognized_folded_pose():
    evidence,state=stopped()
    require_resync_start(state,evidence,12.)


@pytest.mark.parametrize('case',['expired','future','old_feedback','partial_cache',
    'motor_drift','controller_drift','moving','driver_fault','joint_fault','teach',
    'mixed_enable','unrelated_error','unsupported_pose'])
def test_resync_start_refuses_changed_unknown_or_stale_state(case):
    evidence,state=stopped();now=12.
    if case=='expired':now=42.
    if case=='future':evidence[-1]['monotonic']=13.
    if case=='old_feedback':state['source_times']=(10.,)*16
    if case=='partial_cache':state['source_times']=(12.,)*15+(10.,)
    if case=='motor_drift':state['motors']=tuple(v+.01 for v in state['motors'])
    if case=='controller_drift':state['joints']=tuple(v+.01 for v in state['joints'])
    if case=='moving':state['velocities']=(.1,)*6
    if case=='driver_fault':state['driver_fault']=True
    if case=='joint_fault':state['joint_fault']=True
    if case=='teach':state['teach_status']=1
    if case=='mixed_enable':state['enabled']=(True,False,True,True,True,True)
    if case=='unrelated_error':evidence[-1]['data']="RuntimeError('CAN error frame')"
    if case=='unsupported_pose':state['joints']=(.5,)+state['joints'][1:]
    with pytest.raises((ValueError,RuntimeError)):require_resync_start(state,evidence,now)
