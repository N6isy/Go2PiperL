import math
import pytest
from test_tabletop_hover import fixture
from piper_l_task.trajectory_stream import distance_to_polyline
from piper_l_task.trajectory_stream import validate_short_commissioning


def test_short_commissioning_at_verified_observation_keeps_relative_envelope():
    start=[math.pi/2,0,0,0,math.radians(15),0]
    target=start.copy();target[1]+=math.radians(2);target[2]-=math.radians(2);target[4]+=math.radians(1)
    p=dict(purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',execution_mode='timed_stream',
           start_joints_rad=start,command_joints_rad=[target,start.copy()])
    validate_short_commissioning(p)
    target[4]+=math.radians(.2)
    with pytest.raises(ValueError,match='envelope'):validate_short_commissioning(p)
    start[4]=math.radians(30)
    with pytest.raises(ValueError,match='observation start'):validate_short_commissioning(p)


def test_stream_interpolates_instead_of_sending_one_degree_stops():
    r,p,plan=fixture();plan['execution_mode']='timed_stream'
    p.hover(plan)
    assert r.events[-1]=='TABLETOP_NO_CONTACT_HOVER_HELD'
    assert len(r.targets)>20
    for a,b in zip(r.targets,r.targets[1:]):
        assert max(abs(x-y) for x,y in zip(a,b))<=math.radians(.051)
    assert r.targets[-1]==pytest.approx(plan['goal_joints_rad'])


@pytest.mark.parametrize('percent',[1,5])
def test_mode_sync_follows_first_target_only_not_every_setpoint(percent):
    r,p,plan=fixture();plan.update(execution_mode='timed_stream',speed_percent=percent)
    p.speed_percent=percent
    def set_speed(value):
        assert value==percent
    r.set_speed_percent=set_speed
    calls=[];original=p.call
    def record(name,*args):
        calls.append(name);return original(name,*args)
    p.call=record;p.hover(plan)
    assert calls.count('move_j')>20
    # One preflight configuration plus one target-before-mode synchronization.
    assert calls.count('set_motion_mode')==2
    first=calls.index('move_j')
    assert calls[first+1]=='set_motion_mode'
    assert 'set_motion_mode' not in calls[first+2:]


def test_mode_loss_after_first_sync_stops_stream_before_another_target():
    r,p,plan=fixture();plan['execution_mode']='timed_stream'
    original=p.read
    from dataclasses import replace
    def lose_mode(phase):
        s=original(phase)
        return replace(s,motion_mode=0) if phase=='trajectory_stream' and r.targets else s
    p.read=lose_mode
    with pytest.raises(RuntimeError,match='control/enable fault'):p.hover(plan)
    assert len(r.targets)==1


def test_stream_detects_stuck_encoder_before_any_lift_or_grip():
    r,p,plan=fixture();plan['execution_mode']='timed_stream';r.no_motion=True
    with pytest.raises(RuntimeError,match='no encoder progress'):p.hover(plan)
    assert max(abs(v) for v in r.targets[-1][:3])<math.radians(91)


def test_arrival_timeout_records_latest_feedback_without_more_commands():
    from dataclasses import replace
    r,p,plan=fixture();plan['execution_mode']='timed_stream'
    wait=p.wait;captured=[];p.emit=lambda phase,data:captured.append((phase,data))
    def arrival_timeout(predicate,**kwargs):
        if p.phase!='trajectory_stream':return wait(predicate,**kwargs)
        latest=replace(r.read(p.phase),velocities=(0.,0.,0.,0.,.12,0.))
        predicate(latest)
        before=len(r.targets)
        raise TimeoutError('trajectory_stream timeout; no retry')
    p.wait=arrival_timeout
    with pytest.raises(TimeoutError,match='trajectory_stream timeout'):p.hover(plan)
    record=next(data for phase,data in captured if phase=='STREAM_ARRIVAL_TIMEOUT')
    assert record['raw_velocity_deg_s'][4]==pytest.approx(math.degrees(.12))
    assert record['target_deg']==pytest.approx(list(map(math.degrees,plan['goal_joints_rad'])))
    assert not record['holding_verified']
    assert r.targets[-1]==pytest.approx(plan['goal_joints_rad'])


def test_pending_incremental_agreement_sends_no_further_target():
    from dataclasses import replace
    r,p,plan=fixture();plan['execution_mode']='timed_stream'
    original=p.read
    def uncertain(phase):
        s=original(phase)
        if phase=='trajectory_stream' and r.targets:
            q=list(s.joints);q[1]+=math.radians(.27)
            return replace(s,joints=tuple(q))
        return s
    p.read=uncertain
    with pytest.raises(RuntimeError,match='incremental agreement not established'):
        p.hover(plan)
    assert len(r.targets)==1
    assert 'INCREMENTAL_AGREEMENT_PENDING' in r.events


def test_polyline_distance_preserves_corner_geometry():
    points=[(0,0),(1,0),(1,1)]
    assert distance_to_polyline((.5,0),points)==0
    assert distance_to_polyline((.5,.5),points)==pytest.approx(.5)


def test_multi_axis_point_to_point_consolidation_is_refused_before_writes():
    r,p,plan=fixture();start=r.q
    end=list(start);end[1]=math.radians(4);end[2]=math.radians(-4)
    source=[tuple(a+(b-a)*i/4 for a,b in zip(start,end)) for i in range(1,5)]
    plan.update(execution_mode='continuous_segments',uncompressed_command_joints_rad=source,
        command_joints_rad=[end],goal_joints_rad=end)
    with pytest.raises(ValueError,match='suspended'):p.hover(plan)
    assert not r.targets and not p.wrote


def test_commissioning_cannot_be_used_for_a_full_approach():
    start=[math.pi/2,0,0,0,0,0]
    p=dict(purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',execution_mode='timed_stream',
        start_joints_rad=start,command_joints_rad=[[math.pi/2,.02,-.02,0,.01,0],start])
    validate_short_commissioning(p)
    p['command_joints_rad'][0][1]=math.radians(20)
    with pytest.raises(ValueError,match='envelope'):validate_short_commissioning(p)


def test_normal_rate_is_preserved_with_smaller_setpoint_steps_and_no_dwell():
    from piper_l_task.motion_speed import reference
    start=[0.]*6;goals=[[math.radians(20),0,0,0,0,0]]
    values,config=reference(start,goals,5)
    assert config['period_s']==.01 and config['rate_deg_s']==8
    assert config['duration_s']<10
    pairs=zip([start]+values[:-1],values)
    assert max(max(abs(x-y)for x,y in zip(a,b))for a,b in pairs)<=math.radians(.08)+1e-10


def test_transit_speedup_does_not_raise_loaded_or_contact_phase_limits():
    from piper_l_task.motion_speed import limits,reference
    assert limits(5,'transit')['rate_deg_s']==8
    for phase in ('carry','return_to_lift','retreat'):
        assert limits(5,phase)['rate_deg_s']==5
    for phase in ('descent','replace','fine'):
        assert limits(5,phase)['rate_deg_s']==2
    assert limits(5,'lift')['rate_deg_s']==3
    q,info=reference([0.]*6,[[math.radians(20),0,0,0,0,0]],5)
    assert info['nominal_peak_rate_deg_s']<=8+1e-8
    assert info['nominal_peak_accel_deg_s2']<=16+1e-8
    assert info['duration_s']<5
