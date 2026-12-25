import math
import pytest
from dataclasses import replace
from piper_l_task.bench_tabletop_hover import BenchTabletopHover
from piper_l_task.bench_calibration_wrist import CalibrationObservationUnavailable
from test_incremental_zero import Rig


def fixture():
    r=Rig();r.q=r.m=tuple(math.radians(v) for v in [90,0,0,0,15,0])
    plan=dict(kind='TABLETOP_NO_CONTACT_HOVER',units='m_rad',gripper_operation=False,
        start_joints_rad=r.q,command_joints_rad=[tuple(math.radians(v) for v in a) for a in
            ([90,1,-1,0,15,0],[90,2,-2,0,16,0])])
    plan['goal_joints_rad']=plan['command_joints_rad'][-1]
    r.tabletop_view_ready=lambda:True
    policy=BenchTabletopHover(r,r.read,clock=lambda:r.t,sleep=r.sleep,emit=lambda p,s:r.events.append(p),speed_percent=1)
    return r,policy,plan


def test_no_contact_approach_and_explicit_reverse_require_feedback_endpoints():
    r,p,plan=fixture();p.hover(plan)
    assert r.q==plan['goal_joints_rad'] and r.events[-1]=='TABLETOP_NO_CONTACT_HOVER_HELD'
    p.hover(plan,reverse=True)
    assert r.q==plan['start_joints_rad'] and r.events[-1]=='TABLETOP_NO_CONTACT_RETURN_HELD'


@pytest.mark.parametrize('fault',['start','jump','overspeed','stuck','wrong_goal'])
def test_hover_never_advances_through_bad_plan_or_feedback(fault):
    r,p,plan=fixture()
    if fault=='start':r.q=r.m=(0.,)*6
    if fault=='jump':plan['command_joints_rad'][0]=(0.,)*6
    if fault=='overspeed':r.overspeed=True
    if fault=='stuck':r.no_motion=True
    if fault=='wrong_goal':plan['goal_joints_rad']=(0.,)*6
    with pytest.raises((RuntimeError,ValueError,TimeoutError)):p.hover(plan)
    assert len(r.targets)<=1


def test_camera_loss_between_stationary_waypoints_holds_without_next_command():
    r,p,plan=fixture();r.tabletop_view_ready=lambda:False
    with pytest.raises(CalibrationObservationUnavailable):p.hover(plan)
    assert not r.targets


def test_reported_zero_at_point155_degree_requires_motor_corroboration():
    r,p,plan=fixture()
    q=list(r.q);q[3]=math.radians(.15525)
    plan['command_joints_rad']=[tuple(q)];plan['goal_joints_rad']=tuple(q)
    original=r.read
    def read(phase):
        s=original(phase);reported=list(s.joints)
        if abs(reported[3])<math.radians(1):reported[3]=0.
        return replace(s,joints=tuple(reported))
    p.read=read;p.hover(plan)
    assert r.events[-1]=='TABLETOP_NO_CONTACT_HOVER_HELD'
    assert r.m[3]==pytest.approx(math.radians(.15525))


def test_frozen_encoder_cannot_pass_the_reported_zero_exception():
    r,p,plan=fixture();q=list(r.q);q[3]=math.radians(.4)
    plan['command_joints_rad']=[tuple(q)];plan['goal_joints_rad']=tuple(q)
    original=r.read
    def read(phase):
        s=original(phase);reported=list(s.joints);motors=list(s.motors)
        reported[3]=motors[3]=0.
        return replace(s,joints=tuple(reported),motors=tuple(motors))
    p.read=read
    with pytest.raises(TimeoutError):p.hover(plan)
