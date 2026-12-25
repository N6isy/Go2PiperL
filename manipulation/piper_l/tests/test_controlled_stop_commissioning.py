import pytest
import math
from test_tabletop_hover import fixture
from piper_l_task.bench_failure import RequestedTrajectoryStop,stop_tracking_with_position_hold
from piper_l_task.stop_commissioning import validate

def test_real_stream_stop_request_is_midpath_and_shared_hold_leaves_enabled():
    r,p,plan=fixture();plan['execution_mode']='timed_stream';p.commission_controlled_stop=True
    with pytest.raises(RequestedTrajectoryStop) as exc:p.hover(plan)
    assert r.targets and r.targets[-1]!=plan['goal_joints_rad']
    assert 'COMMISSIONING_STOP_REQUESTED_DURING_MOTION' in r.events
    assert stop_tracking_with_position_hold(exc.value,r.read,r,clock=lambda:r.t,
        sleep=r.sleep,emit=lambda e,d:r.events.append(e),target_from_snapshot=p.holding_target)
    assert r.events[-1]=='TRACKING_STOP_POSITION_HOLD_VERIFIED_NO_DAMPING'

def test_stop_test_contract_rejects_general_hover_and_wide_joint_path():
    r,p,plan=fixture()
    with pytest.raises(ValueError):validate(plan)
    plan.update(purpose='CONTROLLED_DESCENT_STOP_COMMISSIONING',execution_mode='timed_stream',
        maximum_descent_m=.01,minimum_tcp_above_cube_m=.1)
    validate(plan)
    plan['command_joints_rad'][-1]=[0]*6
    with pytest.raises(ValueError):validate(plan)

def test_short_sub_two_second_path_requests_stop_before_endpoint():
    r,p,plan=fixture();plan['execution_mode']='timed_stream';p.commission_controlled_stop=True
    start=plan['start_joints_rad'];q=list(start);q[1]+=math.radians(.8);q[2]-=math.radians(.8)
    plan['command_joints_rad']=[q];plan['goal_joints_rad']=q
    with pytest.raises(RequestedTrajectoryStop):p.hover(plan)
    assert r.targets[-1]!=q
