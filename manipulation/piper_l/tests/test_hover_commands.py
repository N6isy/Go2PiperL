import math
import pytest
from piper_l_task.hover_commands import canonical_path,collinear_segments
from piper_l_task.hover_commands import sampled_path
from piper_l_task.hover_commands import stationary_endpoint_seed


def test_stationary_endpoint_uses_zero_seed_without_snapping_intermediate_trajectory():
    goal=tuple(math.radians(v) for v in [91.66,78.91,-58.07,-.217,75.17,5.03])
    seed=stationary_endpoint_seed(goal)
    assert seed[3]==0 and seed[:3]==goal[:3] and seed[4:]==goal[4:]
    path=sampled_path(goal,[seed])
    assert path[-1]==seed
    assert stationary_endpoint_seed((.01,.01,-.01,.01,.01,.01))[0]==pytest.approx(.01)
    # This helper is not the historical +/-1degree conversion.
    assert all(abs(a-b)<=math.radians(.25) for a,b in zip(goal,seed))


def test_stream_geometry_preserves_small_planner_angles_and_corner_endpoints():
    start=tuple(map(math.radians,(90,0,0,0,15,0)))
    corner=tuple(map(math.radians,(90.3,2,-2,-.09,16,.2)))
    goal=tuple(map(math.radians,(90.4,2.5,-2.2,.12,16.4,-.15)))
    path=sampled_path(start,[corner,goal])
    assert corner in path and path[-1]==goal
    assert math.degrees(path[path.index(corner)][3])==pytest.approx(-.09)
    assert all(max(abs(a-b) for a,b in zip(x,y))<=math.radians(1)+1e-10
               for x,y in zip([start]+path,path))


@pytest.mark.parametrize('goal',[(float('nan'),)*6,(0,0,.1,0,0,0)])
def test_precise_path_keeps_finite_and_joint_limit_checks(goal):
    with pytest.raises(ValueError):sampled_path((0.,)*6,[goal])


def test_continuous_compression_preserves_corners_and_reversal():
    assert collinear_segments((0,0),[(1,2),(2,4),(3,6),(3,5),(3,4)])==[(3,6),(3,4)]
    assert collinear_segments((0,0),[(1,0),(2,0),(1,0)])==[(2,0),(1,0)]
    assert collinear_segments((0,0),[(1,0),(2,.01)])==[(1,0),(2,.01)]
from piper_l_task.near_zero_feedback import NearZeroReference
from piper_l_task.bench_failure import retain_stationary_timeout
from piper_l_task.bench_failure import TrackingDeviation,stop_tracking_with_position_hold
from piper_l_task.lifecycle import Snapshot
from test_incremental_zero import Rig


def test_canonical_targets_remove_fractional_zero_neighbourhood_and_bound_steps():
    start=(math.pi/2,0.,0.,0.,math.radians(15),0.)
    targets=[]
    for i in range(1,25):
        targets.append(tuple(math.radians(v) for v in [90, i*.8,-i*.6,i*.0078,15+i*.4,i*.7]))
    path=canonical_path(start,targets);previous=start
    for q in path:
        assert max(abs(a-b) for a,b in zip(q,previous))<=math.radians(1)+1e-8
        assert all(abs(v)<1e-9 or abs(v)>=math.radians(1)-1e-8 for v in q)
        previous=q
    assert math.degrees(path[-1][3])==pytest.approx(1.)


def test_tracking_deviation_gets_official_position_stop_without_damping():
    r=Rig();r.q=r.m=(0.,)*6
    assert stop_tracking_with_position_hold(TrackingDeviation('path'),r.read,r,
        clock=lambda:r.t,sleep=r.sleep,emit=lambda p,s:r.events.append(p))
    assert r.targets==[(0.,)*6]
    assert r.events[-1]=='TRACKING_STOP_POSITION_HOLD_VERIFIED_NO_DAMPING'


@pytest.mark.parametrize('error',[RuntimeError('hardware fault'),ValueError('lost feedback'),KeyboardInterrupt()])
def test_position_stop_does_not_mask_other_failure_types(error):
    r=Rig();r.q=r.m=(0.,)*6
    assert not stop_tracking_with_position_hold(error,r.read,r,clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None)
    assert not r.targets


def test_sign_crossing_inserts_zero_without_two_degree_jump():
    start=(math.pi/2,0.,0.,math.radians(1),math.radians(15),0.)
    goal=list(start);goal[3]=math.radians(-1.2)
    path=canonical_path(start,[goal])
    assert [round(math.degrees(q[3]),4) for q in path]==[0.,-1.,-1.2]


def test_reported_zero_reference_does_not_rebase_away_encoder_drift():
    s=Snapshot((1.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6)
    reference=NearZeroReference(s)
    from dataclasses import replace
    changed=replace(s,motors=(0.,0.,0.,math.radians(.3),0.,0.))
    reference.rebase_nonzero(changed)
    changed=replace(s,motors=(0.,0.,0.,math.radians(.6),0.,0.))
    assert math.degrees(reference.estimate(changed)[3])==pytest.approx(.6)


def test_isolated_velocity_spikes_with_stable_encoders_do_not_force_damping():
    r=Rig();r.q=r.m=(0.,)*6
    from dataclasses import replace
    read=r.read
    def spike(phase):
        s=read(phase)
        return replace(s,velocities=(0.,)*5+(.12 if int(r.t*10)%5==0 else 0.,))
    assert retain_stationary_timeout(TimeoutError(),spike,r,clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None)


def test_alternating_axis_velocity_spikes_are_not_one_persistent_axis_motion():
    r=Rig();r.q=r.m=(0.,)*6
    from dataclasses import replace
    read=r.read
    def spike(phase):
        s=read(phase);v=[0.]*6;v[4+int(r.t*10)%2]=.12
        return replace(s,velocities=tuple(v))
    assert retain_stationary_timeout(TimeoutError(),spike,r,clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None)
