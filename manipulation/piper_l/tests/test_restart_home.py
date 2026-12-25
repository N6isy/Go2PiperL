from dataclasses import replace
import math
import pytest
from piper_l_task.bench_restart import BenchRestart,restart_start
from piper_l_task.bench_home import near_home
from piper_l_task.bench_failure import retain_stationary_timeout
from test_incremental_zero import Rig
from test_bench_home import Bench


def rig():
    r=Rig()
    r.q=r.m=tuple(math.radians(v) for v in (89.629,-2.073,1.337,-17.135,26.617,19.195))
    r.policy=BenchRestart(r,r.read,clock=lambda:r.t,sleep=r.sleep,
                         emit=lambda p,s:r.events.append(p),speed_percent=1)
    return r


def test_full_recorded_droop_folds_other_axes_before_base_and_holds():
    r=rig(); restart_start(r.q)
    initial=r.q
    r.policy.incremental_zero(max_steps=r.policy.step_limit,hold_seconds=5)
    assert r.events[-1]=='HOME_AND_TELEMETRY_HOLD_VERIFIED'
    for a,b in zip(r.targets,r.targets[1:]):
        assert max(abs(x-y) for x,y in zip(a,b))<=math.radians(1)+1e-10
    for q in r.targets:
        if abs(q[0]-initial[0])>1e-10:
            assert q[1:]==pytest.approx((0,)*5,abs=1e-10)
    assert r.targets[-1]==pytest.approx((0,)*6,abs=1e-10)
    # Old entry remains narrow.
    with pytest.raises(ValueError): near_home(initial)


@pytest.mark.parametrize('q',[(45,0,0,0,0,0),(90,0,0,-25,25,0),(90,0,0,0,0,30),(float('nan'),)*6])
def test_unknown_pose_refused(q):
    with pytest.raises(ValueError): restart_start(tuple(math.radians(v) for v in q))


def test_nov4_disabled_boot_is_supported_for_prepare_without_target():
    b=Bench(stopped=True)
    b.q=b.motors=tuple(math.radians(v) for v in (92.578,-2.073,.675,-1.638,35.156,-.509))
    policy=BenchRestart(b,b.read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    def speed(v):
        assert v==1;b.calls.append('speed');b.mode=255
    b.set_speed_percent=speed
    policy.prepare()
    assert b.enabled and (b.ctrl,b.mode)==(1,1)
    assert 'home' not in b.calls


@pytest.mark.parametrize('q',[(95.1,0,0,0,0,0),(90,0,0,0,36.1,0)])
def test_reboot_envelope_remains_bounded(q):
    with pytest.raises(ValueError):restart_start(tuple(math.radians(v) for v in q))


def test_stationary_timeout_replaces_pending_goal_and_retains_enable():
    r=Rig();r.q=r.m=(0.,)*6
    assert retain_stationary_timeout(TimeoutError(),r.read,r,clock=lambda:r.t,
        sleep=r.sleep,emit=lambda p,s:r.events.append(p))
    assert r.targets==[(0.,)*6]
    assert r.events[-1]=='TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING'


@pytest.mark.parametrize('failure',['fault','disabled','moving','illegal','stale','interrupt'])
def test_timeout_hold_never_bypasses_fault_or_unknown_state(failure):
    r=Rig();r.q=r.m=(0.,)*6
    original=r.read
    def read(phase):
        s=original(phase)
        if failure=='fault':return replace(s,driver_fault=True)
        if failure=='disabled':return replace(s,enabled=(False,)*6)
        if failure=='moving':return replace(s,velocities=(.1,)*6)
        if failure=='illegal':return replace(s,joints=(0.,-.01,0.,0.,0.,0.))
        if failure=='stale':raise ValueError('stale')
        return s
    err=KeyboardInterrupt() if failure=='interrupt' else TimeoutError()
    assert not retain_stationary_timeout(err,read,r,clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None)
    assert not r.targets


def test_stationary_timeout_cannot_mask_hold_drift():
    r=Rig();r.q=r.m=(0.,)*6
    original=r.read
    def read(phase):
        s=original(phase)
        return replace(s,joints=(.01,)*6) if phase=='timeout_position_hold' else s
    assert not retain_stationary_timeout(TimeoutError(),read,r,clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None)


@pytest.mark.parametrize('initial_enabled',[False,True])
def test_restart_preparation_resets_only_disabled_boot_or_estop(initial_enabled):
    b=Bench(stopped=not initial_enabled)
    b.q=b.motors=tuple(math.radians(v) for v in (90,-2,1,-17,27,19))
    policy=BenchRestart(b,b.read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    def speed(v):
        assert v==1;b.calls.append('speed');b.mode=255
    b.set_speed_percent=speed
    policy.prepare()
    assert ('reset' in b.calls)==(not initial_enabled)
    assert b.enabled and (b.ctrl,b.mode)==(1,1)
    assert 'home' not in b.calls


def test_restart_never_automatically_exits_teach():
    b=Bench(stopped=False);b.ctrl=2
    read=b.read
    b.read=lambda phase:replace(read(phase),teach_status=2)
    policy=BenchRestart(b,b.read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    with pytest.raises(RuntimeError):policy.prepare()
    assert not b.calls


def test_observation_recovery_folds_then_corrects_base_without_turning_outside():
    r=rig();r.q=r.m=tuple(math.radians(v) for v in (90.66,-2.283,2.371,0,21.012,11.709))
    r.policy.recover_observation()
    assert r.events[-1]=='OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED'
    assert math.degrees(r.q[0])==pytest.approx(90.)
    assert max(abs(v) for v in r.q[1:])<1e-10
    assert all(89.9<=math.degrees(q[0])<=90.7 for q in r.targets)


def test_continuous_recovery_sends_whole_checked_joint_segments():
    r=rig();r.q=r.m=tuple(math.radians(v) for v in (89.229,-2.2,1.908,1.753,27.977,-.821))
    calls=[];original_move=r.move_j
    def target(q):calls.append('target');original_move(q)
    r.move_j=target;r.set_motion_mode=lambda _:calls.append('mode')
    r.policy.recover_segments(observation=True)
    assert len(r.targets)==5  # boundary + wrist + two small axes + base
    assert r.events[-1]=='OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED'
    assert r.targets[-1]==pytest.approx((math.pi/2,0,0,0,0,0))
    assert math.degrees(r.targets[0][4])==pytest.approx(27.977)
    assert r.targets[1][4]==0
    assert all(q[0]==r.targets[0][0] for q in r.targets[:-1])
    assert calls==['mode']+['target','mode']*5


def test_continuous_recovery_stops_if_encoder_does_not_progress():
    r=rig();r.no_motion=True
    with pytest.raises(TimeoutError,match='no encoder progress'):
        r.policy.recover_segments(observation=True)
    assert len(r.targets)==1


def test_verified_zero_to_observation_is_one_continuous_base_segment():
    r=rig();r.q=r.m=(0.,)*6
    r.policy.recover_segments(observation=True)
    assert r.targets==[pytest.approx((math.pi/2,0,0,0,0,0))]
    assert r.events[-1]=='OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED'
