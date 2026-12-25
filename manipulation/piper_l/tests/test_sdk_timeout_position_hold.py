"""Offline regressions for PiPER SDK endpoint-timeout hold (no hardware SDK)."""
from dataclasses import replace
import math

import pytest

from piper_l_task.bench_failure import retain_stationary_timeout
from test_incremental_zero import Rig


ERROR = TimeoutError('SDK waypoint endpoint not stable; no retry')
JOINTS = (-100.58, 68.323, -66.995, 4.792, 72.262, -13.169)
MOTORS = (-100.611, 67.552, -67.437, 4.756, 72.021, -13.178)


def fixture():
    r = Rig()
    r.q=tuple(map(math.radians,JOINTS))
    r.m=tuple(map(math.radians,MOTORS))
    # Test fixture does not simulate motor encoder offsets collapsing when
    # the SDK receives a measured-position hold command.
    r.no_motion=True
    return r


def run(r,read,err=ERROR,**extra):
    return retain_stationary_timeout(
        err,read,r,clock=lambda:r.t,sleep=r.sleep,
        emit=lambda p,data:r.events.append((p,data)),
        quantized_sdk_endpoint=True,**extra)


def noisy(read,r):
    def sample(phase):
        s=read(phase)
        tick=int(round(r.t/.02))
        joints=list(s.joints)
        motors=list(s.motors)
        joints[2] += math.radians(.09) if tick%2 else 0.
        motors[4] += .001*(tick%3)    # 0,1,2 ticks (up to 0.1146deg)
        motors[5] += .001*(tick%2)    # 0,1 ticks
        velocities=[0.]*6
        velocities[4] = math.radians(26.76)*(1 if tick%2 else -1)
        velocities[5] = math.radians(21.26)*(1 if tick%2 else -1)
        return replace(s,joints=tuple(joints),motors=tuple(motors),
                       velocities=tuple(velocities),motor_interval_max_s=(.01,)*6)
    return sample


def test_real_j5_j6_quantization_with_high_raw_speed_does_not_force_damping():
    r=fixture();read=noisy(r.read,r)
    assert run(r,read) is True
    assert len(r.targets)==1
    assert max(abs(a-b) for a,b in zip(r.targets[0],r.q))<=math.radians(.12)
    phases=[p for p,_ in r.events]
    assert 'SDK_TIMEOUT_MEASURED_POSITION_HOLD_REQUESTED' in phases
    assert 'TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING' in phases
    assert 'SDK_TIMEOUT_POSITION_FEEDBACK_STABLE_TASK_ABORTED' in phases


@pytest.mark.parametrize('error',[
    TimeoutError('stream trajectory deadline; no retry'),
    TimeoutError('SDK checked waypoint path deadline; no retry'),
    ValueError('driver fault'),
])
def test_sdk_hold_only_handles_one_explicit_endpoint_timeout(error):
    r=fixture()
    assert not run(r,noisy(r.read,r),err=error)
    assert not r.targets


@pytest.mark.parametrize('fault',[
    'driver_fault','disabled','stale','no_intervals','frozen_sources',
    'controller_drift','motor_drift','hard_speed','target_distant',
    'controller_mode','teaching'
])
def test_sdk_hold_rejects_unknown_hardware_or_true_drift_before_command(fault):
    r=fixture();read=noisy(r.read,r)
    last=None
    def injected(phase):
        nonlocal last
        s=read(phase)
        if fault=='driver_fault':return replace(s,driver_fault=True)
        if fault=='disabled':return replace(s,enabled=(False,)*6)
        if fault=='stale':return replace(s,source_times=(r.t-.4,)*16)
        if fault=='no_intervals':return replace(s,motor_interval_max_s=())
        if fault=='frozen_sources':
            if last is None:last=s.source_times
            return replace(s,source_times=last)
        if fault=='controller_drift':
            q=list(s.joints);q[0]+=math.radians((r.t-10.)*2)
            return replace(s,joints=tuple(q))
        if fault=='motor_drift':
            m=list(s.motors);m[1]+=math.radians((r.t-10.)*2)
            return replace(s,motors=tuple(m))
        if fault=='hard_speed':return replace(s,velocities=(math.radians(70),)*6)
        if fault=='controller_mode':return replace(s,ctrl_mode=0)
        if fault=='teaching':return replace(s,teach_status=2)
        return s
    kwargs={'target_from_snapshot':lambda s:tuple(x+math.radians(1) for x in s.joints)} if fault=='target_distant' else {}
    assert not run(r,injected,**kwargs)
    assert not r.targets


def test_sdk_hold_rejects_motor_drift_after_command():
    r=fixture();read=noisy(r.read,r)
    def drift(phase):
        s=read(phase)
        if phase=='sdk_timeout_position_hold':
            motors=list(s.motors);motors[5]+=math.radians(1)
            return replace(s,motors=tuple(motors))
        return s
    assert not run(r,drift)
    assert len(r.targets)==1
    assert 'TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING' not in [p for p,_ in r.events]


def test_sdk_hold_is_not_a_general_timeout_exemption():
    r=fixture()
    assert not retain_stationary_timeout(
        TimeoutError('SDK waypoint endpoint not stable; no retry'),noisy(r.read,r),r,
        clock=lambda:r.t,sleep=r.sleep,emit=lambda *_:None)
    # Legacy backend retains original zero-motion and raw speed constraints.
    assert not r.targets
