"""Recorded reset transient plus interruption/cache regressions; no SDK I/O."""
from dataclasses import replace
import pytest

from piper_l_task.automatic_recovery import preparation_healthy
from piper_l_task.bench_restart import BenchRestart
from test_bench_home import Bench


def rig(scenario):
    b=Bench(stopped=True);b.status=0;b.ctrl=0;b.mode=0
    b.set_speed_percent=lambda value:b.calls.append(('speed',value))
    original_read=b.read;original_reset=b.reset;reset_at=[];enabled_at=[];reads=[]
    def reset():
        reset_at.append(b.t);original_reset()
    b.reset=reset
    original_enable=b.enable
    def enable(index):
        enabled_at.append(b.t);original_enable(index)
    b.enable=enable
    def read(phase):
        s=original_read(phase)
        age=b.t-reset_at[0] if reset_at else -1
        if phase=='reset':
            if scenario=='interrupted':raise ValueError('feedback unavailable: missing/stale')
            if scenario=='transport_fault':raise RuntimeError('CAN error frame')
            if scenario=='cache_before_reset':s=replace(s,source_times=(reset_at[0]-.01,)*16)
            elif scenario=='cache_after_reset':s=replace(s,source_times=(reset_at[0]+.01,)*16)
            elif scenario=='mixed_cache':s=replace(s,source_times=(b.t,)+(reset_at[0]-.01,)*15)
            elif scenario=='driver_fault':s=replace(s,driver_fault=True)
            elif scenario=='unexpected_status':s=replace(s,arm_status=7)
            elif scenario=='persistent':s=replace(s,arm_status=5,joint_fault=True)
            elif scenario=='uncleared_joint_fault':s=replace(s,joint_fault=True)
            elif scenario=='teach_flag':s=replace(s,teach_status=1)
            elif scenario=='fault_reappears' and 2.2<=age<2.5:
                s=replace(s,arm_status=5,joint_fault=True)
            elif scenario=='temporary_gap' and 2.2<=age<2.5:
                raise ValueError('feedback unavailable: stale motor source')
            elif scenario=='transient' and age<1.:
                s=replace(s,arm_status=5,joint_fault=True)
        elif scenario=='fault_after_reset' and reset_at and age>=2.:
            s=replace(s,arm_status=5,joint_fault=True)
        # Match the runner: transport failures occur before this scoped check.
        preparation_healthy(s,reset_wait=phase=='reset' and policy.reset_wait_active)
        reads.append((b.t,phase,s));return s
    policy=BenchRestart(b,read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    return b,policy,reset_at,enabled_at,reads


def test_recorded_transient_clears_then_fresh_stable_feedback_allows_enable():
    b,p,reset_at,enabled_at,reads=rig('transient')
    p.prepare_normal_boot(.1021)
    assert b.calls.count('reset')==1 and b.calls.count('enable')==1
    assert enabled_at[0]-reset_at[0]>=2.5
    settled=[s for t,phase,s in reads if phase=='reset' and t>=reset_at[0]+2]
    assert settled and all(s.arm_status==0 and not s.driver_fault and not s.joint_fault
        and s.teach_status==0 and all(v>reset_at[0]for v in s.source_times)for s in settled)
    assert not p.reset_wait_active


@pytest.mark.parametrize('scenario',['fault_reappears','temporary_gap'])
def test_recurrence_or_gap_restarts_the_full_stability_dwell(scenario):
    b,p,reset_at,enabled_at,_=rig(scenario)
    p.prepare_normal_boot(.095)
    assert enabled_at[0]-reset_at[0]>=3.0
    assert b.calls.count('reset')==1
    assert not p.reset_wait_active


@pytest.mark.parametrize('scenario',[
    'persistent','uncleared_joint_fault','teach_flag','interrupted',
    'cache_before_reset','cache_after_reset','mixed_cache'])
def test_missing_or_faulted_or_cached_feedback_never_enables(scenario):
    b,p,reset_at,enabled_at,_=rig(scenario)
    expected=RuntimeError if scenario=='cache_before_reset' else TimeoutError
    with pytest.raises(expected):p.prepare_normal_boot(.095)
    assert b.calls==['reset'] and not enabled_at
    assert b.t-reset_at[0]<=10.1 and not p.reset_wait_active


@pytest.mark.parametrize('scenario',['driver_fault','unexpected_status','transport_fault','fault_after_reset'])
def test_protection_and_global_transport_checks_remain_strict(scenario):
    b,p,_,enabled_at,_=rig(scenario)
    with pytest.raises(RuntimeError):p.prepare_normal_boot(.095)
    assert not enabled_at and b.calls.count('reset')==1
    assert not p.reset_wait_active
    with pytest.raises(RuntimeError):
        preparation_healthy(replace(b.read('preflight'),arm_status=5,joint_fault=True))


def test_transition_tolerance_cannot_be_used_by_a_normal_wait():
    b,p,_,_,_=rig('transient')
    p.phase='configure'
    with pytest.raises(ValueError):
        p.wait(lambda s:True,timeout=3,after=b.t,reset_transition=True)
    assert not p.reset_wait_active
