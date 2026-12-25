import math
from dataclasses import replace
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.bench_failure import stop_moving_speed_event,ReportedSpeedLimitExceeded,SPEED_STOP_STAGES

class Rig:
    def __init__(self):
        self.t=10.14;self.actions=[];self.events=[];self.fault=None
        self.history=[self.state(10+i*.02,math.radians(i*.08),high=i==7)for i in range(8)]
        self.origin=self.history[-1].joints
    def state(self,t,q,high=False):
        return Snapshot((t,)*16,(0,0,0,0,q,0),(0,0,0,0,q,0),
            (0,0,0,0,math.radians(28 if high else 0),0),(True,)*6,ctrl_mode=1,motion_mode=1)
    def read(self,phase):
        elapsed=max(0,self.t-10.14);q=self.origin[4]+math.radians(.2)*min(1,elapsed/.08)
        s=self.state(self.t,q,high=self.fault=='persistent')
        if self.fault=='driver':s=replace(s,driver_fault=True)
        if self.fault=='lost':raise ValueError('stale CAN')
        if self.fault=='drift':s=replace(s,motors=(0,0,0,0,self.origin[4]+math.radians(1),0))
        return s
    def set_speed_percent(self,v):self.actions.append(('speed',v))
    def move_j(self,q):self.actions.append(('hold',q))
    def set_motion_mode(self,v):self.actions.append(('mode',v))
    def sleep(self,dt):self.t+=dt
    def run(self):return stop_moving_speed_event(ReportedSpeedLimitExceeded(),self.history,self.read,self,clock=lambda:self.t,sleep=self.sleep,emit=lambda p,s:self.events.append(p))


def test_actual_motion_can_be_braked_without_mislabeling_it_stationary_or_resuming():
    r=Rig();assert r.run()
    assert [a[0]for a in r.actions]==['speed','hold','mode']
    assert r.events[-1]=='MOVING_SPEED_FAULT_HOLD_VERIFIED_TASK_STOPPED'


@pytest.mark.parametrize('fault',['persistent','driver','lost','drift'])
def test_faults_or_failure_to_decelerate_cannot_claim_holding(fault):
    r=Rig();r.fault=fault;assert not r.run()
    assert 'MOVING_SPEED_FAULT_HOLD_VERIFIED_TASK_STOPPED' not in r.events


def test_discontinuous_history_is_not_a_hold_candidate():
    r=Rig();r.history[-1]=replace(r.history[-1],motors=(.1,)*6)
    assert not r.run() and not r.actions


def test_observation_and_grasp_share_fault_handling_scope():
    assert {'tabletop-hover','tabletop-observe','protected-first-grasp','protected-carry-return'}<=SPEED_STOP_STAGES
