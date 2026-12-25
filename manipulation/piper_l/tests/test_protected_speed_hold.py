import math
from dataclasses import replace
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.bench_failure import protected_speed_position_hold,ReportedSpeedLimitExceeded

class Rig:
 def __init__(self):
  self.t=10.14;self.targets=[];self.events=[];self.fault=None
  self.history=[self.state(10+i*.02,i==7) for i in range(8)]
 def state(self,t,high=False):return Snapshot((t,)*16,(0.,)*6,(0.,)*6,(0.,)*4+(math.radians(28 if high else 0),0.),(True,)*6,ctrl_mode=1,motion_mode=1)
 def read(self,_):
  s=self.state(self.t,self.fault=='persistent_speed')
  if self.fault=='motion':s=replace(s,motors=(.01,)*6)
  if self.fault=='driver':s=replace(s,driver_fault=True)
  if self.fault=='stale':raise ValueError('stale')
  return s
 def move_j(self,v):self.targets.append(v)
 def sleep(self,dt):self.t+=dt
 def run(self):return protected_speed_position_hold(ReportedSpeedLimitExceeded(),self.history,self.read,self,clock=lambda:self.t,sleep=self.sleep,emit=lambda p,s:self.events.append(p))

def test_quiet_reported_speed_fault_freezes_at_measured_position_and_stops_task():
 r=Rig();assert r.run();assert r.targets==[[0.]*6];assert r.events[-1]=='SPEED_FAULT_POSITION_HOLD_VERIFIED_TASK_STOPPED'

@pytest.mark.parametrize('fault',['motion','driver','stale','persistent_speed'])
def test_moving_faulty_or_persistent_speed_cannot_claim_hold(fault):
 r=Rig();r.fault=fault;assert not r.run();assert 'SPEED_FAULT_POSITION_HOLD_VERIFIED_TASK_STOPPED' not in r.events

def test_moving_history_is_rejected_without_sending_hold():
 r=Rig();r.history[-1]=replace(r.history[-1],motors=(.02,)*6);assert not r.run();assert not r.targets

def test_new_preflight_sample_cannot_replace_the_fault_anchor():
 r=Rig();original=r.read
 def read(phase):
  s=original(phase)
  if phase=='speed_stop_preflight':s=replace(s,joints=(.01,)*6);r.history.append(s)
  return s
 r.read=read
 assert not r.run();assert not r.targets

def test_bounded_deceleration_is_not_mistaken_for_stationary_hold_drift():
 r=Rig();start=r.t;original=r.read
 def read(phase):
  s=original(phase)
  if phase=='speed_stop_preflight':return s
  delta=math.radians(.172)*min(1.,(r.t-start)/.08)
  return replace(s,motors=(0.,)*4+(-delta,0.))
 r.read=read
 assert r.run()
 assert r.t-start>=.5

def test_stop_displacement_beyond_existing_half_degree_corridor_is_rejected():
 r=Rig();start=r.t;original=r.read
 def read(phase):
  s=original(phase)
  if phase=='speed_stop_preflight':return s
  return replace(s,motors=(0.,)*4+(math.radians(.6)*min(1.,(r.t-start)/.1),0.))
 r.read=read
 assert not r.run()
