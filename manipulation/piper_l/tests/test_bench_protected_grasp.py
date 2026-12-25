import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import pytest
from piper_l_task.bench_protected_grasp import BenchProtectedGrasp,BowlJawSettling
from piper_l_task.bench_failure import TrackingDeviation
from piper_l_task.lifecycle import Snapshot
from piper_l_task.feedback import Sample

@pytest.mark.parametrize('sdk,drift',[(False,False),(True,False),(False,True),(True,True)])
def test_first_contact_runs_only_preparation_descent_close_and_hold(monkeypatch,sdk,drift):
 class Rig:
  t=10.;q=(0.,)*6;width=.0946;events=[];grip_actions=[];arm_phases=[]
  def read(self,phase):
   q=shifted_axis(self.q,.26) if drift and phase=='protected_grasp_hold' and self.t>10. else self.q
   return Snapshot((self.t,)*16,q,q,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
  def sleep(self,dt):self.t+=dt
 r=Rig()
 class Jaws:
  def __init__(self,*a,**k):assert k['force_n']==1
  def enable_hold(self):r.grip_actions.append('enable_at_current_width')
  def open(self,width):r.width=width;r.grip_actions.append('open')
  def close(self,width,compression,*,target_class='yellow_cube'):
   assert target_class=='yellow_cube'
   assert r.arm_phases==['PROTECTED_CONTINUOUS_DESCENT_HELD']
   assert compression==.002;r.width=width-.001;r.grip_actions.append('close');return dict(width_m=r.width,contact_candidate=True,object_lift_verified=False)
 monkeypatch.setattr('piper_l_task.bench_protected_grasp.CubeGripper',Jaws)
 def follow(self,plan,**kw):
  assert plan['execution_mode']=='timed_stream'
  assert len(plan['command_joints_rad'])==3
  r.q=tuple(plan['goal_joints_rad']);r.arm_phases.append(kw['completed_phase'])
 monkeypatch.setattr(BenchProtectedGrasp,'follow_no_contact',follow)
 p=dict(start_joints_rad=list(r.q),stages=[dict(target_width_m=r.width)]+[dict(from_joints_rad=[0.]*6,goal_joints_rad=[0.]*6,command_joints_rad=[[0.]*6],phase=n) for n in ['approach_clearance','approach_gate','insert_to_side_grasp']]+[dict(target_width_m=.048)])
 c=BenchProtectedGrasp(r,r.read,clock=lambda:r.t,sleep=r.sleep,emit=lambda event,d:r.events.append((event,d)),speed_percent=1)
 c.use_sdk_checked_waypoints=sdk
 if drift:
  with pytest.raises(RuntimeError,match='SDK grasp controller/motor hold position drift' if sdk else 'grasp hold drift'):
   c.first_contact(p,lambda:Sample(r.t,('width',r.width,.6,64),''))
  assert 'PROTECTED_GRIP_CONTACT_HELD_NO_LIFT' not in [event for event,_ in r.events]
  return
 c.first_contact(p,lambda:Sample(r.t,('width',r.width,.6,64),''))
 assert r.grip_actions==['enable_at_current_width','close'];assert r.arm_phases==['PROTECTED_CONTINUOUS_DESCENT_HELD']
 assert r.events[-1][0]=='PROTECTED_GRIP_CONTACT_HELD_NO_LIFT'
 assert r.events[-1][1]['lift_executed'] is False and r.events[-1][1]['physical_grasp_verified'] is False
 assert c.expected_jaw_width is None


def bowl_arm():
 from piper_l_task.model import PiperLModel
 root=Path(__file__).resolve().parents[1]
 model=PiperLModel(flange_from_tcp=json.loads((root/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
 q=tuple(map(math.radians,(99.47,123.06,-48.78,19.95,19.18,100.1)))
 anchor=Snapshot((10.,)*16,q,q,q,(True,)*6,ctrl_mode=1,motion_mode=1)
 anchor=replace(anchor,velocities=(0.,)*6)
 clock=SimpleNamespace(now=10.)
 guard=BowlJawSettling(SimpleNamespace(clock=lambda:clock.now),anchor,model,
    dict(normal=[0,0,1],table_offset_m=.5))
 return guard,anchor,clock


def shifted_axis(joints,delta_deg,axis=4):
 values=list(joints)
 values[axis]+=math.radians(delta_deg)
 return tuple(values)


def test_bowl_contact_allows_measured_deflection_only_after_command_and_requires_dwell():
 guard,anchor,clock=bowl_arm()
 shifted=shifted_axis(anchor.joints,.26)
 with pytest.raises(TrackingDeviation,match='hold position drift'):
  guard.check(replace(anchor,joints=shifted))
 guard.sent_at=clock.now
 for dt in (.05,.10,.20,.30,.40,.50,.60,.72):
  clock.now=10.+dt
  guard.check(replace(anchor,source_times=(clock.now,)*16,joints=shifted if dt>=.20 else anchor.joints))
  assert guard.ready is (dt==.72)


@pytest.mark.parametrize('kind,error', [
 ('out_of_envelope','joint tracking corridor'),('oscillating','did not settle'),
 ('repeated','CAN/mode/enable'),('stale','CAN/mode/enable'),('disabled','CAN/mode/enable'),
])
def test_bowl_contact_drift_and_bad_feedback_remain_blocking(kind,error):
 guard,anchor,clock=bowl_arm()
 guard.sent_at=clock.now
 with pytest.raises(TrackingDeviation,match=error):
  for index in range(1,35):
   clock.now=10.+.05*index
   shifted=shifted_axis(anchor.joints,.51 if kind=='out_of_envelope' else (.22 if index%2 else 0.))
   t=10. if kind=='repeated' else clock.now-.31 if kind=='stale' else clock.now
   sample=replace(anchor,source_times=(t,)*16,joints=shifted,
                  enabled=(False,)*6 if kind=='disabled' else anchor.enabled)
   guard.check(sample)


def test_bowl_uses_geometry_for_measured_contact_kick_and_rejects_joint_or_tcp_excursion():
 guard,anchor,_=bowl_arm()
 guard.check_envelope(replace(anchor,joints=shifted_axis(anchor.joints,.26),
                                      motors=shifted_axis(anchor.motors,.401)))
 with pytest.raises(TrackingDeviation,match='joint tracking corridor'):
  guard.check_envelope(replace(anchor,motors=shifted_axis(anchor.motors,.51)))
 with pytest.raises(TrackingDeviation,match='TCP moved'):
  guard.check_envelope(replace(anchor,joints=shifted_axis(anchor.joints,.48,axis=1)))
 guard.support_offset=-1.
 with pytest.raises(TrackingDeviation,match='finger clearance'):
  guard.check_envelope(anchor)
