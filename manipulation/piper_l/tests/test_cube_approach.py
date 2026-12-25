import copy,json
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.model import PiperLModel
from piper_l_task.full_grasp_offline import build_proposal
from piper_l_task.cube_approach import KIND,validate_geometry
from piper_l_task.bench_cube_approach import BenchCubeApproach
from piper_l_task.lifecycle import Snapshot

def scene():
 root=Path(__file__).resolve().parents[1];m=PiperLModel(flange_from_tcp=json.loads((root/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
 q=np.radians([89.932,115.617,-101.274,.945,79.132,3.147]);pose=m.fk(q);n=np.array([0.,0.,1.]);top=pose[:3,3]-[0,0,.113];obj=np.eye(4);obj[:3,3]=top-[0,0,.025]
 cube=dict(pose_base=obj.tolist(),dimensions_m=[.05,.05,.05],top_base_m=top.tolist(),normal=n.tolist(),table_offset_m=-(top[2]-.05))
 p=build_proposal(m,q,top,n,cube_width_m=.05,initial_opening_m=.0946,cube=cube);path=p['stages'][1]['command_joints_rad']
 plan=dict(kind=KIND,operation='APPROACH_ABOVE_CUBE',units='m_rad',gripper_operation=False,speed_percent=1,hardware_execution=False,start_joints_rad=q.tolist(),goal_joints_rad=path[-1],command_joints_rad=path,gripper_width_m=.0946,table={'normal':n.tolist()},cube_top_base_m=top.tolist(),minimum_tcp_above_cube_m=.045,cube_envelope_radius_m=.045,cube_envelope_height_m=.065)
 return m,plan

def test_approach_stops_above_cube_without_touch_or_gripper_commands(monkeypatch):
 m,p=scene();assert validate_geometry(p,m)==pytest.approx(.045,abs=.001)
 monkeypatch.setattr('piper_l_task.bench_cube_approach.validate_contract',lambda plan,root:validate_geometry(plan,m))
 class Rig:
  t=10.;q=tuple(p['start_joints_rad']);targets=[];events=[]
  def read(self,_):return Snapshot((self.t,)*16,self.q,self.q,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
  def sleep(self,dt):self.t+=dt
  def tabletop_view_ready(self):return True
  def set_speed_percent(self,v):assert v==1
  def set_motion_mode(self,v):assert v=='j'
  def move_j(self,v):self.q=tuple(v);self.targets.append(v)
 r=Rig();b=BenchCubeApproach(r,r.read,clock=lambda:r.t,sleep=r.sleep,emit=lambda e,_:r.events.append(e),speed_percent=1);b.approach(p)
 assert r.events[-1]=='D1_CUBE_APPROACH_ABOVE_TARGET_HELD';assert len(r.targets)==len(p['command_joints_rad'])

@pytest.mark.parametrize('fault',['target','narrow_jaws','grip','speed','metadata','jump'])
def test_unreviewed_approach_is_refused(fault):
 m,p=scene()
 if fault=='target':p['cube_top_base_m'][2]+=.06
 if fault=='narrow_jaws':p['gripper_width_m']=.05
 if fault=='grip':p['gripper_operation']=True
 if fault=='speed':p['speed_percent']=5
 if fault=='metadata':p['minimum_tcp_above_cube_m']=.1
 if fault=='jump':p['command_joints_rad'][0][1]+=.1
 with pytest.raises(ValueError):validate_geometry(p,m)

def test_sdk_contract_rejects_a_path_changed_after_source_planning(tmp_path):
 import hashlib
 from piper_l_task.cube_approach import validate_contract
 _,p=scene();source=tmp_path/'source.json';proposal=tmp_path/'proposal.json'
 proposal.write_text(json.dumps(dict(start_joints_rad=p['start_joints_rad'],stages=[{},dict(phase='approach_clearance',command_joints_rad=p['command_joints_rad'],achieved_tcp_clearance_m=.045)])))
 source.write_text(json.dumps(dict(proposal=str(proposal))))
 p['source_plan']=str(source);p['source_hashes']={x.name:hashlib.sha256(x.read_bytes()).hexdigest() for x in (source,proposal)}
 validate_contract(p,tmp_path)
 p['command_joints_rad'][0][0]+=.00001
 with pytest.raises(ValueError,match='commands differ'):validate_contract(p,tmp_path)

def test_known_droop_incident_latches_new_approach_before_transport(tmp_path):
 from piper_l_task.cube_approach import verify_manifest
 (tmp_path/'config').mkdir();(tmp_path/'config/cube_approach_incident_hold.json').write_text('{"motion_suspended":true}')
 with pytest.raises(ValueError,match='suspended after observed droop'):verify_manifest(tmp_path/'unused.json',tmp_path,0)
