"""Explicit protected first-contact commissioning; never auto-lifts/releases.

General task hardware flags and the incident latch stay unchanged. The caller
must provide fresh scene/path evidence and an actual position-hold test log.
"""
import hashlib,json,math
from pathlib import Path
from .lifecycle import bounded


def verify(proposal,collision,camera,hold_log,root,now,*,latch_path=None):
 root=Path(root).resolve()
 latch=json.loads((Path(latch_path) if latch_path is not None else root/'config/cube_approach_incident_hold.json').read_text())
 scoped=None
 if latch.get('supervised_first_contact_session'):
  from .first_contact_session import verify as verify_session
  scoped=verify_session(latch,root,now)
 if latch.get('protected_descent_motion_suspended',True) and scoped is None:
  raise ValueError('full protected grasp suspended: '+latch.get('protected_descent_reason','continuous descent/reference consistency not qualified'))
 paths=[Path(x).resolve() for x in (proposal,collision,camera,hold_log)]
 for x in paths:x.relative_to(root)
 p,c,cam=[json.loads(x.read_text()) for x in paths[:3]]
 if (p.get('kind')!='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL' or p.get('schema_version')!=2
     or p.get('recorded_replay') is not False or p.get('hardware_execution_permitted') is not False
     or not 0<=now-p['camera_stamp_s']<=300):raise ValueError('new live full-grasp proposal required')
 expected=['set_pregrasp_width','approach_clearance','approach_gate','insert_to_side_grasp','close_on_cube']
 if p.get('task_mode')!='pick-carry-held':
  expected+=['lift','replace','open_release','retreat']
 if [s['phase'] for s in p['stages']]!=expected:raise ValueError('first-contact phase order required')
 for name,digest in p['source_files_sha256'].items():
  f=(root/name).resolve();f.relative_to(root)
  if hashlib.sha256(f.read_bytes()).hexdigest()!=digest:raise ValueError('changed grasp source: '+name)
 required={'config/tcp_nominal_stock.json','config/hand_eye_20261024.json'}
 if not required<=set(p['source_files_sha256']):raise ValueError('TCP and calibration binding required')
 report=Path(p['source_object_report']).resolve();report.relative_to(root)
 if (p['source_files_sha256'].get(str(report.relative_to(root)))!=hashlib.sha256(report.read_bytes()).hexdigest()
     or c.get('object_report_sha256')!=hashlib.sha256(report.read_bytes()).hexdigest()):raise ValueError('object/collision source mismatch')
 scene=json.loads(report.read_text())
 if scene.get('diagnostic_only'):raise ValueError('fixed-table diagnostic cannot authorize contact')
 if scene.get('support_plane_policy')=='LIVE_RGBD' or (scoped and scoped.get('readiness_kind')=='normal_passive_hold'):
  from .sensor_gate import require_report
  require_report(scene,root)
 if (c.get('purpose')!='FULL_GRASP_PHASE_AWARE_OFFLINE_SCREENING' or c.get('model_screening_completed') is not True
     or c.get('proposal_sha256')!=hashlib.sha256(paths[0].read_bytes()).hexdigest()
     or c.get('camera_profile_sha256')!=hashlib.sha256(paths[2].read_bytes()).hexdigest()
     or len(c.get('stages',[]))!=len(expected)
     or any(s.get('geometry_check')!='PASS' or s.get('invalid_states')!=0 for s in c['stages'])):
  raise ValueError('all first-contact phase-aware model checks required')
 if not cam.get('boxes') or not cam.get('meshes'):raise ValueError('camera and mount geometry required')
 rows=[json.loads(l) for l in paths[3].read_text().splitlines()]
 if scoped:
  from .first_contact_session import hold_snapshot
  if paths[3]!=(root/scoped['stop_test_log']).resolve():raise ValueError('different stop-hold proof')
  if scoped.get('readiness_kind')=='normal_passive_hold':
   from .normal_grasp import ready_snapshot
   passed=[dict(data=ready_snapshot(paths[3],now))]
  else:passed=[dict(data=hold_snapshot(paths[3],now))]
 else:
  passed=[x for x in rows if x.get('phase')=='POSITION_HOLD_TRANSPORT_VERIFIED_NOT_SPEED_FAULT_CERTIFIED']
 if (len(passed)!=1 or any(x.get('phase')=='FAILED_NO_AUTOMATIC_RETRY' for x in rows)
     or not 0<=now-paths[3].stat().st_mtime<=1800):raise ValueError('current protected position-hold transport test required')
 s=passed[0]['data']
 if s.get('enabled')!=[True]*6 or (s.get('ctrl_mode'),s.get('arm_status'),s.get('motion_mode'))!=(1,0,1):raise ValueError('hold test state invalid')
 q=bounded(p['start_joints_rad']);last=q
 if max(abs(a-b) for a,b in zip(q,s['joints']))>math.radians(.5):raise ValueError('hold proof is not at current grasp start')
 if not .09<=p['initial_gripper_width_m']<=.10:raise ValueError('initial open jaws required')
 count=0
 for i,stage in enumerate(p['stages'][:5]):
  if i in (0,4):
   if stage['type']!='GRIPPER_PROPOSAL' or not (0. if p.get('target_class')=='bowl' else .006 if p.get('target_class')=='zucchini' else .025)<=stage['target_width_m']<=.10:raise ValueError('bounded jaw target')
  else:
   if max(abs(a-b) for a,b in zip(last,stage['from_joints_rad']))>1e-9:raise ValueError('phase chain mismatch')
   path=stage['command_joints_rad']
   if not 1<=len(path)<=100:raise ValueError('phase command budget')
   for v in path:
    v=bounded(v)
    if max(abs(a-b) for a,b in zip(last,v))>math.radians(1)+1e-8:raise ValueError('joint discontinuity')
    last=v;count+=1
   if max(abs(a-b) for a,b in zip(last,stage['goal_joints_rad']))>1e-9:raise ValueError('phase goal mismatch')
 if count>200:raise ValueError('protected descent command budget')
 # No physical success flag is inferred from model checks or this verifier.
 return p
