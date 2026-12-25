#!/usr/bin/env python3
"""Bounded J6+8/return audit using existing single-axis bench; no reset/enable/jaws."""
import argparse,json,math,hashlib,os,subprocess,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.board_depth_audit import require_unoccluded
from piper_l_task.tool_geometry import stock_gripper_geometry
from piper_l_task.tip_clearance import stl_vertices
import cv2

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--axis',type=int,choices=(5,6),default=6);p.add_argument('--delta-deg',type=int,choices=(-8,8,16),default=8);p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='');a=p.parse_args()
 if (a.axis,a.delta_deg) not in ((5,-8),(5,8),(6,8),(6,16)):p.error('only reviewed wrist audit variations supported')
 if a.execute and a.confirm!='SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT':p.error('supervised no-contact authorization required')
 out=a.output.resolve();out.relative_to(ROOT);out.mkdir(exist_ok=False)
 env=dict(os.environ);env['PYTHONPATH']='/home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages'+os.pathsep+env.get('PYTHONPATH','')
 def run(py,tool,*args):subprocess.run([py,str(ROOT/'tools'/tool),*map(str,args)],cwd=ROOT,env=env,check=True)
 system='/usr/bin/python3';sdk='/home/liuzeqi/.venvs/piper-l-readonly/bin/python'
 run(system,'collect_hand_eye_sample.py','--output',out/'baseline')
 run(system,'collect_hand_eye_sample.py','--rgbd-only','--output',out/'scene')
 run('/home/liuzeqi/miniconda3/envs/isaaclab/bin/python','analyze_tabletop.py','--observation',out/'scene')
 s=json.loads((out/'scene/sample.json').read_text());scene=json.loads((out/'scene/analysis/report.json').read_text());q=s['joints_rad'];g=q.copy();g[a.axis-1]+=math.radians(a.delta_deg)
 # Restricted current hover, positive J6 (never cross its ambiguous zero).
 if not (math.radians(70)<q[4]<math.radians(85) and math.radians(2)<q[5]<math.radians(10)):raise ValueError('outside reviewed wrist audit start')
 count=abs(a.delta_deg)*2;dense=[[u+(v-u)*i/count for u,v in zip(q,g)] for i in range(1,count+1)]
 model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']);n=np.array(scene['table']['normal']);top=np.array(scene['object_geometry']['surface_center_m']);clearance=min(float((model.fk(j)[:3,3]-top)@n) for j in [q]+dense)
 if clearance<.055:raise ValueError('no-contact clearance insufficient')
 baseline=json.loads((out/'baseline/sample.json').read_text());C=np.array(json.loads((ROOT/'config/hand_eye_20261024.json').read_text())['flange_from_camera_optical']);F=PiperLModel(flange_from_tcp=np.eye(4));B=np.array(baseline['base_from_flange'])@C@np.array(baseline['camera_optical_from_board']);k=json.loads((out/'scene/metadata.json').read_text())['intrinsics'];obj=np.c_[np.mgrid[0:11,0:8].T.reshape(-1,2)*.006,np.zeros(88),np.ones(88)]
 occluders=[]
 for index,frame in enumerate(stock_gripper_geometry(s['gripper_width_m'])['flange_from_fingers'],1):
  vertices=stl_vertices(ROOT/f'vendor/assets/agx_gripper/meshes/gripper_link{index}.stl');P=np.linalg.inv(C)@frame;xyz=vertices@P[:3,:3].T+P[:3,3];xyz=xyz[xyz[:,2]>.02];pixels=np.c_[k['fx']*xyz[:,0]/xyz[:,2]+k['cx'],k['fy']*xyz[:,1]/xyz[:,2]+k['cy']];occluders.append(cv2.convexHull(pixels.astype(np.float32)))
 for j in [q]+dense:
  points=(np.linalg.inv(F.fk(j)@C)@B@obj.T).T
  uv=np.c_[k['fx']*points[:,0]/points[:,2]+k['cx'],k['fy']*points[:,1]/points[:,2]+k['cy']]
  if points[:,2].min()<.18 or min(uv[:,0].min(),uv[:,1].min(),k['width']-uv[:,0].max(),k['height']-uv[:,1].max())<15:raise ValueError('predicted board clipping or near-depth limit; no motion')
  require_unoccluded(uv,occluders)
 source=out/'source.json';source.write_text(json.dumps(dict(purpose=f'J{a.axis}_{a.delta_deg}_EXTRINSIC_AUDIT',observation=str(out/'scene'),hardware_execution=False)))
 cam=source.with_suffix('.camera.json');cam.write_bytes((ROOT/'output/d1_cube_no_contact_20261102_173517_404593/coarse/analysis/plan_with_mount.camera.json').read_bytes())
 files=[ROOT/'config/hand_eye_20261024.json',ROOT/'config/tcp_nominal_stock.json',ROOT/'vendor/camera_mount_registered/registration.json',ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl',out/'scene/sample.json',out/'scene/analysis/report.json',cam]
 manifest=out/'manifest.json';plan=dict(kind='TABLETOP_NO_CONTACT_HOVER',units='m_rad',execution_mode='continuous_segments',start_joints_rad=q,goal_joints_rad=g,command_joints_rad=[g],uncompressed_command_joints_rad=dense,minimum_tcp_above_cube_m=clearance,cube_top_base_m=top.tolist(),table=scene['table'],gripper_width_m=s['gripper_width_m'],gripper_operation=False,camera_stamp_s=s['camera_stamp_s'],source_plan=str(source),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},command_path_collision_check=str(out/'manifest.collision.json'),hardware_execution=False)
 manifest.write_text(json.dumps(plan,indent=2));run(system,'run_calibration_collision_check.py','--hover-manifest',manifest,'--output',out/'manifest.collision.json')
 if not a.execute:return
 args=['--channel','can0','--stage','tabletop-hover','--hover-plan',manifest,'--speed-percent','1','--execute','--confirm',a.confirm]
 run(sdk,'run_bench_home.py',*args,'--output',out/'outbound.jsonl')
 try:run(system,'collect_hand_eye_sample.py','--reference-sample',out/'baseline/sample.json','--output',out/'turned')
 finally:run(sdk,'run_bench_home.py',*args,'--hover-return','--output',out/'return.jsonl')
 run(system,'collect_hand_eye_sample.py','--reference-sample',out/'baseline/sample.json','--output',out/'returned')
 from scipy.spatial.transform import Rotation
 c=np.array(json.loads((ROOT/'config/hand_eye_20261024.json').read_text())['flange_from_camera_optical']);poses=[]
 for label in ('baseline','turned','returned'):
  x=json.loads((out/label/'sample.json').read_text());poses.append(np.array(x['base_from_flange'])@c@np.array(x['camera_optical_from_board']))
 result=dict(calibration_modified=False,gripper_operated=False,observations=[])
 for label,T in zip(('turned','returned'),poses[1:]):result['observations'].append(dict(label=label,translation_change_mm=float(np.linalg.norm(T[:3,3]-poses[0][:3,3])*1000),rotation_change_deg=float(np.degrees(Rotation.from_matrix(poses[0][:3,:3].T@T[:3,:3]).magnitude()))))
 (out/'comparison.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
if __name__=='__main__':main()
