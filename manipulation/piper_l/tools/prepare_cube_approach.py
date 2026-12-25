#!/usr/bin/env python3
"""Compile only the first D1 descent phase into a no-contact checked-path request."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.cube_approach import KIND,validate_geometry

def main():
 p=argparse.ArgumentParser(description=__doc__)
 for x in ('proposal','object-report','camera-profile','output'):p.add_argument('--'+x,type=Path,required=True)
 a=p.parse_args();out=a.output.resolve()
 if out.exists():raise FileExistsError(out)
 proposal=json.loads(a.proposal.read_text());scene=json.loads(a.object_report.read_text())
 if (proposal.get('kind')!='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL' or proposal.get('recorded_replay') is not False
     or proposal.get('hardware_execution_permitted') is not False):raise ValueError('new live offline proposal required')
 if proposal['start_joints_rad']!=scene['actual_start_joints_rad']:raise ValueError('proposal/scene start mismatch')
 sources=dict(proposal['source_files_sha256'])
 for name,digest in sources.items():
  f=(ROOT/name).resolve();f.relative_to(ROOT)
  if hashlib.sha256(f.read_bytes()).hexdigest()!=digest:raise ValueError('source changed')
 rel=str(a.object_report.resolve().relative_to(ROOT))
 if sources.get(rel)!=hashlib.sha256(a.object_report.read_bytes()).hexdigest():raise ValueError('wrong object report')
 stage=proposal['stages'][1]
 if stage['phase']!='approach_clearance' or stage['type']!='ARM_JOINT_PROPOSAL':raise ValueError('first no-contact phase required')
 source=out.with_suffix('.source.json');camera=source.with_suffix('.camera.json');camera.write_bytes(a.camera_profile.read_bytes())
 source.write_text(json.dumps(dict(operation='APPROACH_ABOVE_CUBE',proposal=str(a.proposal.resolve()),phase=stage['phase']),indent=2))
 tcp=ROOT/'config/tcp_nominal_stock.json';model=PiperLModel(flange_from_tcp=json.loads(tcp.read_text())['flange_from_tcp']);top=np.array(scene['object_geometry']['surface_center_m']);n=np.array(scene['table']['normal']);path=stage['command_joints_rad'];q=proposal['start_joints_rad']
 for f in [a.proposal.resolve(),source,camera,ROOT/'piper_l_task/cube_approach.py',ROOT/'piper_l_task/bench_cube_approach.py',ROOT/'piper_l_task/bench_tabletop_descent.py']:
  sources[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
 plan=dict(kind=KIND,operation='APPROACH_ABOVE_CUBE',units='m_rad',execution_mode='incremental_1deg',source_plan=str(source),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),source_hashes=sources,command_path_collision_check=str(out.with_suffix('.collision.json')),camera_stamp_s=proposal['camera_stamp_s'],start_joints_rad=q,goal_joints_rad=path[-1],command_joints_rad=path,gripper_width_m=proposal['initial_gripper_width_m'],minimum_tcp_above_cube_m=min(float((model.fk(v)[:3,3]-top)@n) for v in [q]+path),cube_top_base_m=top.tolist(),table=scene['table'],cube_envelope_radius_m=.045,cube_envelope_height_m=.065,end_tcp_base_m=model.fk(path[-1])[:3,3].tolist(),speed_percent=1,gripper_operation=False,hardware_execution=False)
 validate_geometry(plan,model);out.write_text(json.dumps(plan,indent=2));print(json.dumps(dict(commands=len(path),final_clearance_mm=float((model.fk(path[-1])[:3,3]-top)@n)*1000,hardware_execution=False)))
if __name__=='__main__':main()
