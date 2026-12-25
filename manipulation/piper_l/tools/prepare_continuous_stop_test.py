#!/usr/bin/env python3
"""Clip a fresh full-grasp proposal to10mm for requested-stop commissioning."""
import argparse,hashlib,json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.stop_commissioning import validate

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ('proposal','camera-profile','output'):ap.add_argument('--'+name,type=Path,required=True)
    a=ap.parse_args();out=a.output.resolve()
    if out.exists():raise FileExistsError(out)
    p=json.loads(a.proposal.read_text())
    if p.get('recorded_replay') is not False or not 0<=time.time()-p['camera_stamp_s']<=300:raise ValueError('fresh live proposal required')
    for name,digest in p['source_files_sha256'].items():
        if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest:raise ValueError('changed source '+name)
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    start=p['start_joints_rad'];pose=model.fk(start);n=np.array(p['cube']['normal']);top=np.array(p['cube']['top_base_m'])
    path=[];clearance=[]
    for q in p['stages'][1]['command_joints_rad']:
        actual=model.fk(q);down=float((pose[:3,3]-actual[:3,3])@n)
        if down>.0100001:break
        if down<-.0001 or np.linalg.norm((actual[:3,3]-pose[:3,3])+down*n)>.002:raise ValueError('descent corridor')
        path.append(q);clearance.append(float((actual[:3,3]-top)@n))
    if not path:raise ValueError('no bounded descent')
    source=out.with_suffix('.source.json');camera=source.with_suffix('.camera.json')
    camera.write_bytes(a.camera_profile.read_bytes());source.write_bytes(a.proposal.read_bytes())
    files=[a.proposal.resolve(),source,camera,ROOT/'tools/prepare_continuous_stop_test.py',ROOT/'piper_l_task/stop_commissioning.py']
    hashes=dict(p['source_files_sha256']);hashes.update({str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    manifest=dict(kind='TABLETOP_NO_CONTACT_HOVER',purpose='CONTROLLED_DESCENT_STOP_COMMISSIONING',
        units='m_rad',execution_mode='timed_stream',source_plan=str(source),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        source_hashes=hashes,command_path_collision_check=str(out.with_suffix('.collision.json')),
        camera_stamp_s=p['camera_stamp_s'],start_joints_rad=start,goal_joints_rad=path[-1],command_joints_rad=path,
        gripper_width_m=p['initial_gripper_width_m'],minimum_tcp_above_cube_m=min(clearance),maximum_descent_m=.01,
        cube_top_base_m=top.tolist(),table=dict(normal=n.tolist(),offset_m=p['cube']['table_offset_m']),
        speed_percent=1,gripper_operation=False,hardware_execution=False)
    validate(manifest);out.write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps(dict(points=len(path),minimum_clearance_mm=1000*min(clearance),gripper_operation=False)))
if __name__=='__main__':main()
