#!/usr/bin/env python3
"""Prepare a2degree out-and-back trajectory commissioning path, never execute."""
import argparse,hashlib,json,math,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.trajectory_stream import validate_short_commissioning


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',required=True,type=Path)
    p.add_argument('--scene-report',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    sample_path=(a.observation/'sample.json').resolve();s=json.loads(sample_path.read_text())
    scene=json.loads(a.scene_report.read_text());start=np.array(s['joints_rad'])
    delta=np.radians([0,2,-2,0,1,0])
    points=[(start+f*delta).tolist() for f in np.linspace(0,1,9)[1:]]
    points+=[(start+f*delta).tolist() for f in np.linspace(1,0,9)[1:]]
    tcp_path=ROOT/'config/tcp_nominal_stock.json';model=PiperLModel(flange_from_tcp=json.loads(tcp_path.read_text())['flange_from_tcp'])
    top=np.array(scene['object_geometry']['surface_center_m']);n=np.array(scene['table']['normal'])
    clearances=[float((model.fk(q)[:3,3]-top)@n) for q in [start]+points]
    if min(clearances)<.10:raise ValueError('commissioning path must remain100mm above cube')
    source=a.output.with_suffix('.source.json');camera=source.with_suffix('.camera.json')
    camera.write_bytes(a.camera_profile.read_bytes())
    source.write_text(json.dumps(dict(purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',
        start=s,maximum_axis_excursion_deg=2.,return_to_start=True,gripper_operation=False),indent=2)+'\n')
    files=[sample_path,a.scene_report.resolve(),tcp_path,model.urdf,ROOT/'config/hand_eye_20261024.json',
        ROOT/'vendor/camera_mount_registered/registration.json',ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl',camera.resolve()]
    plan=dict(kind='TABLETOP_NO_CONTACT_HOVER',purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',
        execution_mode='timed_stream',units='m_rad',start_joints_rad=start.tolist(),
        goal_joints_rad=start.tolist(),command_joints_rad=points,
        source_plan=str(source.resolve()),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
        command_path_collision_check=str(a.output.resolve().with_suffix('.collision.json')),
        camera_stamp_s=s['camera_stamp_s'],gripper_width_m=s['gripper_width_m'],
        minimum_tcp_above_cube_m=min(clearances),cube_top_base_m=top.tolist(),table=scene['table'],
        speed_percent=a.speed_percent,gripper_operation=False,hardware_execution=False)
    validate_short_commissioning(plan)
    a.output.write_text(json.dumps(plan,indent=2)+'\n')
    print(json.dumps(dict(command_path_samples=len(points),axis_excursion_deg=[0,2,-2,0,1,0],
        return_to_start=True,minimum_tcp_above_cube_m=min(clearances),hardware_execution=False)))


if __name__=='__main__':main()
