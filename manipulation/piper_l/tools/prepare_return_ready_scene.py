#!/usr/bin/env python3
"""Fresh stationary scene + successful release proof -> return-ready scene.

Only obstacle localisation may use a RGB ray/known-height hint, with a padded
cylinder. It is never used for a new grasp or as an exact measured cube pose.
"""
import argparse,hashlib,json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.return_ready import completed_task,check_current,empty_obstacle
from piper_l_task.height_calibration import read_profile,refine_hand_eye,apply_near_depth,_checked_table_points
from piper_l_task.workcell_table import check
from piper_l_task.tabletop import camera_transform,points_from_depth,table_plane
from piper_l_task.rgbd_record import validate_record
from piper_l_task.model import PiperLModel
from check_payload_follow import detect


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('task','observation','output'):p.add_argument('--'+n,type=Path,required=True)
    p.add_argument('--allow-recorded',action='store_true',help='offline diagnostic only; never execute')
    a=p.parse_args();result,proposal,end=completed_task(a.task,ROOT)
    obs=a.observation.resolve();s=json.loads((obs/'sample.json').read_text());check_current(s,end)
    if not a.allow_recorded and not 0<=time.time()-s['camera_stamp_s']<=120:raise ValueError('fresh actual start required')
    m=json.loads((obs/'metadata.json').read_text());profile=Path(result['table_profile']).resolve()
    cal=read_profile(profile,ROOT);tcp=ROOT/'config/tcp_nominal_stock.json'
    model=PiperLModel(flange_from_tcp=json.loads(tcp.read_text())['flange_from_tcp'])
    hand=refine_hand_eye(json.loads((ROOT/'config/hand_eye_20261024.json').read_text()),cal)
    camera=camera_transform(s,m,hand);color,raw=validate_record(obs/'rgbd.npz',m);k=m['intrinsics']
    bbox=detect(color,raw,m,result.get('object','yellow_cube'))
    depth=apply_near_depth(raw,m,s,cal)
    vv,uu=np.indices(depth.shape);x0,y0,x1,y1=bbox
    ring=(uu>=x0-100)&(uu<=x1+100)&(vv>=y0-100)&(vv<=y1+100)
    ring&=~((uu>=x0-20)&(uu<=x1+20)&(vv>=y0-20)&(vv<=y1+20))
    if cal.get('support_plane_policy')=='LIVE_RGBD':
        plane=table_plane(depth,k,camera,legacy_desktop_roi=False,support_mask=ring,
            orientation_depth_m=(raw.astype(float)*m['depth_scale_m'] if cal.get('normal_estimator')=='factory_depth_orientation_calibrated_offset' else None))
        n=np.asarray(plane['normal']);d=plane['offset_m']
    else:
        # Only historical completed desktop cycles use the original reference.
        n,d=check(cal['workcell_table_reference'],model.fk(s['joints_rad']),ROOT)
        points,_,_=points_from_depth(depth,k,camera,ring,stride=2)
        plane=_checked_table_points(points,n,d,assumption='legacy completed fixed-workcell task',source='return_ready_live_table')
    u,v=(np.array(bbox[:2])+np.array(bbox[2:]))/2
    ray=camera[:3,:3]@np.array([(u-k['cx'])/k['fx'],(v-k['cy'])/k['fy'],1.])
    height=proposal['cube']['dimensions_m'][2]
    denominator=ray@n
    if denominator>=-.1:raise ValueError('RGB obstacle ray not facing support plane')
    t=(height-d-camera[:3,3]@n)/denominator
    if not .05<=t<=1.:raise ValueError('RGB obstacle hint outside current workspace')
    top=camera[:3,3]+t*ray
    # A larger obstacle, never a smaller cube to make a return pass.
    radius=float(np.linalg.norm(proposal['cube']['dimensions_m'][:2])/2+.02)
    obstacle=empty_obstacle(top,n,radius,height+.006)
    camera_profile=Path(result['camera_profile']).resolve()
    files=[obs/'sample.json',obs/'metadata.json',obs/'rgbd.npz',a.task.resolve()/'result.json',
        a.task.resolve()/'carry_execute.jsonl',a.task.resolve()/'carry_return.json',profile,camera_profile,tcp,
        ROOT/'config/hand_eye_20261024.json',ROOT/'piper_l_task/return_ready.py',Path(__file__).resolve()]
    files+=list(ROOT/name for name in cal['source_sha256'])
    scene=dict(kind='PIPER_L_NORMAL_RETURN_READY_SCENE',start_joints_rad=s['joints_rad'],gripper_width_m=s['gripper_width_m'],
        table=plane,cube_top_base_m=top.tolist(),cube_envelope_radius_m=radius,cube_envelope_height_m=obstacle['height_m'],
        camera_stamp_s=s['camera_stamp_s'],camera_profile=str(camera_profile),
        source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
        recorded_replay=bool(a.allow_recorded),hardware_execution=False,gripper_operation=False)
    if cal.get('support_plane_policy')=='LIVE_RGBD':
        scene['normal_task_sensor_profile']=dict(file=str(profile.relative_to(ROOT)),sha256=hashlib.sha256(profile.read_bytes()).hexdigest())
    with a.output.open('x') as f:json.dump(scene,f,indent=2)
    print(json.dumps(dict(status='RETURN_READY_SCENE_ONLY',obstacle_radius_m=radius)))


if __name__=='__main__':main()
