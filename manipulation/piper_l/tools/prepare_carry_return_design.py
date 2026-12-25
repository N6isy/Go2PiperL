#!/usr/bin/env python3
"""Current held CAN pose + confirmed contact -> D1 carry-return DESIGN only."""
import argparse,hashlib,json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.carry_return import vertical_path
from piper_l_task.model import PiperLModel
from piper_l_task.object_grasp import body_from_report as cube_from_report

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('state-observation','contact-log','object-report','camera-profile','output'):
        p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--pick-place-only',action='store_true',help='lift and replace; no transport posture')
    p.add_argument('--carry-only',action='store_true',help='lift -> single loaded carry -> held endpoint')
    p.add_argument('--lift-mm',type=float,default=100.)
    a=p.parse_args()
    if a.carry_only and a.pick_place_only:p.error('choose one carry task mode')
    s=json.loads((a.state_observation/'sample.json').read_text())
    if not 0<=time.time()-s['camera_stamp_s']<=300:raise ValueError('current held state required')
    from piper_l_task.held_revalidation import contact_and_pose
    held,held_pose=contact_and_pose(a.contact_log,ROOT,time.time())
    if not held['contact_candidate'] or abs(s['gripper_width_m']-held['width_m'])>.004:
        raise ValueError('same feedback-verified held cube required')
    obj=json.loads(a.object_report.read_text());cube=cube_from_report(obj)
    tcp=ROOT/'config/tcp_nominal_stock.json';model=PiperLModel(flange_from_tcp=json.loads(tcp.read_text())['flange_from_tcp'])
    q=s['joints_rad'];lift=vertical_path(model,q,cube['normal'],a.lift_mm*.001,support_report=obj)
    candidates=[]
    if not a.pick_place_only:
        from piper_l_task.fixed_carry import goal
        target=goal(ROOT);model.validate(target);candidates=[target]
    from piper_l_task.height_calibration import hand_eye_for_report
    _,cal_sources=hand_eye_for_report(obj,ROOT)
    files=[a.state_observation.resolve()/'sample.json',a.state_observation.resolve()/'metadata.json',
        a.contact_log.resolve(),a.object_report.resolve(),a.camera_profile.resolve(),tcp,model.urdf,ROOT/'config/fixed_carry.json',ROOT/'piper_l_task/fixed_carry.py',
        ROOT/'piper_l_task/carry_return.py',ROOT/'config/d1_object_profiles.json',
        ROOT/'piper_l_task/object_grasp.py',ROOT/'piper_l_task/object_shapes.py',Path(__file__).resolve(),*cal_sources]
    out=dict(kind='PIPER_L_CARRY_RETURN_DESIGN',schema_version=3,units='m_rad',
        start_joints_rad=q,initial_gripper_width_m=s['gripper_width_m'],
        lift_joints_rad=lift,lift_distance_m=a.lift_mm*.001,carry_candidates=candidates,
        task_mode='pick-place' if a.pick_place_only else 'carry-held' if a.carry_only else 'carry-return',cube=cube,target_class=obj['target_class'],cube_width_m=cube.get('contact_width_m',cube['dimensions_m'][0]),opening_m=.0955,
        source_object_report=str(a.object_report.resolve()),camera_profile=str(a.camera_profile.resolve()),
        source_files_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in dict.fromkeys(files)},
        state_stamp_s=s['camera_stamp_s'],camera_stamp_s=s['camera_stamp_s'],recorded_replay=False,
        object_geometry_age_s=time.time()-json.loads((a.object_report.resolve().parents[1]/'sample.json').read_text())['camera_stamp_s'],
        geometry_source='last observed cube, anchored to actual contact-verified held pose; no new depth at close range; automatic carry additionally requires RGB follow after lift',
        hardware_execution_permitted=False,physical_lift_verified=False)
    with a.output.open('x') as f:json.dump(out,f,indent=2)
    print(json.dumps(dict(lift_commands=len(lift),carry_candidates=len(candidates),hardware_control_sent=False)))

if __name__=='__main__':main()
