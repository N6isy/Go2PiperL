#!/usr/bin/env python3
"""Fresh start + registered environment -> initial side TOP-DOWN proposal."""
import argparse,hashlib,json,sys,time
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT.parent/'src/d1_manipulation/python'))
from piper_l_task.side_observation import settings,choose_side,front_start,view_goal,folded_path,plan_side_path,registered_support,validate_unobserved_scene,OBSERVE_OPERATION,SHORT_OPERATION
from piper_l_task.model import PiperLModel
from piper_l_task.hover_commands import sampled_path
from piper_l_task.height_calibration import read_profile,refine_hand_eye,apply_near_depth
from piper_l_task.rgbd_record import validate_record
from piper_l_task.tabletop import camera_transform,table_plane


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('observation','camera-profile','calibration-profile','output'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--side',choices=('left','right','front'),required=True)
    p.add_argument('--mode',choices=('short','observe'),default='observe')
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=5)
    p.add_argument('--allow-recorded',action='store_true',help='offline diagnostic; never hardware evidence')
    a=p.parse_args();obs=a.observation.resolve();s=json.loads((obs/'sample.json').read_text());m=json.loads((obs/'metadata.json').read_text())
    if a.output.exists():raise FileExistsError(a.output)
    front_start(s['joints_rad']);cfg=settings();side=choose_side(a.side)
    if not a.allow_recorded and not 0<=time.time()-s['camera_stamp_s']<=120:raise ValueError('fresh stationary forward-ready sample required')
    cal=read_profile(a.calibration_profile,ROOT)
    from piper_l_task.sensor_geometry import require_qualified
    require_qualified(cal,ROOT)
    if cal.get('support_plane_policy')!='LIVE_RGBD':raise ValueError('side acquisition requires live support; no historical table fallback')
    hand=refine_hand_eye(json.loads((ROOT/'config/hand_eye_20261024.json').read_text()),cal)
    camera_transform(s,m,hand);validate_record(obs/'rgbd.npz',m)
    # Initial movement must not depend on seeing ground/target in a horizontal
    # image. Only the initial empty path uses the registered installation scene.
    # All target/support estimates after reaching top-down remain fresh RGB-D.
    support,scene_sources=registered_support()
    table=dict(support,offset_m=support['offset_m']-cfg['unobserved_object_height_m'])
    start=s['joints_rad'];tcp=ROOT/'config/tcp_nominal_stock.json';model=PiperLModel(flange_from_tcp=json.loads(tcp.read_text())['flange_from_tcp'])
    request=result=None
    if a.mode=='short':
        points=folded_path(start,side,short=True)
        goal=start
    else:
        # Folded base turn first, then tilt the wrist into the coarse view.
        goal=view_goal(side)
        request,result,points=plan_side_path(start,side,s['gripper_width_m'],table)
        flange=PiperLModel(flange_from_tcp=np.eye(4));camera=flange.fk(goal)@np.array(hand['flange_from_camera_optical'])
        if float(camera[:3,2]@(-np.array(support['normal'])))<np.cos(np.radians(cfg['maximum_camera_down_angle_deg'])):
            raise ValueError('initial side view is not top-down; do not attempt detection')
    n=np.array(support['normal']);top=-(support['offset_m']-cfg['unobserved_object_height_m'])*n
    clear=min(float((model.fk(q)[:3,3]-top)@n) for q in [start]+points)
    if clear<(.10 if a.mode=='short' else .055):raise ValueError('side path too close to the conservative unobserved-object envelope')
    source=a.output.with_suffix('.source.json');cam=source.with_suffix('.camera.json');cam.write_bytes(a.camera_profile.read_bytes())
    source.write_text(json.dumps(dict(purpose='D1 side TOP-DOWN coarse acquisition',target_side=side,
        observation=str(obs),target_detection_required=False,request=request,result=result),indent=2)+'\n')
    files=[obs/'sample.json',obs/'metadata.json',obs/'rgbd.npz',a.calibration_profile.resolve(),tcp,model.urdf,
        ROOT/'config/hand_eye_20261024.json',ROOT/'config/side_observation.json',ROOT/'piper_l_task/side_observation.py',
        Path(__file__).resolve(),ROOT/'tools/check_tabletop_observe.py',cam,ROOT/'piper_l_task/height_calibration.py',
        ROOT/'piper_l_task/ros_plan_only.py',ROOT/'vendor/camera_mount_registered/registration.json',
        ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl',*scene_sources,
        *[ROOT/name for name in cal['source_sha256']]]
    plan=dict(kind='TABLETOP_NO_CONTACT_HOVER',operation=SHORT_OPERATION if a.mode=='short' else OBSERVE_OPERATION,
        execution_mode='timed_stream',units='m_rad',source_plan=str(source),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        source_hashes={str(f.resolve().relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
        start_joints_rad=start,goal_joints_rad=goal,command_joints_rad=points,gripper_width_m=s['gripper_width_m'],
        camera_stamp_s=s['camera_stamp_s'],command_path_collision_check=str(a.output.resolve().with_suffix('.collision.json')),
        table=table,support_table=support,unobserved_object_height_m=cfg['unobserved_object_height_m'],unobserved_target_envelope=True,
        initial_environment_source=cfg['initial_scene'],initial_ground_visible_required=False,initial_target_visible_required=False,
        cube_top_base_m=top.tolist(),minimum_tcp_above_cube_m=clear,target_side=side,
        target_detection_required=False,grasp_geometry_valid=False,must_reobserve_before_grasp=True,
        speed_percent=a.speed_percent,gripper_operation=False,hardware_execution=False,diagnostic_only=bool(a.allow_recorded),
        recorded_replay=bool(a.allow_recorded),normal_task_sensor_profile=dict(file=str(a.calibration_profile.resolve().relative_to(ROOT)),sha256=hashlib.sha256(a.calibration_profile.read_bytes()).hexdigest()))
    if a.mode=='short':plan['purpose']='TRAJECTORY_STREAM_SHORT_COMMISSIONING'
    validate_unobserved_scene(plan)
    if a.mode=='short':
        from piper_l_task.side_observation import validate_front_short
        validate_front_short(plan)
    with a.output.open('x') as f:json.dump(plan,f,indent=2)
    print(json.dumps(dict(status='SIDE_COARSE_PROPOSAL_ONLY',side=side,commands=len(points),minimum_clearance_m=clear,hardware_control_sent=False)))


if __name__=='__main__':main()
