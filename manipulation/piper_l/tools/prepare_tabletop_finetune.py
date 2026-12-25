#!/usr/bin/env python3
"""Compile one observed local hover correction; requires a new collision check."""
import argparse,hashlib,json,sys,math
import numpy as np
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.model import PiperLModel
from piper_l_task.tabletop_finetune import correction


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',required=True,type=Path)
    p.add_argument('--reference-observation',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--timed-stream',action='store_true')
    p.add_argument('--direct-proposal',type=Path)
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args(argv)
    if a.output.exists():raise FileExistsError(a.output)
    report=json.loads((a.observation/'analysis/report.json').read_text())
    sample=json.loads((a.observation/'sample.json').read_text())
    reference=json.loads((a.reference_observation/'analysis/report.json').read_text())
    if reference.get('height_calibration_profile')!=report.get('height_calibration_profile'):
        raise ValueError('finetune observations use different calibration profiles')
    old_sample=json.loads((a.reference_observation/'sample.json').read_text())
    if report['status']!='GEOMETRY_PROPOSAL_ONLY' or report['target_class'] not in ('yellow_cube','bowl','zucchini'):
        raise ValueError('fresh accepted yellow cube geometry required')
    if (reference.get('target_class')!=report['target_class'] or reference['status']!='GEOMETRY_PROPOSAL_ONLY'
        or sample['camera_stamp_s']<=old_sample['camera_stamp_s']
        or max(abs(a-b) for a,b in zip(sample['joints_rad'],old_sample['joints_rad']))>math.radians(.15)
        or np.linalg.norm(np.array(report['object_geometry']['surface_center_m'])-
                          reference['object_geometry']['surface_center_m'])>.003):
        raise ValueError('two distinct stationary views must agree within3mm before correction')
    if report.get('support_plane_policy')=='LIVE_RGBD':
        from piper_l_task.live_support import consistent_pair
        consistent_pair(reference,report)
    validation=a.observation.parent/'validation'
    if validation.is_dir():
        third=json.loads((validation/'analysis/report.json').read_text())
        third_sample=json.loads((validation/'sample.json').read_text())
        if (third.get('status')!='GEOMETRY_PROPOSAL_ONLY' or third.get('target_class')!=report['target_class']
            or not old_sample['camera_stamp_s']<third_sample['camera_stamp_s']<sample['camera_stamp_s']
            or max(abs(a-b) for a,b in zip(third_sample['joints_rad'],sample['joints_rad']))>math.radians(.15)):
            raise ValueError('D1 three distinct stationary target observations required')
        measured=np.array([d['object_geometry']['surface_center_m'] for d in (reference,third,report)])
        if np.max(np.std(measured,axis=0))>.002:raise ValueError('D1 three-observation target standard deviation exceeds2mm')
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    if a.direct_proposal:
        from piper_l_task.direct_pregrasp import target
        proposal,aligned,error=target(report,model.fk(sample['joints_rad']))
        a.direct_proposal.write_text(json.dumps(dict(
            proposal=proposal,aligned=aligned,error_m=error),allow_nan=False)+'\n')
        return 0
    from piper_l_task.d1_perception import finetune_policy
    policy=finetune_policy(report['target_class'])
    result=correction(model,sample['joints_rad'],report['object_geometry']['surface_center_m'],report['table']['normal'],
                      preserve_precision=a.timed_stream,step_m=policy['step_m'],gain=policy['gain'])
    if result['aligned']:
        print(json.dumps(result));return 0
    source=a.output.with_suffix('.source.json')
    camera=source.with_suffix('.camera.json')
    from piper_l_task.height_calibration import hand_eye_for_report
    from piper_l_task.camera_collision import housing
    hand_eye,calibration_sources=hand_eye_for_report(report,ROOT)
    camera_data=json.loads(a.camera_profile.read_text())
    if report.get('height_calibration_profile'):
        matched=False
        for index,box in enumerate(camera_data.get('boxes',[])):
            if box.get('name')=='wrist_d435i_housing':
                updated=housing(hand_eye['flange_from_camera_optical'])
                updated['padding_per_face_m']=max(.015,box.get('padding_per_face_m',0.))
                camera_data['boxes'][index]=updated;matched=True
        if not matched:raise ValueError('calibrated finetune requires explicit wrist camera collision housing')
    camera.write_text(json.dumps(camera_data,indent=2)+'\n')
    source.write_text(json.dumps(dict(operation='LOCAL_NO_DESCENT_FINETUNE',
        observation=str(a.observation.resolve()),result=result,hardware_execution=False),indent=2)+'\n')
    files=[ROOT/'config/hand_eye_20261024.json',ROOT/'config/tcp_nominal_stock.json',
        ROOT/'vendor/camera_mount_registered/registration.json',ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl',
        camera.resolve(),(a.observation/'analysis/report.json').resolve(),(a.observation/'sample.json').resolve(),
        (a.reference_observation/'analysis/report.json').resolve(),(a.reference_observation/'sample.json').resolve(),
        ROOT/'piper_l_task/hover_commands.py',ROOT/'piper_l_task/tabletop_finetune.py',Path(__file__).resolve()]
    files.extend([ROOT/'piper_l_task/support_region.py',ROOT/'tools/analyze_tabletop.py'])
    files=list(dict.fromkeys(files+calibration_sources))
    if validation.is_dir():files.extend([validation/'analysis/report.json',validation/'sample.json'])
    manifest=dict(kind='TABLETOP_NO_CONTACT_HOVER',operation='LOCAL_NO_DESCENT_FINETUNE',units='m_rad',
        execution_mode='timed_stream' if a.timed_stream else 'incremental_1deg',
        source_plan=str(source.resolve()),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},
        command_path_collision_check=str(a.output.resolve().with_suffix('.collision.json')),
        camera_stamp_s=sample['camera_stamp_s'],start_joints_rad=sample['joints_rad'],
        goal_joints_rad=result['commands'][-1],command_joints_rad=result['commands'],
        gripper_width_m=sample['gripper_width_m'],minimum_tcp_above_cube_m=result['minimum_clearance_m'],
        cube_top_base_m=report['object_geometry']['surface_center_m'],table=report['table'],
        end_tcp_base_m=result['end_tcp_base_m'],speed_percent=a.speed_percent,gripper_operation=False,
        physical_tcp_accuracy_verified=False,hardware_execution=False)
    manifest['diagnostic_only']=bool(report.get('diagnostic_only'))
    if report.get('support_plane_policy')=='LIVE_RGBD':
        manifest['normal_task_sensor_profile']=report.get('height_calibration_profile')
        if not manifest['normal_task_sensor_profile']:
            raise ValueError('live finetune requires qualified sensor profile, not uncalibrated raw geometry')
        files=[ROOT/'piper_l_task/live_support.py',ROOT/'piper_l_task/sensor_gate.py',ROOT/'tools/check_sensor_geometry.py']
        manifest['source_hashes'].update({str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    from piper_l_task.object_grasp import body_from_report
    manifest['target_body']=body_from_report(report)
    a.output.write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='commands'}),flush=True)


if __name__=='__main__':main()
