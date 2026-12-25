#!/usr/bin/env python3
"""One command for OFFLINE full pick/lift/return proposal; never controls hardware.

Reads a newly synchronized observation for qstart and object geometry, writes
one immutable report or a machine-readable failure. No CAN/USB/SDK access.
"""
import argparse,hashlib,json,math,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT.parent/'src/d1_manipulation/python'))
from piper_l_task.model import PiperLModel
from piper_l_task.full_grasp_offline import build_proposal
from piper_l_task.object_grasp import body_from_report as cube_from_report
from piper_l_task.tabletop import camera_transform
from piper_l_task.height_calibration import hand_eye_for_report
import time


def successful_hold(path):
    found=None; finished=False; failed=False; wrote=0
    for line in path.read_text(encoding='utf-8').splitlines():
        if not line.strip(): continue
        row=json.loads(line)
        if row.get('phase')=='TABLETOP_FIRST_DESCENT_10MM_HELD': found=row['data']
        if row.get('phase')=='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET':
            finished=row.get('data',{}).get('stage')=='tabletop-descent'
        if row.get('phase')=='FAILED_NO_AUTOMATIC_RETRY': failed=True
        if row.get('phase')=='command' and row.get('data',{}).get('api')=='move_j':wrote+=1
    if not found or not finished or failed or wrote!=5:
        raise ValueError('execution log is not a successful five-command 10mm descent')
    # JSONL保存的是原始Snapshot，不是终端打印的简化字段。
    if (found.get('arm_status') != 0 or found.get('ctrl_mode') != 1
        or found.get('motion_mode') != 1 or found.get('enabled') != [True]*6):
        raise ValueError('last logged controller/enable state is abnormal')

    joints = found.get('joints')  # JSONL中的关节角单位为弧度
    if (not isinstance(joints, list) or len(joints) != 6
        or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in joints)):
        raise ValueError('missing finite joint pose')

    normalized = dict(found)
    normalized['q_deg'] = [math.degrees(v) for v in joints]
    return list(joints), normalized


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',type=Path,required=True,
                   help='new synchronized RGB-D/CAN directory, already analyzed')
    p.add_argument('--allow-recorded',action='store_true',help='offline regression only; never a live start permit')
    p.add_argument('--carry-only',action='store_true',help='contact proposal ends at clamp; do not plan lift/place/release/retreat')
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();out=a.output.resolve()
    if out.exists():raise FileExistsError(out)
    folder=a.observation.resolve(strict=True)
    report_path=folder/'analysis/report.json';sample_path=folder/'sample.json'
    metadata_path=folder/'metadata.json'
    report=json.loads(report_path.read_text());sample=json.loads(sample_path.read_text())
    metadata=json.loads(metadata_path.read_text())
    hand_eye_path=ROOT/'config/hand_eye_20261024.json'
    hand_eye,calibration_sources=hand_eye_for_report(report,ROOT)
    actual_camera=camera_transform(sample,metadata,hand_eye)
    import numpy as np
    if not np.allclose(actual_camera,report['base_from_camera_optical'],atol=1e-8):
        raise ValueError('scene camera pose/calibration no longer matches')
    age=time.time()-sample['camera_stamp_s']
    if not a.allow_recorded and not 0<=age<=300:
        raise ValueError('capture current RGB-D/CAN; observation older than5min')
    if report['actual_start_joints_rad']!=sample['joints_rad']:
        raise ValueError('report and synchronized measured robot start differ')
    cube=cube_from_report(report)
    tcp_path=ROOT/'config/tcp_nominal_stock.json'
    model=PiperLModel(flange_from_tcp=json.loads(tcp_path.read_text())['flange_from_tcp'])
    result=build_proposal(model,sample['joints_rad'],cube.get('grasp_reference_base_m',cube['top_base_m']),cube['normal'],
        cube_width_m=cube.get('contact_width_m',cube['dimensions_m'][0]),initial_opening_m=sample['gripper_width_m'],cube=cube,carry_only=a.carry_only)
    extra=[ROOT/'config/d1_object_profiles.json',ROOT/'piper_l_task/object_grasp.py',ROOT/'piper_l_task/object_shapes.py',
           ROOT/'piper_l_task/full_grasp_offline.py',
           ROOT/'piper_l_task/d1_perception.py',ROOT/'config/d1_model_profiles.json',ROOT/'tools/analyze_tabletop.py',
           ROOT/'piper_l_task/cube_contact.py',ROOT/'piper_l_task/cube_grasp.py',ROOT/'piper_l_task/finger_contact_geometry.py',
           ROOT/'piper_l_task/tool_geometry.py',ROOT/'vendor/piper_l_with_gripper_description.xacro',
           *sorted((ROOT/'vendor/assets/agx_gripper/meshes').glob('gripper_link*.stl'))]
    sources=list(dict.fromkeys([*extra,report_path,sample_path,metadata_path,tcp_path,hand_eye_path,model.urdf,*calibration_sources]))
    result.update(source_files_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources},
        support_plane_policy=report.get('support_plane_policy','legacy_recorded'),
        diagnostic_only=bool(report.get('diagnostic_only')),
        sensor_validation_status=report.get('sensor_chain_validation',{}).get('status','UNVERIFIED'),
        camera_stamp_s=sample['camera_stamp_s'],recorded_replay=bool(a.allow_recorded),
        source_observation=str(folder),source_object_report=str(report_path),
        reasoning='D1 strategy adapted to the measured object and current robot pose; requires phase collision check and hardware commissioning')
    out.parent.mkdir(parents=True,exist_ok=True)
    with out.open('x',encoding='utf-8') as f:json.dump(result,f,indent=2,ensure_ascii=False);f.write('\n')
    print(json.dumps(dict(status='FULL_GRASP_OFFLINE_PROPOSAL_ONLY',output=str(out),
        stage_count=result['stage_count'],arm_command_count=result['command_count'],
        hardware_control_sent=False,hardware_execution_permitted=False),ensure_ascii=False))

if __name__=='__main__':main()
