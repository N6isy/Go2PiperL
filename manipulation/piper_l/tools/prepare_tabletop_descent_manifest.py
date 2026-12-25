#!/usr/bin/env python3
"""Compile OFFLINE candidate + valid independent collision report into a locked review manifest.

NO robot transport. Does not authorise hardware execution; bench runtime must
independently verify this manifest, fresh state and explicit operator token.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(candidate, collision, camera):
    if candidate.get('kind')!='TABLETOP_DESCENT_OFFLINE_CANDIDATE' or candidate.get('hardware_execution') is not False:
        raise ValueError('requires the original offline first descent candidate')
    if candidate.get('operation')!='FIRST_10MM_NO_CONTACT_DESCENT_DESIGN_ONLY' or candidate.get('gripper_operation') is not False:
        raise ValueError('no-contact first 10mm candidate only')
    if candidate.get('authorization')!='NONE; NOT ACCEPTED BY EXISTING HARDWARE RUNNER':
        raise ValueError('offline candidate authorization field changed')
    if (collision.get('valid') is not True or collision.get('collision_checked') is not True
        or collision.get('hardware_execution') is not False
        or collision.get('purpose')!='TABLETOP_FIRST_DESCENT_10MM_OFFLINE_ONLY'):
        raise ValueError('independent collision check missing or invalid')
    if collision.get('candidate_sha256')!=sha(candidate['_file']) or collision.get('camera_profile_sha256')!=sha(camera):
        raise ValueError('candidate or camera hash differs from collision report')
    if not 1<=collision.get('checked_states',0)<=200:
        raise ValueError('unreviewed state count')
    if (abs(collision.get('table_top_pad_m',-1)-.005)>1e-8
        or collision.get('cube_radius_m',0)<.041
        or collision.get('cube_height_with_pad_m',0)<.06
        or collision.get('min_tcp_only_clearance_m',0)<.075):
        raise ValueError('conservative tabletop/cube/TCP geometry not certified')
    if (abs(candidate.get('actual_descent_m',0)-.01)>.0008
        or candidate.get('max_lateral_drift_m',1)>.0015
        or candidate.get('max_orientation_change_deg',100)>1
        or candidate.get('min_clearance_tcp_only_m',0)<.075):
        raise ValueError('candidate path not within first-descent limits')
    if collision.get('source_camera_stamp_s')!=candidate.get('camera_stamp_s'):
        raise ValueError('collision and candidate observations differ')
    commands=candidate.get('command_joints_rad')
    if not isinstance(commands,list) or not 1<=len(commands)<=60 or any(len(q)!=6 for q in commands):
        raise ValueError('invalid command list')
    if len(candidate.get('start_joints_rad',[]))!=6 or len(candidate.get('goal_joints_rad',[]))!=6:
        raise ValueError('invalid joint dimensions')
    if candidate.get('gripper_width_m',0)<.09:
        raise ValueError('unexpected gripper opening')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--candidate',required=True,type=Path)
    p.add_argument('--collision-report',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    source=a.candidate.resolve(strict=True)
    checked=a.collision_report.resolve(strict=True)
    camera=a.camera_profile.resolve(strict=True)
    target=a.output.resolve()
    candidate=json.loads(source.read_text())
    candidate['_file']=source
    collision=json.loads(checked.read_text())
    verify(candidate,collision,camera)
    candidate.pop('_file')
    payload=dict(kind='TABLETOP_FIRST_DESCENT_10MM_SUPERVISED',
        operation='FIRST_10MM_NO_CONTACT_DESCENT',units='m_rad',
        source_candidate=str(source),source_candidate_sha256=sha(source),
        collision_report=str(checked),collision_report_sha256=sha(checked),
        camera_profile=str(camera),camera_profile_sha256=sha(camera),
        source_sha256=candidate['source_sha256'],
        camera_stamp_s=candidate['camera_stamp_s'],
        start_joints_rad=candidate['start_joints_rad'],
        command_joints_rad=candidate['command_joints_rad'],
        goal_joints_rad=candidate['goal_joints_rad'],
        gripper_width_m=candidate['gripper_width_m'],
        actual_descent_m=candidate['actual_descent_m'],
        min_clearance_tcp_only_m=candidate['min_clearance_tcp_only_m'],
        max_lateral_drift_m=candidate['max_lateral_drift_m'],
        max_orientation_change_deg=candidate['max_orientation_change_deg'],
        gripper_operation=False,hardware_execution_permitted=False,
        authorization='SUPERVISED ONLY; RUNNER MUST RECHECK FRESH STATE; NO AUTOMATIC EXECUTION')
    with target.open('x',encoding='utf-8') as f:
        json.dump(payload,f,indent=2,ensure_ascii=False)
        f.write('\n')
    print(json.dumps(dict(status='DESCENT_MANIFEST_PREPARED_NOT_EXECUTED',output=str(target),
        source_camera_stamp_s=candidate['camera_stamp_s'],command_count=len(candidate['command_joints_rad']))),flush=True)

if __name__=='__main__':main()
