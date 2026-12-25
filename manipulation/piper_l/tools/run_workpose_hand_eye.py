#!/usr/bin/env python3
"""Reacquire wrist hand-eye around an enabled hover, using existing authorities.

Default plans/checks only. Never reset, enable, grip, install calibration, retry
failed movement, or return automatically after a failed capture.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from piper_l_task.workpose_calibration import POSES,validate_anchor,single_axis_path,excitation_path,predict_visibility,anchor_consistency
from piper_l_task.model import PiperLModel
from piper_l_task.calibration import hand_eye,validate_hand_eye
from piper_l_task.feedback import decode,GRIPPER_ID
from piper_l_task.chessboard_geometry import load as load_board

SDK=Path('/home/liuzeqi/.venvs/piper-l-readonly/bin/python')
SITE=SDK.parent.parent/'lib/python3.10/site-packages'


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch',required=True,type=Path)
    parser.add_argument('--camera-profile',required=True,type=Path)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--confirm',default='')
    parser.add_argument('--seed-batch',type=Path,help='reuse only independently completed J4 fit observations; no motion resume')
    parser.add_argument('--plan-name',default='whole_path')
    parser.add_argument('--board-profile',type=Path)
    a=parser.parse_args()
    if not a.plan_name.replace('_','').isalnum():parser.error('local ASCII plan name required')
    if a.execute and a.confirm!='SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT':
        parser.error('supervised no-contact authority required')
    batch=a.batch.resolve();batch.relative_to(ROOT)
    anchor=json.loads((batch/'anchor/sample.json').read_text());q=validate_anchor(anchor['joints_rad'])
    if anchor['board']!=load_board(a.board_profile):raise ValueError('explicit board profile must match anchor')
    scene=json.loads((batch/'scene/analysis/report.json').read_text())
    sample=json.loads((batch/'scene/sample.json').read_text())
    meta=json.loads((batch/'anchor/camera_metadata.json').read_text())
    if np.max(np.abs(q-sample['joints_rad']))>math.radians(.15):
        raise ValueError('anchor and tabletop scene pose mismatch')
    H=np.array(json.loads((ROOT/'config/hand_eye_20261024.json').read_text())['flange_from_camera_optical'])
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    camera=batch/'workpose.camera.json'
    if not camera.exists():
        profile=json.loads(a.camera_profile.read_text())
        for box in profile['boxes']:box['padding_per_face_m']=max(.015,box['padding_per_face_m'])
        camera.write_text(json.dumps(profile,indent=2)+'\n')
    env=dict(os.environ);env['PYTHONPATH']=str(SITE)+os.pathsep+env.get('PYTHONPATH','')

    def run(python,tool,*args,console=None):
        subprocess.run([str(python),str(ROOT/'tools'/tool),*map(str,args)],cwd=ROOT,
                       env=env,stdout=console,stderr=subprocess.STDOUT if console else None,check=True)

    def make_manifest(folder,start,goals,dense,stamp):
        folder.mkdir(exist_ok=False)
        margin=predict_visibility(anchor,meta,H,[start]+dense,sample['gripper_width_m'])
        n=np.array(scene['table']['normal']);top=np.array(scene['object_geometry']['surface_center_m'])
        minimum=min(float((model.fk(j)[:3,3]-top)@n) for j in [start]+dense)
        if minimum<.075:raise ValueError('calibration path lacks75mm modeled top clearance')
        source=folder/'source.json';source.write_text(json.dumps(dict(purpose='WORKPOSE_HAND_EYE_NO_CONTACT',anchor=str(batch/'anchor/sample.json'))))
        source.with_suffix('.camera.json').write_bytes(camera.read_bytes())
        sources=[ROOT/'config/hand_eye_20261024.json',ROOT/'config/tcp_nominal_stock.json',
                 ROOT/'vendor/camera_mount_registered/registration.json',ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl',
                 batch/'anchor/sample.json',batch/'scene/sample.json',batch/'scene/analysis/report.json',camera,
                 ROOT/'piper_l_task/workpose_calibration.py',ROOT/'tools/run_workpose_hand_eye.py']
        sources.append(ROOT/'piper_l_task/chessboard_geometry.py')
        if a.board_profile:sources.append(a.board_profile.resolve(strict=True))
        manifest=folder/'manifest.json'
        manifest.write_text(json.dumps(dict(kind='TABLETOP_NO_CONTACT_HOVER',units='m_rad',
            execution_mode='continuous_segments',start_joints_rad=start,goal_joints_rad=goals[-1],
            command_joints_rad=goals,uncompressed_command_joints_rad=dense,
            minimum_tcp_above_cube_m=minimum,board_image_margin_px=margin,
            cube_top_base_m=top.tolist(),table=scene['table'],gripper_width_m=sample['gripper_width_m'],
            gripper_operation=False,camera_stamp_s=stamp,source_plan=str(source),source_plan_sha256=sha(source),
            source_hashes={str(f.relative_to(ROOT)):sha(f) for f in sources},
            command_path_collision_check=str(folder/'collision.json'),hardware_execution=False),indent=2)+'\n')
        run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,'--output',folder/'collision.json')
        return manifest

    if not a.execute:
        goals=excitation_path(q);dense=[];previous=q.tolist()
        for target in goals:
            axis=int(np.argmax(np.abs(np.array(target)-previous)))+1
            _,part=single_axis_path(previous,axis,target[axis-1]);dense.extend(part);previous=target
        make_manifest(batch/a.plan_name,q.tolist(),goals,dense,sample['camera_stamp_s'])
        print('READONLY_PATH_CHECKED_NO_ACTUATOR_COMMANDS',flush=True)
        return

    proof=json.loads((batch/a.plan_name/'collision.json').read_text())
    whole=batch/a.plan_name/'manifest.json';whole_data=json.loads(whole.read_text())
    if proof.get('valid') is not True or proof.get('manifest_sha256')!=sha(whole):
        raise ValueError('whole acquisition path must pass first')
    if any(sha(ROOT/name)!=digest for name,digest in whole_data['source_hashes'].items()):
        raise ValueError('acquisition software/geometry changed since whole-path check')
    acquisition=batch/'acquisition';acquisition.mkdir(exist_ok=False)
    journal=(acquisition/'sequence.jsonl').open('x')
    def event(kind,**data):
        row=dict(kind=kind,time=time.time(),**data);journal.write(json.dumps(row)+'\n');journal.flush();print(json.dumps(row),flush=True)
    def capture(label):
        folder=acquisition/label
        options=['--board-profile',a.board_profile] if a.board_profile else []
        run(sys.executable,'collect_hand_eye_sample.py','--reference-sample',batch/'anchor/sample.json','--output',folder,*options)
        s=json.loads((folder/'sample.json').read_text())
        # Confirm same optical profile, no uncommanded fingers or board motion
        # at returned anchor, without treating every unknown pose as the anchor.
        m=json.loads((folder/'camera_metadata.json').read_text())
        if m['serial']!=meta['serial'] or m['intrinsics']!=meta['intrinsics']:
            raise ValueError('camera profile changed during batch')
        rows=[json.loads(x) for x in (folder/'raw_can.jsonl').read_text().splitlines()]
        grip=[r for r in rows if int(r['id'],16)==GRIPPER_ID]
        r=min(grip,key=lambda r:abs(r['kernel_wall']-s['camera_stamp_s']))
        value=decode(GRIPPER_ID,bytes.fromhex(r['data']))
        if value[0]!='width' or abs(value[1]-sample['gripper_width_m'])>.001:
            raise ValueError('gripper width changed during calibration')
        return s
    def anchor_check(s):
        return anchor_consistency(anchor,s,meta,H)
    try:
        current=capture('start');anchor_check(current);fit=[current];held=[]
        seeds={}
        if a.seed_batch:
            old=a.seed_batch.resolve();old.relative_to(ROOT)
            prior=json.loads((old/'anchor/sample.json').read_text())
            anchor_consistency(prior,current,meta,H)
            for index in (1,2):
                s=json.loads((old/f'acquisition/pose_{index:02}_outbound_sample/sample.json').read_text())
                completed=[json.loads(line) for line in (old/f'acquisition/pose_{index:02}_outbound/execute.jsonl').read_text().splitlines()]
                if (not any(r.get('phase')=='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET' for r in completed)
                    or s['arm_image_rotation_invariant_error_deg']>1 or s['reprojection_rms_px']>.8
                    or s['joint_camera_max_delta_s']>.03 or s['max_stationary_range_deg']>.15
                    or abs(math.degrees(s['joints_rad'][3]-prior['joints_rad'][3])-POSES[index-1][1])>.15):
                    raise ValueError('seed observation lacks completed checked movement and valid capture')
                seeds[index]=s
        for i,(axis,delta,role) in enumerate(POSES,1):
            anchor_check(current)
            if i in seeds:
                fit.append(seeds[i]);event('REUSED_VALID_STATIONARY_FIT_SAMPLE',pose=i,source=str(a.seed_batch));continue
            for direction in ('outbound','return'):
                target=q[axis-1]+(math.radians(delta) if direction=='outbound' else 0.)
                goal,dense=single_axis_path(current['joints_rad'],axis,target)
                folder=acquisition/f'pose_{i:02}_{direction}'
                event('CHECKING',pose=i,axis=axis,delta_deg=delta,direction=direction,role=role)
                manifest=make_manifest(folder,current['joints_rad'],[goal],dense,current['camera_stamp_s'])
                event('MOVING',pose=i,axis=axis,direction=direction)
                with (folder/'console.log').open('x') as console:
                    run(SDK,'run_bench_home.py','--channel','can0','--stage','tabletop-hover','--hover-plan',manifest,
                        '--speed-percent','1','--execute','--confirm',a.confirm,'--output',folder/'execute.jsonl',console=console)
                current=capture(f'pose_{i:02}_{direction}_sample')
                event('RECORDED',pose=i,axis=axis,direction=direction)
                if direction=='outbound':(fit if role=='fit' else held).append(current)
            anchor_check(current)
        estimate=hand_eye([s['base_from_flange'] for s in fit],[s['camera_optical_from_board'] for s in fit])
        unseen=validate_hand_eye([s['base_from_flange'] for s in held],[s['camera_optical_from_board'] for s in held],
            estimate['flange_from_camera_optical'],estimate['base_from_board_fit'])
        result=dict(status='NUMERIC_CANDIDATE_REQUIRES_PHYSICAL_CHECK' if estimate['residual_pass'] and unseen['residual_pass'] else 'VALIDATION_FAILED_DO_NOT_APPLY',
            fit=estimate,held_out=unseen,fit_samples=len(fit),held_out_samples=len(held),
            manual_height_used_for_fit=False,physical_point_accuracy_verified=False,calibration_modified=False,
            hardware_execution_permitted=False,returned_to_anchor=True)
        (acquisition/'result.json').write_text(json.dumps(result,indent=2)+'\n');event('DATASET_COMPLETE',status=result['status'])
    except BaseException as exc:
        event('STOPPED_NO_AUTOMATIC_RETRY_OR_RETURN',reason=repr(exc));raise
    finally:journal.close()


if __name__=='__main__':main()
