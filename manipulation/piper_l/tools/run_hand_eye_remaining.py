#!/usr/bin/env python3
"""Continue the fixed supervised wrist dataset after successful samples 01/02.

Any failed move or capture ends the sequence without retry/reset/new target.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from piper_l_task.calibration_sweep import POSES


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--batch',required=True,type=Path)
    p.add_argument('--sdk-python',required=True,type=Path)
    p.add_argument('--sdk-site',required=True,type=Path)
    p.add_argument('--resume-after-pose',type=int,choices=(2,4),default=2)
    p.add_argument('--resume-after-occlusion-return',type=Path)
    a=p.parse_args()
    a.batch=a.batch.resolve()
    for name in (f'pose_{i:02}' for i in range(1,a.resume_after_pose+1)):
        if not (a.batch/name/'sample.json').is_file(): raise RuntimeError('two initial stationary samples required')
    report_name='self_collision_positive_pitch.json' if a.resume_after_occlusion_return else 'self_collision_path.json'
    report=json.loads((a.batch/report_name).read_text())
    if not report.get('valid') or report.get('poses')!=[list(row) for row in POSES]:
        raise RuntimeError('matching fixed collision-check report required')
    # A fresh sequence only; do not skip old files and assume the arm is there.
    suffix='.positive_pitch' if a.resume_after_occlusion_return else '.clock_fix' if a.resume_after_pose==4 else ''
    if a.resume_after_occlusion_return:
        if a.resume_after_pose!=4: raise RuntimeError('reviewed positive-pitch continuation starts after four valid samples')
        returned=[json.loads(line) for line in a.resume_after_occlusion_return.read_text().splitlines()]
        if not any(r.get('phase')=='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET' and r.get('data',{}).get('stage')=='cal-view-return' for r in returned):
            raise RuntimeError('completed restricted visibility return required')
        comparison=json.loads((a.batch/'visibility_return_comparison.json').read_text())
        if comparison['position_delta_mm']>3 or comparison['rotation_delta_deg']>1 or comparison['max_corner_pixel_delta']>2:
            raise RuntimeError('board/anchor changed during visibility pause; do not reuse old samples')
    if a.resume_after_pose==4:
        failed=[json.loads(line) for line in (a.batch/'motion_pose_05.jsonl').read_text().splitlines()]
        if any(row.get('phase')=='command' for row in failed) or not any('queued/stale/future CAN frame' in str(row.get('data')) for row in failed):
            raise RuntimeError('reviewed clock-race stop before all commands required for this resume')
    for index in range(a.resume_after_pose+1,14):
        if (a.batch/f'motion_pose_{index:02}{suffix}.jsonl').exists() or (a.batch/f'pose_{index:02}').exists():
            raise RuntimeError('partial/previous sequence exists; inspect actual state before any resume')
    capture_env=os.environ.copy()
    capture_env['PYTHONPATH']=str(a.sdk_site)+os.pathsep+capture_env.get('PYTHONPATH','')
    with (a.batch/f'sequence{suffix}.jsonl').open('x') as journal:
        def event(kind,**data):
            row=dict(kind=kind,monotonic=time.monotonic(),**data)
            journal.write(json.dumps(row)+'\n'); journal.flush()
            print(json.dumps(row),flush=True)
        try:
            for index,(j4,j5,role) in enumerate(POSES[a.resume_after_pose:],start=a.resume_after_pose+1):
                event('MOVING',pose=index,j4_deg=j4,j5_deg=j5,role=role)
                prior=POSES[index-2]
                if a.resume_after_occlusion_return and index==5: prior=(0,0,'returned_anchor')
                with (a.batch/f'motion_pose_{index:02}{suffix}.console.log').open('x') as console:
                    subprocess.run([str(a.sdk_python),str(ROOT/'tools/run_bench_home.py'),
                        '--channel','can0','--stage','cal-pose','--calibration-target-deg',str(j4),str(j5),
                        '--expected-calibration-start-deg',str(prior[0]),str(prior[1]),
                        '--speed-percent','1','--execute','--confirm','SUPERVISED_PIPER_L_CALIBRATION_WRIST',
                        '--output',str(a.batch/f'motion_pose_{index:02}{suffix}.jsonl')],
                        stdout=console,stderr=subprocess.STDOUT,check=True,timeout=90.)
                event('CAPTURING',pose=index,role=role)
                subprocess.run([sys.executable,str(ROOT/'tools/collect_hand_eye_sample.py'),
                    '--reference-sample',str(a.batch/'pose_01/sample.json'),
                    '--output',str(a.batch/f'pose_{index:02}')],env=capture_env,check=True,timeout=20.)
                event('RECORDED',pose=index,role=role)
            event('ALL_13_OBSERVATIONS_RECORDED',fit=9,held_out=3,return_check=1)
        except BaseException as exc:
            event('STOPPED_NO_AUTOMATIC_RETRY',error=repr(exc))
            raise


if __name__=='__main__': main()
