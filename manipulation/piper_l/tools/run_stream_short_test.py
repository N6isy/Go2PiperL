#!/usr/bin/env python3
"""Fresh capture/check/optional bounded2degree roundtrip in one attended entry.

No new target knobs. Default only prepares/checks. It cannot execute a full
approach, grip, reset or enable the arm; those remain outside this entry.
"""
import argparse,os,subprocess,sys
from datetime import datetime
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sdk-python',required=True,type=Path)
    p.add_argument('--sdk-site',required=True,type=Path)
    p.add_argument('--scene-report',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='')
    a=p.parse_args()
    if a.execute and a.confirm!='SUPERVISED_PIPER_L_STREAM_SHORT_TEST':p.error('explicit short-test supervision required')
    out=ROOT/'output'/('stream_short_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir()
    env=dict(os.environ);env['PYTHONPATH']=str(a.sdk_site.resolve())+os.pathsep+env.get('PYTHONPATH','')
    def run(python,script,*args,env=None):
        subprocess.run([str(python),str(ROOT/'tools'/script),*map(str,args)],cwd=ROOT,env=env,check=True)
    observation=out/'observation';manifest=out/'short_stream.json'
    print('SHORT TEST OUTPUT: '+str(out),flush=True)
    run(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',observation,env=env)
    run(sys.executable,'prepare_stream_short_test.py','--observation',observation,
        '--scene-report',a.scene_report.resolve(),'--camera-profile',a.camera_profile.resolve(),'--output',manifest)
    run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
        '--output',manifest.with_suffix('.collision.json'))
    if a.execute:
        run(a.sdk_python,'run_bench_home.py','--channel','can0','--stage','tabletop-hover',
            '--hover-plan',manifest,'--commission-timed-stream','--speed-percent','1',
            '--execute','--confirm',a.confirm,'--output',out/'execute.jsonl')


if __name__=='__main__':main()
