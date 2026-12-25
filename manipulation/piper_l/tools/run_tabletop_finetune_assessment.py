#!/usr/bin/env python3
"""Two stationary RGB-D observations -> local proposal -> collision check; no control."""
import argparse,json,os,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--vision-python',required=True,type=Path)
    p.add_argument('--sdk-site',required=True,type=Path)
    p.add_argument('--calibration-profile',type=Path)
    a=p.parse_args();out=a.output.resolve();out.mkdir(exist_ok=False)
    env=dict(os.environ);env['PYTHONPATH']=str(a.sdk_site.resolve())+os.pathsep+env.get('PYTHONPATH','')
    def run(python,script,*args,env=None):
        subprocess.run([str(python),str(ROOT/'tools'/script),*map(str,args)],cwd=ROOT,env=env,check=True)
    for label in ('reference','current'):
        folder=out/label
        run(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',folder,env=env)
        run(a.vision_python,'analyze_tabletop.py','--observation',folder,
            *(['--calibration-profile',a.calibration_profile.resolve()] if a.calibration_profile else []))
    manifest=out/'finetune.json'
    run(sys.executable,'prepare_tabletop_finetune.py','--observation',out/'current',
        '--reference-observation',out/'reference','--camera-profile',a.camera_profile.resolve(),'--output',manifest)
    if manifest.exists():
        run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
            '--output',manifest.with_suffix('.collision.json'))
    print(json.dumps(dict(status='LOCAL_CORRECTION_REVIEWED' if manifest.exists() else 'LOCAL_ALIGNMENT_WITHIN4MM',
        hardware_control_sent=False,output=str(out))),flush=True)


if __name__=='__main__':main()
