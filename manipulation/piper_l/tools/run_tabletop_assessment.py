#!/usr/bin/env python3
"""Collect -> old vision -> registered collision planning -> hover proposal.

Only passive CAN acquisition and isolated planning. Never imports an arm SDK or
calls an actuator entry. Existing separate Python environments are reused.
"""
import argparse,json,os,shutil,subprocess,sys,time,urllib.request
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--reuse-observation',type=Path)
    p.add_argument('--vision-python',required=True,type=Path)
    p.add_argument('--sdk-site',required=True,type=Path)
    p.add_argument('--camera-profile',type=Path,default=ROOT/'config/desktop_camera.json')
    p.add_argument('--continuous-segments',action='store_true')
    p.add_argument('--timed-stream',action='store_true')
    p.add_argument('--pregrasp-clearance-mm',type=float,default=80.)
    p.add_argument('--fine-calibration-profile',type=Path)
    p.add_argument('--object',choices=('yellow_cube','bowl','zucchini'),default='yellow_cube')
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args();output=a.output.resolve()
    if output.exists():raise FileExistsError(output)
    if not (a.sdk_site/'can').is_dir():raise ValueError('existing Python3.10 python-can site required')
    deadline=time.monotonic()+1.5;status=None;last_err=None
    while True:
        try:
            with urllib.request.urlopen('http://127.0.0.1:8766/api/status',timeout=1.) as r:
                status=json.load(r)
            last_err=None
            age=status.get('frame_age_s')
            if not status.get('error') and age is not None and 0<=age<=.6:
                break
        except Exception as exc:
            last_err=exc
        if time.monotonic()>=deadline:
            detail=f'status={status!r}' if last_err is None else f'err={last_err!r}'
            raise RuntimeError(f'start fresh tabletop wrist preview before assessment ({detail})')
        time.sleep(.15)
    def run(python,script,*args,env=None):
        subprocess.run([str(python),str(ROOT/'tools'/script),*map(str,args)],check=True,cwd=ROOT,env=env)
    env=dict(os.environ);env['PYTHONPATH']=str(a.sdk_site.resolve())+os.pathsep+env.get('PYTHONPATH','')
    reusable=False
    if a.reuse_observation:
        source=a.reuse_observation.resolve(strict=True)
        source.relative_to(output.parent.parent)
        sample=json.loads((source/'sample.json').read_text())
        reusable=(sample['kind']=='STATIONARY_TABLETOP_RGBD' and 0<=time.time()-sample['camera_stamp_s']<=300)
    if reusable:
        output.mkdir()
        for path in source.iterdir():
            if path.is_file():
                shutil.copy2(path,output/path.name)
        print(json.dumps(dict(phase='REUSED_STATIONARY_TOP_RGBD',source=str(source),
                              camera_stamp_s=sample['camera_stamp_s'])),flush=True)
    else:
        run(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',output,env=env)
    # This is still the distant view; the near-field profile constrains the
    # destination below, not these raw pixels outside its verified interval.
    run(a.vision_python,'analyze_tabletop.py','--object',a.object,'--observation',output,'--pregrasp-clearance-mm',a.pregrasp_clearance_mm)
    plan=output/'analysis/plan_with_mount.json'
    proposal=output/'analysis/report.json'
    if a.object=='yellow_cube' and a.fine_calibration_profile:
        proposal=output/'analysis/fine_observation_proposal.json'
        run(sys.executable,'prepare_fine_observation_depth.py','--proposal',output/'analysis/report.json',
            '--profile',a.fine_calibration_profile.resolve(),'--output',proposal)
    run(sys.executable,'run_tabletop_planning.py','--proposal',proposal,'--camera-profile',a.camera_profile,'--output',plan,'--pregrasp-only')
    manifest=output/'analysis/hover_manifest.json'
    run(sys.executable,'prepare_tabletop_hover.py','--speed-percent',a.speed_percent,'--plan',plan,'--output',manifest,
        *(['--continuous-segments'] if a.continuous_segments else []),
        *(['--fine-calibration-profile',a.fine_calibration_profile.resolve()] if a.fine_calibration_profile else []),
        *(['--timed-stream'] if a.timed_stream else []))
    run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
        '--output',manifest.with_suffix('.collision.json'))
    # No matplotlib render in the hardware task: the checked JSON manifest is enough.
    (output/'assessment.json').write_text(json.dumps(dict(status='READY_FOR_SUPERVISED_NO_CONTACT_HOVER',
        observation=str(output),hover_manifest=str(manifest),grasp_executed=False,
        hardware_control_sent=False),ensure_ascii=False,indent=2)+'\n')
    print('ASSESSMENT COMPLETE: no arm control or gripper command sent; '+str(output),flush=True)


if __name__=='__main__':main()
