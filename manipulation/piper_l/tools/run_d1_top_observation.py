#!/usr/bin/env python3
"""Go2 coarse top view -> (optional second view) -> no-contact approach.

No reset, arm enable, descent, jaw command or grasp. Every movement uses the
existing stream executor, incident latch and independent command-path check.
"""
import argparse,json,os,subprocess,sys
from pathlib import Path
from datetime import datetime
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from piper_l_task.checked_sdk_routing import forward_checked_sdk_flag
SDK=Path('/home/liuzeqi/.venvs/piper-l-readonly/bin/python')
SDK_SITE=Path('/home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages')
VISION=Path('/home/liuzeqi/miniconda3/envs/isaaclab/bin/python')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--sdk-python',type=Path,default=SDK)
    p.add_argument('--sdk-site',type=Path,default=SDK_SITE)
    p.add_argument('--vision-python',type=Path,default=VISION)
    p.add_argument('--finetune-calibration-profile',type=Path)
    p.add_argument('--stream-record',type=Path)
    p.add_argument('--pregrasp-clearance-mm',type=float,default=80.)
    p.add_argument('--sdk-checked-waypoints',action='store_true',
        help='forward the reviewed SDK backend into no-contact hover stages only')
    p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='')
    p.add_argument('--motion-session',type=Path)
    p.add_argument('--stop-after-coarse',action='store_true')
    p.add_argument('--output',type=Path)
    p.add_argument('--object',choices=('yellow_cube','bowl','zucchini'),default='yellow_cube')
    p.add_argument('--side',choices=('left','right','front'))
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args()
    if a.execute and a.confirm!='SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT':
        p.error('supervised no-contact authorization required')
    if a.execute and a.finetune_calibration_profile:
        from piper_l_task.height_calibration import read_profile
        from piper_l_task.sensor_geometry import require_qualified
        require_qualified(read_profile(a.finetune_calibration_profile,ROOT),ROOT)
    out=a.output.resolve() if a.output else ROOT/'output'/('d1_top_observe_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir()
    print('D1 TOP OBSERVATION SESSION: '+str(out),flush=True)
    env=dict(os.environ);env['PYTHONPATH']=str(a.sdk_site)+os.pathsep+env.get('PYTHONPATH','')
    def run(python,tool,*args,accepted=(0,)):
        extra=forward_checked_sdk_flag(tool,args,a.sdk_checked_waypoints)
        result=subprocess.run([str(python),str(ROOT/'tools'/tool),*map(str,args),*extra,*(['--motion-session',str(a.motion_session.resolve())] if a.motion_session and tool in ('run_bench_home.py','resume_cube_no_contact.py','run_cube_finetune.py') else [])],cwd=ROOT,env=env)
        if result.returncode not in accepted:raise subprocess.CalledProcessError(result.returncode,tool)
        return result.returncode
    def capture(name):
        obs=out/name
        run(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',obs)
        # D1 COARSE needs a detected target and a supported ground plane,
        # not the complete top rectangle that is measured only after moving.
        # Missing/ambiguous target or bad depth/plane still fails this capture.
        run(a.vision_python,'analyze_tabletop.py','--object',a.object,'--observation',obs,'--stage','coarse')
        hint=obs/'view_hint.json'
        run(sys.executable,'prepare_top_observation_hint.py','--observation',obs,'--output',hint)
        if a.side:
            from piper_l_task.side_observation import check_target_side
            check_target_side(a.side,json.loads(hint.read_text())['object_geometry']['surface_center_m'])
        return obs,hint
    try:
        obs,hint=capture('coarse_hint')
        record=a.stream_record
        if a.execute and record is None and not a.sdk_checked_waypoints:
            short=out/'short';short.mkdir();manifest=short/'short_stream.json'
            run(sys.executable,'prepare_stream_short_test.py','--speed-percent',a.speed_percent,'--observation',obs,
                '--scene-report',hint,'--camera-profile',a.camera_profile,'--output',manifest)
            run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,'--output',manifest.with_suffix('.collision.json'))
            run(a.sdk_python,'run_bench_home.py','--channel','can0','--stage','tabletop-hover','--hover-plan',manifest,
                '--commission-timed-stream','--speed-percent',str(a.speed_percent),'--execute','--confirm','SUPERVISED_PIPER_L_STREAM_SHORT_TEST',
                '--output',short/'execute.jsonl')
            record=short/'commissioning_record.json'
            run(sys.executable,'record_stream_commissioning.py','--test-directory',short,'--output',record)
            obs,hint=capture('after_short')
        # The Go2 coarse approach is already top-down. Do not replay D1's
        # second 35..60cm top-view search when the actual camera already covers
        # the accepted coarse target. Full geometry still runs on the
        # current stationary acquisition before a checked close approach.
        from piper_l_task.coarse_view_handoff import decision
        sample=json.loads((obs/'sample.json').read_text())
        metadata=json.loads((obs/'metadata.json').read_text())
        current_hint=json.loads(hint.read_text())
        hand=json.loads((ROOT/'config/hand_eye_20261024.json').read_text())
        policy=decision(sample,metadata,hand,current_hint)
        (out/'coarse_view_handoff.json').write_text(json.dumps(policy,indent=2)+'\n')
        print('COARSE_VIEW_HANDOFF: '+json.dumps(policy),flush=True)
        if policy['status']=='USE_CURRENT_VIEW':
            if not a.execute:
                print('READONLY: current view is usable; no motion sent',flush=True)
                return
            run(sys.executable,'resume_cube_no_contact.py','--object',a.object,
                '--speed-percent',a.speed_percent,'--sdk-python',a.sdk_python,
                '--sdk-site',a.sdk_site,'--vision-python',a.vision_python,
                '--camera-profile',a.camera_profile,
                *(['--stream-record',record] if record is not None else []),
                '--from-live-top-view','--pregrasp-clearance-mm',a.pregrasp_clearance_mm,
                '--output',out/'no_contact',
                '--reuse-top-observation',obs,
                *(['--stop-after-coarse'] if a.stop_after_coarse else []),
                '--execute','--confirm',a.confirm,
                *(['--finetune-calibration-profile',a.finetune_calibration_profile] if a.finetune_calibration_profile else []))
            (out/'result.json').write_text(json.dumps(dict(
                status='COARSE_VIEW_REUSED_AND_NO_CONTACT_SEQUENCE_RETURNED',
                target_side=a.side,top_observation_manifest=None,
                stream_record=str(record) if record is not None else None,no_contact_result=str(out/'no_contact/result.json'),
                descent_executed=False,grasp_executed=False),indent=2)+'\n')
            return
        plan=obs/'top_view_plan.json';manifest=obs/'top_view_manifest.json' 
        run(sys.executable,'run_tabletop_planning.py','--top-observation','--proposal',hint,
            '--camera-profile',a.camera_profile,'--output',plan)
        run(sys.executable,'prepare_top_observation.py','--speed-percent',a.speed_percent,'--plan',plan,'--output',manifest)
        run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,'--output',manifest.with_suffix('.collision.json'))
        if not a.execute:
            print('READONLY: top view planned and screened; no motion sent',flush=True);return
        run(a.sdk_python,'run_bench_home.py','--channel','can0','--stage','tabletop-hover','--hover-plan',manifest,
            *(['--stream-record',record] if record is not None else []),'--speed-percent',str(a.speed_percent),'--execute','--confirm',a.confirm,'--output',obs/'top_view_execute.jsonl')
        run(sys.executable,'resume_cube_no_contact.py','--object',a.object,'--speed-percent',a.speed_percent,'--sdk-python',a.sdk_python,'--sdk-site',a.sdk_site,'--vision-python',a.vision_python,
            '--camera-profile',plan.with_suffix('.camera.json'),*(['--stream-record',record] if record is not None else []),
            '--top-observation-manifest',manifest,'--pregrasp-clearance-mm',a.pregrasp_clearance_mm,
            '--output',out/'no_contact',*(['--stop-after-coarse'] if a.stop_after_coarse else []),
            '--execute','--confirm',a.confirm,
            *(['--finetune-calibration-profile',a.finetune_calibration_profile] if a.finetune_calibration_profile else []))
        (out/'result.json').write_text(json.dumps(dict(status='TOP_OBSERVATION_AND_NO_CONTACT_SEQUENCE_RETURNED',
            target_side=a.side,top_observation_manifest=str(manifest),stream_record=str(record) if record is not None else None,no_contact_result=str(out/'no_contact/result.json'),descent_executed=False,grasp_executed=False),indent=2))
    except BaseException as exc:
        (out/'failure.json').write_text(json.dumps(dict(reason=str(exc),automatic_retry=False,automatic_reset=False),indent=2))
        raise

if __name__=='__main__':main()
