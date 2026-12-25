#!/usr/bin/env python3
"""D1-style observe -> candidate approach -> automatic FINETUNE; no grip/descent.

Uses fresh inputs at every boundary and the existing commissioned bench entry.
Default plans only. Does not reset/enable the arm or operate the gripper.
"""
import argparse,json,os,subprocess,sys
from datetime import datetime
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT.parent/'src/d1_manipulation/python'))
from piper_l_task.checked_sdk_routing import forward_checked_sdk_flag
import math


def _reacquire_coarse_after_plane_failure(run, python, args, coarse, *, max_attempts=3,
                                          first_observation=None):
    """Reacquire a genuinely new stationary RGB-D frame after one specific fit failure.

    This function only calls run_tabletop_assessment.py (capture, infer, plan,
    collision screen, all without arm control). A failed attempt's original
    observation/analysis is renamed and retained for offline inspection.
    Unrelated failures and repeated invalid gravity normals still stop.
    """
    if not 1 <= max_attempts <= 3:
        raise ValueError('bounded coarse frame budget required')
    previous_stamp = None
    for attempt in range(1, max_attempts+1):
        try:
            reuse=('--reuse-observation',first_observation) if attempt==1 and first_observation else ()
            run(python, 'run_tabletop_assessment.py', *args, *reuse)
        except subprocess.CalledProcessError:
            report_path = coarse/'analysis/report.json'
            try:
                report = json.loads(report_path.read_text())
            except (OSError, ValueError, TypeError):
                raise  # No reliable error classification: fail closed.
            exact_failure = (report.get('status') == 'BLOCKED_NO_EXECUTION'
                and report.get('reason') == 'refined ground normal violates gravity constraint')
            if not exact_failure or attempt == max_attempts:
                raise
            try:
                sample=json.loads((coarse/'sample.json').read_text())
                stamp=float(sample['camera_stamp_s'])
            except (OSError, ValueError, TypeError, KeyError):
                raise  # No traceable observation: fail closed.
            if not math.isfinite(stamp) or (previous_stamp is not None and stamp <= previous_stamp):
                raise RuntimeError('GROUND_NORMAL_RECAPTURE_STALE_OR_UNTRACEABLE_FRAME')
            previous_stamp=stamp
            archived=coarse.with_name(coarse.name+'_ground_normal_failed_'+str(attempt))
            if archived.exists() or coarse.is_symlink() or not coarse.is_dir():
                raise RuntimeError('GROUND_NORMAL_RECAPTURE_ARCHIVE_CONFLICT')
            coarse.rename(archived)
            print('GROUND_NORMAL_FRESH_RGBD_RETRY',json.dumps(dict(attempt=attempt,
                next_attempt=attempt+1, archived=str(archived), prior_camera_stamp_s=stamp,
                no_hardware_motion=True),ensure_ascii=False),flush=True)
            continue
        # A successful assessment must be based on a newer frame, not a replayed
        # RANSAC result on the same frame with a different random hypothesis.
        if previous_stamp is not None:
            sample=json.loads((coarse/'sample.json').read_text())
            stamp=float(sample['camera_stamp_s'])
            if not math.isfinite(stamp) or stamp <= previous_stamp:
                raise RuntimeError('GROUND_NORMAL_RECAPTURE_DID_NOT_GET_NEW_FRAME')
        if attempt > 1:
            print('GROUND_NORMAL_FRESH_RGBD_RECOVERED',json.dumps(dict(
                attempts=attempt, camera_stamp_s=stamp, geometric_thresholds_unchanged=True)),flush=True)
        return attempt
    raise AssertionError('unreachable: exhausted attempts must raise')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sdk-python',required=True,type=Path)
    p.add_argument('--sdk-site',required=True,type=Path)
    p.add_argument('--vision-python',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--stream-record',type=Path)
    p.add_argument('--top-observation-manifest',type=Path,
        help='continue after measured arrival at the checked D1 top-view pose')
    p.add_argument('--from-live-top-view',action='store_true',
        help='resume an already-held top view using current FK/calibration, never replay an old path')
    p.add_argument('--reuse-top-observation',type=Path)
    p.add_argument('--pregrasp-clearance-mm',type=float,default=80.)
    p.add_argument('--finetune-calibration-profile',type=Path,
        help='near-field only: coarse view keeps its original calibration')
    p.add_argument('--sdk-checked-waypoints',action='store_true',
        help='forward the reviewed SDK backend into no-contact hover stages only')
    p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='')
    p.add_argument('--motion-session',type=Path)
    p.add_argument('--stop-after-coarse',action='store_true')
    p.add_argument('--output',type=Path)
    p.add_argument('--object',choices=('yellow_cube','bowl','zucchini'),default='yellow_cube')
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args()
    if a.top_observation_manifest and a.from_live_top_view:
        p.error('choose measured transition evidence or independent live top view')
    if a.reuse_top_observation and not (a.from_live_top_view and a.output and
            a.reuse_top_observation.resolve().parent==a.output.resolve().parent):
        p.error('observation reuse requires the current top-view session')
    if a.execute:
        if a.finetune_calibration_profile:
            from piper_l_task.height_calibration import read_profile
            from piper_l_task.sensor_geometry import require_qualified
            require_qualified(read_profile(a.finetune_calibration_profile,ROOT),ROOT)
        if a.confirm!='SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT' or (a.stream_record is None and not a.sdk_checked_waypoints):
            p.error('supervised no-contact token and fresh short-stream record required')
        if a.stream_record is not None:
            from piper_l_task.stream_record import verify_for_session
            import time
            verify_for_session(a.stream_record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),a.motion_session)
    out=a.output.resolve() if a.output else ROOT/'output'/('d1_cube_no_contact_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir()
    print('NO-CONTACT TASK OUTPUT: '+str(out),flush=True)
    env=dict(os.environ);env['PYTHONPATH']=str(a.sdk_site.resolve())+os.pathsep+env.get('PYTHONPATH','')
    def run(python,script,*args,env=None):
        extra=forward_checked_sdk_flag(script,args,a.sdk_checked_waypoints)
        subprocess.run([str(python),str(ROOT/'tools'/script),*map(str,args),*extra,*(['--motion-session',str(a.motion_session.resolve())] if a.motion_session and script in ('run_bench_home.py','resume_cube_no_contact.py','run_cube_finetune.py') else [])],cwd=ROOT,env=env,check=True)
    try:
        initial=a.reuse_top_observation or out/'initial'
        if not a.reuse_top_observation:
            run(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',initial,env=env)
        sample=json.loads((initial/'sample.json').read_text())
        from piper_l_task.bench_tabletop_observe import observe_start
        import math
        if a.from_live_top_view:
            from piper_l_task.top_observation import verify_live_top_view
            verify_live_top_view(sample,json.loads((initial/'metadata.json').read_text()),
                json.loads((ROOT/'config/hand_eye_20261024.json').read_text()))
        elif a.top_observation_manifest:
            from piper_l_task.top_observation import verify_top_arrival
            verify_top_arrival(a.top_observation_manifest,sample,ROOT)
        else:
            observe_start(sample['joints_rad'])
        if not (a.top_observation_manifest or a.from_live_top_view) and abs(math.degrees(sample['joints_rad'][4]))<.25:
            import numpy as np
            from piper_l_task.tabletop import camera_transform,table_plane
            from piper_l_task.rgbd_record import validate_record
            metadata=json.loads((initial/'metadata.json').read_text())
            _,raw=validate_record(initial/'rgbd.npz',metadata)
            t=camera_transform(sample,metadata,json.loads((ROOT/'config/hand_eye_20261024.json').read_text()))
            table=table_plane(raw.astype(float)*metadata['depth_scale_m'],metadata['intrinsics'],t,legacy_desktop_roi=True)
            snapshot=initial/'observe_start.json';check=initial/'observe_collision.json'
            snapshot.write_text(json.dumps(dict(joints_rad=sample['joints_rad'],gripper_width_m=sample['gripper_width_m'],
                goal_j5_deg=15,execution_mode='continuous_segments',table=table,camera_profile=str(a.camera_profile.resolve())),indent=2)+'\n')
            run(sys.executable,'run_calibration_collision_check.py','--observe-snapshot',snapshot,'--output',check)
            if not a.execute:
                print('READONLY: observation move planned; no motion sent',flush=True);return
            run(a.sdk_python,'run_bench_home.py','--channel','can0','--stage','tabletop-observe',
                '--continuous-segments','--observe-j5-deg','15','--observe-plan',check,'--speed-percent','1',
                '--execute','--confirm','SUPERVISED_PIPER_L_TABLETOP_OBSERVE','--output',initial/'observe_execute.jsonl')
        coarse=out/'coarse'
        assessment_args=('--camera-profile',a.camera_profile,'--object',a.object,'--speed-percent',a.speed_percent,
            '--output',coarse,'--timed-stream','--vision-python',a.vision_python,'--sdk-site',a.sdk_site,
            '--pregrasp-clearance-mm',a.pregrasp_clearance_mm,
            *(['--fine-calibration-profile',a.finetune_calibration_profile.resolve()] if a.finetune_calibration_profile else []))
        reuse=initial if a.reuse_top_observation and a.from_live_top_view else None
        _reacquire_coarse_after_plane_failure(run,sys.executable,assessment_args,coarse,
                                             max_attempts=3,first_observation=reuse)
        if not a.execute:
            print('READONLY: current cube approach planned; no motion sent',flush=True);return
        rec_args = ('--stream-record', a.stream_record.resolve()) if a.stream_record is not None else ()
        run(a.sdk_python,'run_bench_home.py','--channel','can0','--stage','tabletop-hover',
            '--hover-plan',coarse/'analysis/hover_manifest.json',*rec_args,
            '--speed-percent',str(a.speed_percent),'--execute','--confirm',a.confirm,'--output',coarse/'execute.jsonl')
        if a.stop_after_coarse:
            (out/'result.json').write_text(json.dumps(dict(status='COARSE_HELD_NO_DESCENT',camera_profile=str(coarse/'analysis/plan_with_mount.camera.json'),stream_record=str(a.stream_record) if a.stream_record is not None else None))+'\n')
            return
        fine=out/'finetune'
        run(sys.executable,'run_cube_finetune.py','--object',a.object,'--speed-percent',a.speed_percent,'--output',fine,
            '--camera-profile',coarse/'analysis/plan_with_mount.camera.json','--vision-python',a.vision_python,
            '--sdk-python',a.sdk_python,'--sdk-site',a.sdk_site,*rec_args,
            '--execute','--confirm',a.confirm,
            *(['--calibration-profile',a.finetune_calibration_profile.resolve()] if a.finetune_calibration_profile else []))
        observation=Path(json.loads((fine/'result.json').read_text())['observation'])
        proposal=out/'full_grasp_proposal.json'
        run(sys.executable,'plan_full_grasp_offline.py','--observation',observation,'--output',proposal)
        run(sys.executable,'run_full_grasp_collision_screening.py','--proposal',proposal,
            '--object-report',observation/'analysis/report.json',
            '--camera-profile',coarse/'analysis/plan_with_mount.camera.json','--output',out/'full_grasp_collision.json')
        result=dict(status='ALIGNED_AND_FINAL_PATH_REVIEWED_NO_GRASP',observation=str(observation),
                    full_grasp_proposal=str(proposal),gripper_operation=False,descent_executed=False)
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
    except Exception as exc:
        (out/'failure.json').write_text(json.dumps(dict(reason=str(exc),automatic_retry=False,automatic_reset=False),indent=2)+'\n')
        raise


if __name__=='__main__':main()
