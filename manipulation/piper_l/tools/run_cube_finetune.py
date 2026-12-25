#!/usr/bin/env python3
"""Original D1 stop-and-look FINETUNE, wired to existing PiPER-L bench tools.

Default evaluates one correction without motion. Explicit execute automates
only the already commissioned no-contact loop, never descent/close/lift.
"""
import argparse,hashlib,json,math,os,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.checked_sdk_routing import forward_checked_sdk_flag
from piper_l_task.d1_cube_task import D1CubeTask


def observe_with_ground_recheck(folder, observe_pair):
    """Reacquire one independent pair after a support measurement failure."""
    labels = ('reference', 'current')

    def stamps(path):
        return [json.loads((path/label/'sample.json').read_text())['camera_stamp_s']
                for label in labels if (path/label/'sample.json').is_file()]

    try:
        return observe_pair(folder)
    except (RuntimeError, subprocess.CalledProcessError):
        reports = []
        for label in labels:
            path = folder/label/'analysis/report.json'
            if path.is_file():
                reports.append(json.loads(path.read_text()))
        failures = [r.get('reason') for r in reports if r.get('status') == 'BLOCKED_NO_EXECUTION']
        if len(failures)!=1 or failures[0] not in (
            'refined ground normal violates gravity constraint',
            'no gravity-consistent ground plane found',
            'insufficient visible support-surface depth',
            'insufficient finite factory-depth orientation support',
        ):
            raise
        previous = stamps(folder)
        if not previous or not all(math.isfinite(t) for t in previous):
            raise
        archived = folder.with_name(folder.name+'_ground_normal_failed')
        if archived.exists():
            raise
        folder.rename(archived)
        print(json.dumps(dict(phase='FINETUNE_GROUND_NORMAL_RECAPTURE', reason=failures[0],
                              archived=str(archived), no_hardware_motion=True)), flush=True)
    result = observe_pair(folder)
    newer = stamps(folder)
    if (len(newer) != 2 or not all(math.isfinite(t) for t in newer)
            or not max(previous) < newer[0] < newer[1]):
        raise RuntimeError('FINETUNE ground-normal recapture did not obtain two new frames')
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--vision-python',required=True,type=Path)
    p.add_argument('--sdk-python',required=True,type=Path)
    p.add_argument('--sdk-site',required=True,type=Path)
    p.add_argument('--stream-record',type=Path)
    p.add_argument('--calibration-profile',type=Path,help='verified near-field profile; checked on every new view')
    p.add_argument('--sdk-checked-waypoints',action='store_true',
        help='forward the reviewed SDK backend into no-contact hover stages only')
    p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='')
    p.add_argument('--motion-session',type=Path)
    p.add_argument('--object',choices=('yellow_cube','bowl','zucchini'),default='yellow_cube')
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args()
    if a.execute and a.confirm!='SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT':
        p.error('supervised no-contact authorization required')
    if a.execute and a.calibration_profile:
        from piper_l_task.height_calibration import read_profile
        from piper_l_task.sensor_geometry import require_qualified
        require_qualified(read_profile(a.calibration_profile,ROOT),ROOT)
    out=a.output.resolve();out.relative_to(ROOT);out.mkdir(exist_ok=False)
    direct=a.sdk_checked_waypoints
    env=dict(os.environ);env['PYTHONPATH']=str(a.sdk_site.resolve())+os.pathsep+env.get('PYTHONPATH','')
    worker=None
    def run(python,script,*args,env=None):
        if script=='analyze_tabletop.py' and worker is not None:
            return worker.analyze(args)
        extra=forward_checked_sdk_flag(script,args,a.sdk_checked_waypoints)
        if (str(python)==sys.executable
                and script in ('prepare_tabletop_finetune.py','prepare_tabletop_hover.py')
                and os.environ.get('PIPER_SUBPROCESS_FINETUNE_TOOLS','0')!='1'):
            tools_dir=str(ROOT/'tools')
            if tools_dir not in sys.path:
                sys.path.insert(0,tools_dir)
            str_argv=[*map(str,args),*extra]
            if script=='prepare_tabletop_finetune.py':
                import prepare_tabletop_finetune as _ptf
                rc=_ptf.main(str_argv)
            else:
                import prepare_tabletop_hover as _pth
                rc=_pth.main(str_argv)
            if rc not in (None,0):
                raise subprocess.CalledProcessError(int(rc),script)
            return
        subprocess.run([str(python),str(ROOT/'tools'/script),*map(str,args),*extra,*(['--motion-session',str(a.motion_session.resolve())] if a.motion_session and script=='run_bench_home.py' else [])],cwd=ROOT,env=env,check=True)
    class Runtime:
        simulation=False
        index=0
        def now(self):return time.time()
        def observe(self,stage):
            self.folder=out/f'round_{self.index}';self.index+=1
            return observe_with_ground_recheck(self.folder,self._observe_pair)
        def _observe_pair(self,folder):
            folder.mkdir()
            labels=('reference','current')  # Two fresh full RGB-D observations; 3mm agreement checked downstream.
            capture_receipts={}
            # Capture still owns CAN/USB synchronization, stationary-arm
            # evidence and fresh timestamps for every independent view.
            # Only file-based reference inference overlaps the NEXT capture.
            def _capture(label):
                folder=self.folder/label
                run(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',folder,env=env)
                # The collector has already checked camera timestamp domain,
                # server receipt freshness, CAN pairing and stationary joints.
                # Preserve that acquisition-time receipt before slow inference.
                meta=json.loads((folder/'camera_metadata.json').read_text())
                timing=json.loads((folder/'camera_timing.json').read_text())
                receipt=meta.get('frame_received_wall_s') if timing.get('camera_server_receipt_verified') is True else None
                capture_receipts[label]=receipt
            def _analyze(label):
                folder=self.folder/label
                run(a.vision_python,'analyze_tabletop.py','--object',a.object,'--observation',folder,
                    *(['--calibration-profile',a.calibration_profile.resolve()] if a.calibration_profile else []))
            from piper_l_task.finetune_overlap import collect_and_analyze
            collect_and_analyze(labels,_capture,_analyze,
                overlap=(worker is not None and not (ROOT/'config/finetune_sequential_mode.flag').exists()),
                on_timing=lambda timings:print(json.dumps(dict(
                    phase='FINETUNE_OBSERVATION_TIMING',round_index=self.index-1,**timings),
                    ensure_ascii=False),flush=True))
            folder=self.folder/'current'
            return dict(sample=json.loads((folder/'sample.json').read_text()),
                        report=json.loads((folder/'analysis/report.json').read_text()),
                        capture_checked_at_time_s=capture_receipts['current'])
        def plan_finetune(self,obs):
            manifest=self.folder/'finetune.json'
            if direct:
                return self.plan_direct(manifest)
            run(sys.executable,'prepare_tabletop_finetune.py','--speed-percent',a.speed_percent,'--observation',self.folder/'current',
                '--reference-observation',self.folder/'reference','--camera-profile',a.camera_profile.resolve(),'--output',manifest,
                *(['--timed-stream'] if a.stream_record else []))
            if not manifest.exists():
                from piper_l_task.model import PiperLModel
                from piper_l_task.tabletop_finetune import correction
                m=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
                from piper_l_task.d1_perception import finetune_policy
                policy=finetune_policy(a.object)
                return correction(m,obs['sample']['joints_rad'],obs['report']['object_geometry']['surface_center_m'],obs['report']['table']['normal'],step_m=policy['step_m'],gain=policy['gain'])
            run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
                '--output',manifest.with_suffix('.collision.json'))
            source=json.loads(manifest.with_suffix('.source.json').read_text())['result']
            import math
            source['correction_distance_m']=math.sqrt(sum(v*v for v in source['requested_delta_base_m']))
            source['manifest']=str(manifest)
            return source
        def plan_direct(self,manifest,*,previous_error=None):
            current=self.folder/'current'
            reference=self.folder/'reference'
            decision=self.folder/'direct_decision.json'
            run(sys.executable,'prepare_tabletop_finetune.py','--speed-percent',a.speed_percent,
                '--observation',current,'--reference-observation',reference,
                '--camera-profile',a.camera_profile.resolve(),'--output',manifest,
                '--direct-proposal',decision)
            result=json.loads(decision.read_text())
            if result['aligned']:
                return result
            if previous_error is not None and result['error_m']>previous_error+.003:
                raise RuntimeError('direct pregrasp lateral error increased after measured correction')
            if self.index==3 and a.execute:
                return result
            proposal=current/'analysis/direct_pregrasp.json'
            proposal.write_text(json.dumps(result.pop('proposal'))+'\n')
            plan=self.folder/'direct_plan.json'
            run(sys.executable,'run_tabletop_planning.py','--pregrasp-only',
                '--proposal',proposal,'--camera-profile',a.camera_profile.resolve(),'--output',plan)
            checked_camera=plan.with_suffix('.camera.json')
            camera_data=json.loads(checked_camera.read_text())
            input_camera=json.loads(a.camera_profile.read_text())
            prior_padding={box['name']:box['padding_per_face_m'] for box in input_camera.get('boxes',[])}
            for box in camera_data['boxes']:
                if box['name']=='wrist_d435i_housing':
                    box['padding_per_face_m']=max(.015,box['padding_per_face_m'],prior_padding.get(box['name'],0))
            checked_camera.write_text(json.dumps(camera_data,indent=2)+'\n')
            run(sys.executable,'prepare_tabletop_hover.py','--timed-stream',
                '--speed-percent',a.speed_percent,'--plan',plan,'--output',manifest,
                *(['--fine-calibration-profile',a.calibration_profile.resolve()] if a.calibration_profile else []))
            data=json.loads(manifest.read_text())
            from piper_l_task.model import PiperLModel
            from piper_l_task.cube_grasp import CubeGraspParameters
            from piper_l_task.object_grasp import parameters
            model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
            parameters(data['target_body'],model.fk(data['goal_joints_rad']),CubeGraspParameters())
            data['operation']='LOCAL_NO_DESCENT_FINETUNE'
            for path in (decision,proposal,current/'analysis/report.json',current/'sample.json',
                         reference/'analysis/report.json',reference/'sample.json',
                         ROOT/'piper_l_task/direct_pregrasp.py',ROOT/'tools/prepare_tabletop_finetune.py'):
                data['source_hashes'][str(path.relative_to(ROOT))]=hashlib.sha256(path.read_bytes()).hexdigest()
            manifest.write_text(json.dumps(data,indent=2)+'\n')
            run(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
                '--output',manifest.with_suffix('.collision.json'))
            return dict(result,manifest=str(manifest))
        def execute_checked(self,phase,local):
            if not a.execute:raise RuntimeError('READONLY: correction planned; no motion authorized')
            log=self.folder/'execute.jsonl'
            run(a.sdk_python,'run_bench_home.py','--channel','can0','--stage','tabletop-hover',
                '--hover-plan',local['manifest'],'--speed-percent',str(a.speed_percent),'--execute',
                '--confirm',a.confirm,'--output',log,
                *(['--stream-record',a.stream_record.resolve()] if a.stream_record else []))
            rows=[json.loads(s) for s in log.read_text().splitlines()]
            if any(r.get('phase')=='FAILED_NO_AUTOMATIC_RETRY' for r in rows):raise RuntimeError('motion failed')
            return dict(measured_endpoint=any(r.get('phase')=='TABLETOP_NO_CONTACT_HOVER_HELD' for r in rows))
        def fail_hold(self,reason):
            (out/'failure.json').write_text(json.dumps(dict(reason=reason,automatic_retry=False,
                automatic_reset=False,gripper_operation=False),ensure_ascii=False,indent=2)+'\n')
    from piper_l_task.piper_finetune_policy import effective_finetune_policy
    policy=effective_finetune_policy(a.object)
    (out/'finetune_policy_effective.json').write_text(
        json.dumps(dict(target_class=a.object, strategy='direct_pregrasp' if direct else 'local_step', **policy),
                   ensure_ascii=False, indent=2)+'\n'
    )
    runtime=Runtime();task=D1CubeTask(runtime,target_class=a.object,max_corrections=policy['max_corrections'],max_total_m=policy['max_total_m'])
    try:
        from piper_l_task.analysis_worker import AnalysisWorker
        worker=AnalysisWorker(a.vision_python,ROOT/'tools/analyze_tabletop.py',a.object,
                              out/'vision_worker.log',defer_ready=True)
        if a.execute:
            if direct:
                previous=None
                for index in range(3):
                    final=task.observe('FINETUNE_GRASP')
                    local=runtime.plan_direct(runtime.folder/'finetune.json',previous_error=previous)
                    if local['aligned']:
                        break
                    if index==2:
                        raise RuntimeError('direct pregrasp still unaligned after two measured corrections')
                    task.move('FINETUNE_CORRECTION',local)
                    previous=local['error_m']
            else:
                final=task.fine_tune()
            result=dict(status='FINETUNE_ALIGNED',observation=str(runtime.folder/'current'),
                camera_stamp_s=final['sample']['camera_stamp_s'],gripper_operation=False)
        else:
            obs=task.observe('FINETUNE_GRASP');local=runtime.plan_finetune(obs)
            result=dict(status='LOCAL_ALIGNMENT_WITHIN4MM' if local['aligned'] else 'LOCAL_CORRECTION_REVIEWED',
                error_m=local['error_m'],hardware_control_sent=False,gripper_operation=False)
        (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)
    except Exception as exc:
        runtime.fail_hold(str(exc));raise
    finally:
        if worker is not None:worker.close()


if __name__=='__main__':main()
