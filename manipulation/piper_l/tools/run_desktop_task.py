#!/usr/bin/env python3
"""Attended desktop operator console. Default is read-only; no Go2/D1 control."""
import argparse
from contextlib import ExitStack, contextmanager
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.desktop_session import TOKEN,create,add_first_contact,add_carry
from piper_l_task.checked_sdk_routing import forward_checked_sdk_flag

NO_CONTACT='SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT'
CLASSES=('yellow_cube','bowl','zucchini')


def read(path):return json.loads(Path(path).read_text())


def write_json_atomic(path, value):
    """Do not expose an empty status JSON while the monitor is reading it."""
    path=Path(path)
    tmp=path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    try:
        with tmp.open('w', encoding='utf-8') as file:
            file.write(json.dumps(value,ensure_ascii=False)+'\n')
            file.flush()
            os.fsync(file.fileno())
        os.replace(tmp,path)
    finally:
        tmp.unlink(missing_ok=True)


def resume_height_context(folder,root,now,boot_id,*,normal=False):
    """Resume configuration after an explicitly repaired pre-contact geometry failure.

    No old coordinates, robot start, motion permit or trajectory is reused.
    The next run captures new actual joints and two fresh height observations.
    """
    root,folder=Path(root).resolve(),Path(folder).resolve();folder.relative_to(root/'output')
    failure=read(folder/'failure.json')
    reason=failure.get('reason','')
    geometry_failure=(reason.startswith('could not convert string to float:')
        or 'unverified top face dimensions' in reason or 'cube top shape/scale inconsistent with the known object' in reason)
    control_failure=any(text in reason for text in ('ReportedSpeedLimitExceeded','FAULT_STOP',
        'FAILED_NO_AUTOMATIC_RETRY','TrackingDeviation','CAN error frame'))
    if not geometry_failure or control_failure:
        raise ValueError('--resume-from只接续已修复的输入/几何检查问题；运动及控制故障不自动接续')
    if any((folder/name).exists() for name in ('contact_execute.jsonl','first_contact_consumed.json','carry_execute.jsonl')):
        raise ValueError('已经进入接触阶段，不能按空载高度输入失败接续')
    if (folder/'task_context.json').exists():context=read(folder/'task_context.json')
    elif (folder/'top_observe/no_contact/result.json').exists():
        context=read(folder/'top_observe/no_contact/result.json')
        if context.get('status')!='COARSE_HELD_NO_DESCENT':raise ValueError('缺少成功粗接近检查点')
    else:
        fine=read(folder/'finetune/result.json')
        if fine.get('status')!='FINETUNE_ALIGNED':raise ValueError('缺少成功微调检查点')
        logs=list(folder.glob('*_run_cube_finetune.log'))
        if len(logs)!=1:raise ValueError('接续配置不唯一')
        argv=json.loads(logs[0].read_text().splitlines()[0])['argv']
        context={k:argv[argv.index(flag)+1] for k,flag in [('stream_record','--stream-record'),('camera_profile','--camera-profile')]}
    record,camera=(Path(context[k]).resolve() for k in ('stream_record','camera_profile'))
    for path in (record,camera):path.relative_to(root/'output')
    from piper_l_task.stream_record import verify_record
    if normal:verify_record(record,root,now,boot_id,qualification_only=True)
    else:verify_record(record,root,now,boot_id)
    if not camera.is_file():raise ValueError('检查点相机模型缺失')
    return record,camera


def require_execute(args):
    if not args.execute or args.confirm!=TOKEN:
        raise ValueError('运动入口须明确追加 --execute --confirm '+TOKEN)
    non_interactive_ok = (
        (getattr(args,'command',None)=='run' and getattr(args,'side',None) in ('left','right','front'))
        or (getattr(args,'command',None)=='recover' and not getattr(args,'supported_restore',False))
        or getattr(args,'command',None)=='park'
    )
    if not sys.stdin.isatty() and not non_interactive_ok:
        raise ValueError('无交互终端的run须显式传入--side left/right及执行确认；支撑恢复/人工问答须使用现场终端')


class Console:
    @property
    def carry_only(self):
        """Legacy call sites/tests may provide args without the new CLI flag."""
        return bool(getattr(self.a, "carry_only", False))

    def __init__(self,args):
        self.a=args
        self.out=ROOT/'output'/('desktop_'+args.command+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        self.out.mkdir();self.session=None;self.index=0;self.stage=0
        self._vision_daemon=None;self._moveit_daemon_dir=None;self._moveit_warmup=None
        self.env=dict(os.environ)
        self.env['PYTHONPATH']=os.pathsep.join((str(args.sdk_site),str(ROOT),
            str(ROOT.parent/'src/d1_manipulation/python'),self.env.get('PYTHONPATH','')))
        self.camera=args.camera_profile.resolve();self.profile=args.table_profile.resolve()
        print('本次目录：'+str(self.out),flush=True)
        if args.command=='run':
            write_json_atomic(ROOT/'output/desktop_latest.json',dict(directory=str(self.out)))

    def event(self,message,stage=None,blocked=False):
        if stage is not None:self.stage=stage
        print(message,flush=True)
        write_json_atomic(self.out/'monitor_progress.json',dict(message=message,
            stage=self.stage,blocked=blocked,wall_s=time.time()))

    def tool(self,python,script,*args,accepted=(0,),interactive=False):
        with self.running_tool(python,script,*args,accepted=accepted,interactive=interactive) as finish:
            return finish()

    @contextmanager
    def running_tool(self,python,script,*args,accepted=(0,),interactive=False):
        from piper_l_task.terminal_status import STEPS
        self.index+=1
        index=self.index
        log=self.out/(f'{index:02d}_'+Path(script).stem+'.log')
        cmd=[str(python),str(ROOT/'tools'/script),*map(str,args)]
        if script=='run_bench_home.py' and '--channel' not in cmd:
            cmd+=['--channel','can0']
        cmd+=forward_checked_sdk_flag(script,cmd,
            getattr(self.a,'motion_backend','legacy')=='sdk-checked-waypoints')
        if self.session and '--motion-session' not in cmd and script in ('run_bench_home.py','recover_home.py',
                'run_d1_top_observation.py','resume_cube_no_contact.py','run_cube_finetune.py'):
            cmd+=['--motion-session',str(self.session)]
        label=STEPS.get(script,Path(script).stem)
        if self.a.command in ('native-joint-test','native-linear-test') and script=='prepare_side_observation.py':
            label='准备零位附近原生运动短测（不执行）'
        if script=='prepare_sdk_native_linear_short.py':label='规划原生直线上移5mm并返回（不执行）'
        if script=='check_payload_follow.py' and args and args[0]=='reference':
            label='记录夹持物体视觉参考（尚未抬升）'
        if script=='capture_held_contact.py':label='被动核验当前夹持反馈'
        self.event(f'[步骤{index:02d}] {label}')
        began=time.monotonic()
        with log.open('x') as f:
            f.write(json.dumps(dict(argv=cmd),ensure_ascii=False)+'\n');f.flush()
            proc=subprocess.Popen(cmd,cwd=ROOT,env=self.env,stdin=None,
                stdout=None if interactive else f,stderr=None if interactive else subprocess.STDOUT,
                start_new_session=not interactive)
        def finish():
            code=proc.wait()
            elapsed=time.monotonic()-began
            with (self.out/'phase_timing.jsonl').open('a') as timing:
                timing.write(json.dumps(dict(tool=script,index=index,elapsed_s=elapsed,exit_code=code))+'\n')
            if code not in accepted:
                self.failed_tool=(script,log)
                tail=log.read_text(errors='replace')[-3500:]
                raise RuntimeError(f'{script} 退出码 {code}；日志 {log}\n{tail}')
            self.event(f'[完成] {label}（{elapsed:.1f}秒）')
            return code
        try:
            yield finish
        finally:
            if proc.poll() is None:
                if not interactive:
                    try:os.killpg(proc.pid,signal.SIGINT)
                    except ProcessLookupError:pass
                # Wait for the commissioned runner's stop/feedback policy.
                proc.wait()

    def capture(self,name,*,profile=None):
        out=self.out/name
        self.tool(sys.executable,'collect_hand_eye_sample.py','--rgbd-only','--output',out)
        if profile is not None:
            code=self.tool(self.a.vision_python,'analyze_tabletop.py','--observation',out,
                           '--calibration-profile',profile,accepted=(0,2))
            return out,read(out/'analysis/report.json'),code
        return out

    def bench(self,stage,token,log,*args):
        rec_args = ('--stream-record', self.record) if self.record is not None else ()
        self.tool(self.a.sdk_python,'run_bench_home.py','--channel','can0','--stage',stage,
            '--speed-percent',str(self.a.speed_percent),*rec_args,'--execute','--confirm',token,'--output',log,*args)

    def proposal(self,observation,name):
        proposal=self.out/(name+'.json');collision=self.out/(name+'.collision.json')
        self.tool(sys.executable,'plan_full_grasp_offline.py','--observation',observation,'--output',proposal,
                  *(['--carry-only'] if self.carry_only else []))
        self.tool(sys.executable,'run_full_grasp_collision_screening.py','--proposal',proposal,
            '--object-report',observation/'analysis/report.json','--camera-profile',self.camera,'--output',collision)
        checked=read(collision)
        if not checked.get('model_screening_completed') or any(s.get('geometry_check')!='PASS' or s.get('invalid_states')!=0 for s in checked.get('stages',[])):
            raise ValueError('完整抓取路径未通过；不下降、不闭爪：'+str(collision))
        return proposal,collision

    def commission_speed(self):
        # Backend-only test, no sensor qualification claim and NO grasp/enable.
        # The already enabled folded start is required by the existing bench.
        require_execute(self.a)
        self.session=create(ROOT,self.out,confirmation=self.a.confirm,purpose='speed-test')
        initial=self.capture('initial')
        from piper_l_task.side_observation import front_start
        front_start(read(initial/'sample.json')['joints_rad'])
        self.a.side=self.a.side or 'left'  # Metadata only: this test never turns.
        self.record=None;self.side_view(short_only=True);record=self.record
        (self.out/'result.json').write_text(json.dumps(dict(status='SPEED_BACKEND_SHORT_TEST_PASSED',
            speed_percent=self.a.speed_percent,record=str(record),full_grasp_authorized=False))+'\n')
        self.event('短轨迹和保持已实测，本版本速度记录已保存；没有下降夹取或全工作空间认证。')

    def native_joint_test(self,linear=False):
        if self.a.execute:require_execute(self.a)
        if linear and self.a.execute:
            from piper_l_task.sdk_native_linear_short import require_hardware_ready
            require_hardware_ready()
        obs=self.capture('initial')
        from piper_l_task.side_observation import front_start
        front_start(read(obs/'sample.json')['joints_rad'])
        manifest=self.out/'native_short.json'
        self.tool(sys.executable,'prepare_side_observation.py','--observation',obs,'--side','left','--mode','short',
            '--camera-profile',self.camera,'--calibration-profile',self.profile,
            '--speed-percent',self.a.speed_percent,'--output',manifest)
        if linear:
            self.tool(sys.executable,'prepare_sdk_native_linear_short.py','--manifest',manifest,'--sdk-site',self.a.sdk_site)
        else:self.tool(sys.executable,'prepare_sdk_native_short.py','--manifest',manifest)
        self.tool(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
            '--output',manifest.with_suffix('.collision.json'))
        if not self.a.execute:
            self.event('原生短测路径已准备并检查，未发送运动。');return
        self.session=create(ROOT,self.out,confirmation=self.a.confirm,purpose='speed-test')
        self.tool(self.a.sdk_python,'run_bench_home.py','--stage','tabletop-hover','--hover-plan',manifest,
            '--commission-sdk-native-linear-short' if linear else '--commission-sdk-native-short',
            '--speed-percent',self.a.speed_percent,'--execute',
            '--confirm','SUPERVISED_PIPER_L_NATIVE_LINEAR_SHORT_TEST' if linear else 'SUPERVISED_PIPER_L_NATIVE_SHORT_TEST',
            '--output',self.out/'native_execute.jsonl')
        (self.out/'result.json').write_text(json.dumps(dict(status='NATIVE_LINEAR_SHORT_PASSED' if linear else 'NATIVE_JOINT_SHORT_PASSED',
            scope='front vertical5mm out-and-back with L/J handoff' if linear else 'front small out-and-back only',
            cartesian_qualified=False,full_grasp_authorized=False))+'\n')
        self.event('原生直线5mm往返及L/J交接完成；完整抓取尚未验收。' if linear else
                   '原生关节短测完成并返回；MOVE_L、异常停止和完整抓取尚未验收。')

    def check_sensor_geometry(self):
        from piper_l_task.height_calibration import read_profile
        from piper_l_task.sensor_geometry import qualification,require_qualified
        profile=read_profile(self.profile,ROOT);result=qualification(profile,ROOT)
        (self.out/'sensor_geometry_qualification.json').write_text(json.dumps(result,indent=2)+'\n')
        require_qualified(profile,ROOT)

    def _start_task_accelerators(self):
        """Preload isolated domain-51 MoveIt during preflight; persist across tasks by default (P1)."""
        import shutil
        persist = os.environ.get('PIPER_MOVEIT_PERSIST', '1').strip() != '0'
        self._moveit_persist = persist
        if persist:
            moveit_dir=Path('/tmp/piper_moveit51_shared')
            moveit_dir.mkdir(parents=True, exist_ok=True)
        else:
            moveit_dir=Path(f'/tmp/piper_moveit51_{os.getpid()}')
            shutil.rmtree(moveit_dir, ignore_errors=True)
            moveit_dir.mkdir(parents=True, exist_ok=True)
        self._moveit_daemon_dir=moveit_dir
        self.env['PIPER_OFFLINE_MOVEIT_DIR']=str(moveit_dir)
        try:
            self._moveit_warmup=subprocess.Popen(
                [sys.executable, str(ROOT/'piper_l_task/offline_moveit_daemon.py'), 'warmup',
                 'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),
                 'camera_profile:='+str(self.camera)],
                cwd=ROOT, env=self.env, stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
        except Exception:
            self._moveit_warmup=None

    def _start_vision_daemon(self):
        """Start read-only vision preload right before the 19.5s arm turn so CPUs never contend."""
        if self._vision_daemon is not None:
            return
        from piper_l_task.analysis_worker import AnalysisDaemon
        sock_path=Path(f'/tmp/piper_vision_{os.getpid()}.sock')
        try:
            self._vision_daemon=AnalysisDaemon(
                self.a.vision_python, ROOT/'tools/analyze_tabletop.py',
                self.a.object, sock_path, self.out/'vision_daemon.log', env=self.env,
            )
            self.env['PIPER_VISION_WORKER_SOCK']=str(sock_path)
        except Exception:
            self._vision_daemon=None

    def cleanup_daemons(self):
        import shutil
        if self._moveit_warmup is not None and self._moveit_warmup.poll() is None:
            try:self._moveit_warmup.wait(timeout=2.)
            except subprocess.TimeoutExpired:self._moveit_warmup.terminate()
        if self._moveit_daemon_dir is not None:
            if not getattr(self, '_moveit_persist', False):
                try:
                    subprocess.run(
                        [sys.executable, str(ROOT/'piper_l_task/offline_moveit_daemon.py'), 'stop'],
                        cwd=ROOT, env=self.env, timeout=8., check=False,
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                    )
                except Exception:
                    pass
                shutil.rmtree(self._moveit_daemon_dir, ignore_errors=True)
            self._moveit_daemon_dir=None
        if self._vision_daemon is not None:
            try:self._vision_daemon.close()
            except Exception:pass
            self._vision_daemon=None

    def fine(self,name):
        out=self.out/name
        rec_args = ('--stream-record', self.record) if self.record is not None else ()
        self.tool(sys.executable,'run_cube_finetune.py','--output',out,
            '--camera-profile',self.camera,'--vision-python',self.a.vision_python,
            '--sdk-python',self.a.sdk_python,'--sdk-site',self.a.sdk_site,
            '--object',self.a.object,'--speed-percent',str(self.a.speed_percent),*rec_args,'--calibration-profile',self.profile,
            '--execute','--confirm',NO_CONTACT)
        return Path(read(out/'result.json')['observation'])

    def checked_carry(self,design,name,report):
        proposal=self.out/(name+'.json');collision=self.out/(name+'.collision.json')
        self.tool(sys.executable,'run_carry_return_planning.py','--design',design,'--output',proposal)
        self.tool(sys.executable,'run_full_grasp_collision_screening.py','--proposal',proposal,
            '--object-report',report,'--camera-profile',self.camera,'--output',collision)
        c=read(collision)
        expected=2 if self.carry_only else 6
        if len(c.get('stages',[]))!=expected or any(s.get('geometry_check')!='PASS' or s.get('invalid_states')!=0 for s in c['stages']):
            raise ValueError('携物抬升/收回路径未通过，不继续：'+str(collision))
        return proposal,collision

    def precheck_carry(self,proposal,report):
        # Check an escape/return route BEFORE touching the object. This is
        # explicitly hypothetical, not a fabricated measured contact log.
        import numpy as np
        from piper_l_task.model import PiperLModel
        from piper_l_task.carry_return import vertical_path
        p=read(proposal);q=p['stages'][3]['goal_joints_rad'];cube=p['cube']
        model=PiperLModel(flange_from_tcp=read(ROOT/'config/tcp_nominal_stock.json')['flange_from_tcp'])
        width=p['grasp_parameters']['width_m']
        if self.a.object in ('zucchini','bowl'):
            from piper_l_task.object_profiles import profiles
            fixed=profiles()[self.a.object];observed=cube['contact_width_m']
            width=max(fixed['gripper_contact_min_width_m'],observed-min(.002,observed*.25))
        from piper_l_task.fixed_carry import goal
        design=dict(task_mode='carry-held' if self.carry_only else 'carry-return',kind='PIPER_L_CARRY_PREFLIGHT_DESIGN',schema_version=3,units='m_rad',
            start_joints_rad=q,initial_gripper_width_m=width,
            lift_joints_rad=vertical_path(model,q,cube['normal'],.1),lift_distance_m=.1,
            carry_candidates=[goal(ROOT)],
            cube=cube,target_class=self.a.object,cube_width_m=cube.get('contact_width_m',cube['dimensions_m'][0]),opening_m=.0955,
            source_object_report=str(report),camera_profile=str(self.camera),
            source_files_sha256=dict(p['source_files_sha256']),
            state_stamp_s=p['camera_stamp_s'],camera_stamp_s=p['camera_stamp_s'],recorded_replay=False,
            hypothetical_precontact_only=True,hardware_execution_permitted=False,physical_lift_verified=False)
        path=self.out/'carry_preflight_design.json'
        import hashlib
        for name in ('config/fixed_carry.json','piper_l_task/fixed_carry.py'):
            design['source_files_sha256'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
        path.write_text(json.dumps(design,indent=2)+'\n')
        planned,_=self.checked_carry(path,'carry_preflight',report)
        if self.a.return_ready:self.precheck_ready(planned,report)

    def precheck_ready(self,carry,report):
        """Reject an infeasible empty return before touching/moving payload.

        This hypothetical endpoint is never executed. Actual empty return
        still requires fresh state and post-release observation.
        """
        import hashlib,math
        from piper_l_task.return_ready import empty_obstacle
        p=read(carry);body=p['cube'];obj=read(report)
        radius=math.hypot(*body['dimensions_m'][:2])/2+.02
        envelope=empty_obstacle(body['top_base_m'],body['normal'],radius,body['dimensions_m'][2]+.006)
        hashes=dict(p['source_files_sha256'])
        for f in (Path(carry),Path(report),ROOT/'piper_l_task/return_ready.py',ROOT/'tools/plan_return_ready.py'):
            hashes[str(f.resolve().relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
        scene=self.out/'ready_preflight_scene.json';manifest=self.out/'ready_preflight_manifest.json'
        scene.write_text(json.dumps(dict(kind='PIPER_L_NORMAL_RETURN_READY_SCENE',
            start_joints_rad=p['stages'][-1]['goal_joints_rad'],gripper_width_m=p['stages'][-2]['target_width_m'],
            table=obj['table'],cube_top_base_m=envelope['top'],cube_envelope_radius_m=envelope['radius_m'],
            cube_envelope_height_m=envelope['height_m'],camera_stamp_s=p['camera_stamp_s'],
            camera_profile=str(self.camera),source_hashes=hashes,recorded_replay=True,
            hypothetical_precontact_only=True,hardware_execution=False,gripper_operation=False),indent=2)+'\n')
        self.event('预检查放回后的空载返回路径；本步骤不执行运动')
        self.tool(sys.executable,'run_return_ready_planning.py','--scene',scene,'--output',manifest,'--speed-percent',self.a.speed_percent)
        self.tool(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
            '--output',manifest.with_suffix('.collision.json'))

    def side_view(self,*,short_only=False):
        # No target detector is called until the chosen coarse view is held.
        observation=self.capture('side_start')
        def prepare(folder,mode):
            manifest=folder/('short_stream.json' if mode=='short' else 'side_view.json')
            self.tool(sys.executable,'prepare_side_observation.py' if mode=='short' else 'run_side_observation_planning.py','--observation',observation,
                '--side',self.a.side,'--mode',mode,'--camera-profile',self.camera,
                '--calibration-profile',self.profile,'--speed-percent',self.a.speed_percent,'--output',manifest)
            self.tool(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
                '--output',manifest.with_suffix('.collision.json'))
            return manifest
        skip_short = (not short_only and getattr(self.a,'motion_backend','legacy')=='sdk-checked-waypoints')
        if self.record is None and not skip_short:
            short=self.out/'short';short.mkdir();manifest=prepare(short,'short')
            self.tool(self.a.sdk_python,'run_bench_home.py','--stage','tabletop-hover','--hover-plan',manifest,
                '--commission-timed-stream','--speed-percent',self.a.speed_percent,'--execute',
                '--confirm','SUPERVISED_PIPER_L_STREAM_SHORT_TEST','--output',short/'execute.jsonl')
            self.record=short/'commissioning_record.json'
            self.tool(sys.executable,'record_stream_commissioning.py','--test-directory',short,'--output',self.record)
            self.cache_backend(self.record)
            observation=self.capture('side_after_short')
        if short_only:return
        self.event('从正向待机直接进入'+({'left':'左侧','right':'右侧','front':'正前方'}.get(self.a.side, self.a.side))+'俯视粗观察位；到位后首次识别目标')
        manifest=prepare(self.out,'observe')
        self._start_vision_daemon()
        self.bench('tabletop-hover',NO_CONTACT,self.out/'side_view_execute.jsonl','--hover-plan',manifest)

    def cache_backend(self,record):
        from piper_l_task.stream_record import verify_record
        from piper_l_task.desktop_session import digest
        verify_record(record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            qualification_only=True,speed_percent=self.a.speed_percent)
        pointer=dict(record=str(record.relative_to(ROOT)),sha256=digest(record),tested_speed_percent=self.a.speed_percent)
        (ROOT/'config/desktop_backend_qualification.json').write_text(json.dumps(pointer,indent=2)+'\n')

    def cached_backend(self):
        pointer=ROOT/'config/desktop_backend_qualification.json'
        if not pointer.exists():return None
        value=read(pointer);record=(ROOT/value['record']).resolve();record.relative_to(ROOT/'output')
        from piper_l_task.desktop_session import digest
        from piper_l_task.stream_record import verify_for_session
        try:
            if digest(record)!=value['sha256']:raise ValueError('backend record changed')
            verify_for_session(record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),self.session)
            return record
        except (OSError,ValueError):return None  # Fold start can acquire a new qualification; never reuse an invalid one.

    def return_ready(self,task):
        from piper_l_task.return_ready import completed_task
        task=Path(task).resolve();result,_,_=completed_task(task,ROOT)
        if self.session is None and self.a.execute:
            self.session=create(ROOT,self.out,confirmation=self.a.confirm,purpose='return-ready')
        self.record=Path(result['stream_record']).resolve()
        observation=self.capture('return_start')
        scene=self.out/'return_scene.json';manifest=self.out/'return_manifest.json'
        self.event('从任务结束姿态规划返回正向初始待机姿态；不复位、不操作夹爪')
        self.tool(self.a.vision_python,'prepare_return_ready_scene.py','--task',task,
            '--observation',observation,'--output',scene)
        self.tool(sys.executable,'run_return_ready_planning.py','--scene',scene,'--output',manifest,'--speed-percent',self.a.speed_percent)
        self.tool(sys.executable,'run_calibration_collision_check.py','--hover-manifest',manifest,
            '--output',manifest.with_suffix('.collision.json'))
        if not self.a.execute:
            self.event('返回待机路径已检查；只读规划，没有发送运动目标。');return
        self.tool(self.a.sdk_python,'run_bench_home.py','--stage','tabletop-hover','--speed-percent',self.a.speed_percent,
            '--execute','--confirm',NO_CONTACT,'--output',self.out/'return_execute.jsonl',
            '--hover-plan',manifest,'--stream-record',self.record)
        rows=[json.loads(s) for s in (self.out/'return_execute.jsonl').read_text().splitlines()]
        if not any(r.get('phase')=='TABLETOP_NO_CONTACT_HOVER_HELD' for r in rows):
            raise RuntimeError('return-ready endpoint not verified')
        (self.out/'ready_result.json').write_text(json.dumps(dict(status='LEFT_INITIAL_READY_HELD',
            joints_deg=[0,0,0,0,0,0],gripper_operation=False,automatic_reset=False,arm_enabled=True))+'\n')
        self.event('已回到正向初始待机姿态，六轴0°，保持使能。')

    @staticmethod
    def require_carry_held_result(path, *, bowl_mechanical=False):
        """Only a measured hold/retention completion can finish the new task."""
        rows=[json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
        phases=[r.get('phase') for r in rows]
        if phases.count('PICK_LIFT_CARRY_HELD')!=1:
            raise RuntimeError('loaded carry final hold not verified')
        forbidden={'RELEASE_AT_ORIGINAL_SUPPORT_POSE','CARRY_RETURN_PLACED_RELEASED_RETREATED',
                   'FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED','FAILED_NO_AUTOMATIC_RETRY'}
        if forbidden.intersection(phases):
            raise RuntimeError('loaded carry has a forbidden release/fault event')
        if not any(r.get('phase')=='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET' for r in rows):
            raise RuntimeError('loaded carry runner did not complete enabled')
        evidence=next(r.get('data') for r in rows if r.get('phase')=='PICK_LIFT_CARRY_HELD')
        proof_key='bowl_lift_retention_checked' if bowl_mechanical else 'physical_object_follow_verified'
        if not isinstance(evidence,dict) or not all(evidence.get(k) is True for k in
            ('arm_enabled','gripper_remains_closed','mechanical_retention_checked',proof_key,'no_release_sent')):
            raise RuntimeError('loaded carry final retention evidence incomplete')

    def resume_held(self):
        # Explicit one-shot continuation; never reopen or replay descent.
        if self.a.execute:require_execute(self.a)
        from piper_l_task.held_revalidation import source
        src=source(self.a.task,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip())
        if self.a.object!=src['target_class']:raise ValueError('--object must match the original held task')
        self.camera=src['camera'];context=read(src['task']/'task_context.json')
        self.record=Path(context['stream_record']).resolve()
        from piper_l_task.stream_record import verify_record
        verify_record(self.record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                      qualification_only=True,speed_percent=self.a.speed_percent)
        self.check_sensor_geometry()
        if self.a.execute:self.session=create(ROOT,self.out,confirmation=self.a.confirm,purpose='run')
        held=self.capture('held_current');contact=self.out/'held_revalidation.jsonl'
        self.tool(self.a.sdk_python,'capture_held_contact.py','--task',src['task'],'--output',contact)
        visual=self.out/'contact_visual.json'
        self.tool(self.a.vision_python,'check_payload_follow.py','reference','--observation',held,
            '--object-report',src['report'],'--contact-log',contact,'--output',visual)
        design=self.out/'carry_design.json'
        self.tool(sys.executable,'prepare_carry_return_design.py','--state-observation',held,
            '--contact-log',contact,'--object-report',src['report'],'--camera-profile',self.camera,
            '--output',design,*(['--carry-only'] if self.carry_only else []))
        carry,checked=self.checked_carry(design,'carry_return',src['report'])
        if self.a.return_ready and not self.carry_only:self.precheck_ready(carry,src['report'])
        if not self.a.execute:
            self.event('当前夹持已被动核验，抬升/放回路径已检查；没有发送硬件控制。')
            return
        add_carry(self.session,ROOT,contact,visual_reference=visual,**({"carry_only": True} if self.carry_only else {}))
        self.bench('protected-carry-return','SUPERVISED_PIPER_L_HELD_CUBE_CARRY_RETURN',self.out/'carry_execute.jsonl',
            '--grasp-proposal',carry,'--grasp-collision',checked,'--grasp-camera',self.camera,
            '--protected-hold-log',contact,'--payload-vision-reference',visual,
            '--payload-vision-python',self.a.vision_python)
        if self.carry_only:
            self.require_carry_held_result(self.out/'carry_execute.jsonl')
        (self.out/'result.json').write_text(json.dumps(dict(status='PICK_LIFT_CARRY_HELD' if self.carry_only else 'AUTOMATIC_PICK_LIFT_REPLACE_CYCLE_COMPLETED',
            resumed_from_held_task=str(src['task']),transport_pose_executed=True,
            object=self.a.object,speed_percent=self.a.speed_percent,stream_record=str(self.record),
            table_profile=str(self.profile),camera_profile=str(self.camera),physical_success_verified=False,
            automatic_object_follow_verified=True,automatic_reset=False,automatic_retry=False),indent=2)+'\n')
        self.event('已抬升并携物收回，保持夹持和使能。' if self.carry_only else '已完成抬升核验、固定姿态收回、原位放回和退离，保持使能。')
        if self.a.return_ready:self.return_ready(self.out)

    def run_grasp6dof(self, *, from_fold=False):
        """纯板端单帧 6-DoF 一步抓取分支（L1 快车道跳过贴背冗余拍图与固定起手重复 MoveIt，仅在 --grasp-backend grasp6dof 时调用）。"""
        hover_only=bool(getattr(self.a,'hover_only',False))
        speed_profile=str(getattr(self.a,'speed_profile','steady') or 'steady')
        g_dir=self.out/'grasp6dof'
        g_dir.mkdir(parents=True,exist_ok=True)
        obs=None if from_fold else self.capture('grasp6dof_obs')
        self.index+=1
        idx=self.index
        label='贴背快检直达粗观察、6-DoF点云求解与空载悬停核验' if (from_fold and hover_only) else (
            '贴背快检直达粗观察、6-DoF点云求解、MoveIt终审与分段提速抓取收回' if from_fold else (
            '单帧6-DoF点云求解、MoveIt终审与空载悬停核验' if hover_only else '单帧6-DoF点云求解、MoveIt终审与一步抓取收回'))
        self.event(f'[步骤{idx:02d}] {label}',3)
        began=time.monotonic()
        log_path=self.out/(f'{idx:02d}_run_grasp6dof_cycle.log')
        cmd=[
            sys.executable,str(ROOT/'grasp_6dof/run_grasp6dof_cycle.py'),
            '--stage','all',
            *(['--from-fold','--side',str(self.a.side)] if from_fold else ['--observation',str(obs)]),
            '--object',self.a.object,
            '--grasp-mode',str(getattr(self.a,'grasp_mode','legacy_class') or 'legacy_class'),
            '--vision-backend',str(getattr(self.a,'vision_backend','local_trt') or 'local_trt'),
            *(['--vision-url',str(self.a.vision_url)] if getattr(self.a,'vision_url',None) else []),
            *(['--target-prompt',str(self.a.target_prompt)] if getattr(self.a,'target_prompt',None) else []),
            '--out-dir',str(g_dir),
            '--vision-python',str(self.a.vision_python),
            '--sdk-python',str(self.a.sdk_python),
            '--sdk-site',str(self.a.sdk_site),
            '--camera-profile',str(self.camera),
            '--speed-percent',str(self.a.speed_percent),
            '--speed-profile',speed_profile,
            '--execute',
            *(['--hover-only'] if hover_only else []),
        ]
        with log_path.open('x') as f:
            f.write(json.dumps(dict(argv=cmd),ensure_ascii=False)+'\n');f.flush()
            proc=subprocess.Popen(cmd,cwd=ROOT,env=self.env,stdin=None,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                code=proc.wait()
            finally:
                if proc.poll() is None:
                    try:os.killpg(proc.pid,signal.SIGINT)
                    except ProcessLookupError:pass
                    proc.wait()
        elapsed=time.monotonic()-began
        with (self.out/'phase_timing.jsonl').open('a') as timing:
            timing.write(json.dumps(dict(tool='run_grasp6dof_cycle.py',index=idx,elapsed_s=elapsed,exit_code=code))+'\n')
        if code!=0:
            self.failed_tool=('run_grasp6dof_cycle.py',log_path)
            tail=log_path.read_text(errors='replace')[-3500:]
            raise RuntimeError(f'run_grasp6dof_cycle.py 退出码 {code}；日志 {log_path}\n{tail}')
        self.event(f'[完成] {label}（{elapsed:.1f}秒）')
        sub_res=read(g_dir/'grasp6dof_result.json')
        sub_plan=read(g_dir/'grasp6dof_plan.json')
        result=dict(
            status=sub_res.get('status','GRASP_6DOF_HOVER_VERIFIED' if hover_only else 'PICK_LIFT_CARRY_HELD'),
            grasp_backend='grasp6dof',
            grasp_mode=sub_plan.get('grasp_mode'),
            hover_only=hover_only,
            transport_pose_executed=True,
            target_side=self.a.side,
            object=self.a.object,
            speed_percent=self.a.speed_percent,
            held_width_m=sub_res.get('held_width_m'),
            grasp6dof_timing_ms=sub_plan.get('timing_ms'),
            table_profile=str(self.profile),
            camera_profile=str(self.camera),
            physical_success_verified=False,
            automatic_reset=False,
            automatic_retry=False,
        )
        (self.out/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
        self.event('6-DoF 无接触悬停姿态核验完成，已安全收回贴背位。' if hover_only else '6-DoF 单帧一步抓取、抬升并收回贴背完成，保持夹持与使能。',5)

    def run_cube(self):
        require_execute(self.a)
        from piper_l_task.side_observation import choose_side
        source='command_line' if self.a.side is not None else 'operator_prompt'
        self.a.side=choose_side(self.a.side if self.a.side is not None else input('物体在机械臂正向的哪一侧？输入 left/左侧 或 right/右侧：'))
        (self.out/'side_handoff.json').write_text(json.dumps(dict(target_side=self.a.side,source=source,
            frame='piper_l_base',meaning='left/right relative to forward zero',first_view='top_down',
            object_coordinates_provided=False),ensure_ascii=False,indent=2)+'\n')
        self.event('目标方位：'+({'left':'左侧','right':'右侧','front':'正前方'}.get(self.a.side, self.a.side))+'（以正向零位为准）')
        if (getattr(self.a,'grasp_backend','legacy')=='grasp6dof'
                and getattr(self.a,'vision_backend','local_trt')=='dev_yoloe'):
            prompt_lbl=str(getattr(self.a,'target_prompt',None) or self.a.object)
            vision_url=str(getattr(self.a,'vision_url',None) or '')
            selected_model=dict(
                schema_version=1,
                target_class=self.a.object,
                vision_backend='dev_yoloe',
                model_file='dev_yoloe:yoloe-11m-seg',
                inference_image_size=640,
                input_policy='remote_open_vocab_http',
                vision_url=vision_url,
                target_prompt=prompt_lbl,
                grasp_mode=str(getattr(self.a,'grasp_mode','auto_geometry') or 'auto_geometry'),
            )
            self.event('目标：'+self.a.object+'｜模型：dev_yoloe（prompt='+prompt_lbl+'）｜全幅640远程推理')
        else:
            from piper_l_task.d1_perception import load_model_profile
            selected_model=load_model_profile(self.a.object)
            self.event('目标：'+self.a.object+'｜模型：'+Path(selected_model['model_file']).name+f'｜全幅{selected_model["inference_image_size"]}推理')
        (self.out/'selected_model.json').write_text(json.dumps(selected_model,ensure_ascii=False,indent=2)+'\n')
        # Validate sensor geometry before CAN acquisition, jaw preparation or
        # observation motion. Never substitute a fixed table for failed evidence.
        self.check_sensor_geometry()
        self._start_task_accelerators()
        self.session=create(ROOT,self.out,confirmation=self.a.confirm,purpose='run')
        if self.a.start=='fold' and getattr(self.a,'grasp_backend','legacy')=='grasp6dof':
            self.event('启用 grasp6dof L1 快车道：CAN 快检贴背位/空爪 + 签名缓存起手轨直达观察位',0)
            return self.run_grasp6dof(from_fold=True)
        initial=self.capture('preflight')
        sample=read(initial/'sample.json')
        if not .09<=sample['gripper_width_m']<=.105:
            raise ValueError('本入口仅从空载近张开夹爪启动；疑似持物时不自动松爪')
        if self.a.start=='fold':
            from piper_l_task.side_observation import front_start
            front_start(sample['joints_rad'])
        elif self.a.start=='top':
            from piper_l_task.top_observation import verify_live_top_view
            verify_live_top_view(sample,read(initial/'metadata.json'),read(ROOT/'config/hand_eye_20261024.json'))
        if self.a.start!='fold':
            if not self.a.stream_record:raise ValueError('--start top/aligned 必须提供新鲜 --stream-record')
            from piper_l_task.stream_record import verify_for_session
            verify_for_session(self.a.stream_record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),self.session)
        self.event('空载夹爪初始化；机械臂必须已经使能、保持静止',0)
        self.tool(self.a.sdk_python,'run_empty_gripper_test.py','--channel','can0',
            '--prepare-current-pose','--empty-opening-mm','95.5','--execute',
            '--confirm','SUPERVISED_PIPER_L_EMPTY_PREGRASP_OPENING','--output',self.out/'jaw_prepare.jsonl')
        self.record=self.a.stream_record or self.cached_backend()
        if self.record:
            from piper_l_task.stream_record import verify_record
            try:verify_record(self.record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),qualification_only=True,speed_percent=self.a.speed_percent)
            except ValueError:self.record=None
        if self.a.start=='fold':
            self.side_view()
            if getattr(self.a,'grasp_backend','legacy')=='grasp6dof':
                return self.run_grasp6dof()
            top=self.out/'top_observe'
            self.tool(sys.executable,'run_d1_top_observation.py','--output',top,
                '--camera-profile',self.camera,'--sdk-python',self.a.sdk_python,
                '--sdk-site',self.a.sdk_site,'--vision-python',self.a.vision_python,
                '--object',self.a.object,'--speed-percent',str(self.a.speed_percent),'--finetune-calibration-profile',self.profile,
                '--side',self.a.side,
                '--stop-after-coarse','--execute','--confirm',NO_CONTACT,
                *(['--stream-record',self.record] if self.record else []))
            result=read(top/'result.json')
            self.record=Path(result['stream_record']) if result.get('stream_record') not in (None, 'None', '') else None
            self.camera=Path(read(result['no_contact_result'])['camera_profile'])
            if self.record is not None:self.cache_backend(self.record)
        else:
            if not self.record:raise ValueError('--start top/aligned 需要未过期的 --stream-record；不能从历史日志伪造新验收')
            from piper_l_task.stream_record import verify_for_session
            verify_for_session(self.record,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),self.session)
            if self.a.start=='top':
                coarse=self.out/'no_contact'
                self.tool(sys.executable,'resume_cube_no_contact.py','--sdk-python',self.a.sdk_python,
                    '--sdk-site',self.a.sdk_site,'--vision-python',self.a.vision_python,
                    '--object',self.a.object,'--speed-percent',str(self.a.speed_percent),'--camera-profile',self.camera,'--stream-record',self.record,'--from-live-top-view',
                    '--finetune-calibration-profile',self.profile,
                    '--stop-after-coarse','--output',coarse,'--execute','--confirm',NO_CONTACT)
                self.camera=Path(read(coarse/'result.json')['camera_profile'])
        (self.out/'task_context.json').write_text(json.dumps(dict(target_side=self.a.side,stream_record=str(self.record),camera_profile=str(self.camera),table_profile=str(self.profile)))+'\n')
        self.event('当前RGB-D支撑面定位和D1视觉微调',2)
        obs=self.fine('finetune')
        proposal,collision=self.proposal(obs,'contact_proposal')
        if not self.carry_only:
            self.precheck_carry(proposal,obs/'analysis/report.json')  # Old placement precheck only; new loaded plan uses fresh measured grip
        hold=self.out/'normal_readiness.jsonl'
        self.tool(self.a.sdk_python,'capture_grasp_ready.py','--output',hold)
        add_first_contact(self.session,ROOT,hold,normal=True)
        contact=self.out/'contact_execute.jsonl'
        self.event('连续下降到侧面夹持位，然后低力闭爪；尚不携物',3)
        self.bench('protected-first-grasp','SUPERVISED_PROTECTED_PIPER_L_FIRST_GRASP_NO_LIFT',contact,
            '--grasp-proposal',proposal,'--grasp-collision',collision,'--grasp-camera',self.camera,
            '--protected-hold-log',hold)
        held=self.capture('held')
        bowl_mechanical=self.carry_only and (self.a.object=='bowl' or getattr(self.a,'motion_backend','legacy')=='sdk-checked-waypoints')
        visual=self.out/'contact_visual.json'
        design=self.out/'carry_design.json'
        args=(self.a.vision_python,'check_payload_follow.py','reference','--observation',held,
              '--object-report',obs/'analysis/report.json','--contact-log',contact,'--output',visual)
        carry_options={"carry_only": True} if self.carry_only else {}
        with ExitStack() as stack:
            finish_reference=None
            if bowl_mechanical:
                self.event('使用夹爪反馈核验携物保持（跳过视觉随动）')
            elif getattr(self.a,'motion_backend','legacy')=='sdk-checked-waypoints':
                finish_reference=stack.enter_context(self.running_tool(*args))
            else:
                self.tool(*args)
                add_carry(self.session,ROOT,contact,visual_reference=visual,**carry_options)
            self.tool(sys.executable,'prepare_carry_return_design.py','--state-observation',held,
                '--contact-log',contact,'--object-report',obs/'analysis/report.json',
                '--camera-profile',self.camera,'--output',design,*(['--carry-only'] if self.carry_only else []))
            carry,checked=self.checked_carry(design,'carry_return',obs/'analysis/report.json')
            if finish_reference is not None:
                finish_reference()
                add_carry(self.session,ROOT,contact,visual_reference=visual,**carry_options)
        if bowl_mechanical:
            add_carry(self.session,ROOT,contact,bowl_mechanical_retention=True,**carry_options)
        self.event('抬升 → 核验夹爪保持 → 收回并保持夹持' if bowl_mechanical else
                   '抬升 → 核验物体随动 → 收回并保持夹持' if self.carry_only else
                   '抬升 → 核验物体随动 → 固定收回姿态保持 → 返回原位放回 → 松爪退离',4)
        visual_args=() if bowl_mechanical else ('--payload-vision-reference',visual,'--payload-vision-python',self.a.vision_python)
        self.bench('protected-carry-return','SUPERVISED_PIPER_L_HELD_CUBE_CARRY_RETURN',self.out/'carry_execute.jsonl',
            '--grasp-proposal',carry,'--grasp-collision',checked,'--grasp-camera',self.camera,
            '--protected-hold-log',contact,*visual_args)
        if self.carry_only:
            self.require_carry_held_result(self.out/'carry_execute.jsonl',bowl_mechanical=bowl_mechanical)
        result=dict(status='PICK_LIFT_CARRY_HELD' if self.carry_only else 'AUTOMATIC_PICK_LIFT_REPLACE_CYCLE_COMPLETED',transport_pose_executed=True,target_side=self.a.side,
            object=self.a.object,speed_percent=self.a.speed_percent,stream_record=str(self.record),table_profile=str(self.profile),
            camera_profile=str(self.camera),physical_success_verified=False,automatic_object_follow_verified=not bowl_mechanical,
            bowl_lift_retention_checked=bowl_mechanical,
            automatic_reset=False,automatic_retry=False)
        (self.out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        self.event('已抓取、抬升、携物收回；保持夹持与使能，不放回。' if self.carry_only else '自动抓取、固定姿态携物收回和原位放回完成，保持使能。',5)
        if getattr(self.a,'return_ready',False):self.return_ready(self.out)


def parser():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('command',choices=('status','camera','monitor','recover','park','inspect','run','resume-held','result','return-ready','commission-speed','native-plan','native-joint-test','native-linear-test'))
    p.add_argument('--return-ready',action='store_true',help='旧完整放回流程后的空载返回')
    p.add_argument('--carry-only',action='store_true',help='三类物体统一：抓取->抬升->携物收回并保持，不松爪、不放回')
    p.add_argument('--motion-backend',choices=('legacy','sdk-checked-waypoints'),default='legacy',
                   help='experimental SDK waypoint mode; not a physical qualification')
    p.add_argument('--grasp-backend',choices=('legacy','grasp6dof'),default='legacy',
                   help='grasp planner backend (default legacy 17-step; grasp6dof uses on-board single-shot 6-DoF)')
    p.add_argument('--grasp-mode',choices=('legacy_class','auto_geometry'),default='legacy_class')
    p.add_argument('--vision-backend',choices=('local_trt','dev_yoloe'),default='local_trt')
    p.add_argument('--vision-url',type=str,default=None)
    p.add_argument('--target-prompt',type=str,default=None)
    p.add_argument('--speed-profile',choices=('steady','fast','safe'),default='steady',
                   help='grasp6dof speed profile (steady: 14%%/8%%/10%%; fast: 25%%/12%%/15%%; safe: 10%%/5%%/5%%)')
    p.add_argument('--hover-only',action='store_true',
                   help='grasp6dof only: verify 8cm pregrasp hover and retreat without contact')
    p.add_argument('--side',choices=('left','right','front'),help='目标在机械臂正向的左/右侧；run未指定时在终端询问')
    p.add_argument('--supported-restore',action='store_true',help='recover only: separately attended lost-force restoration with support prompts')
    p.add_argument('--object',type=str,default='yellow_cube')
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=5,help='正常5%%候选档，首次自动要求该版本的短轨迹实测；调试用1%%')
    p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='')
    p.add_argument('--start',choices=('fold','top','aligned'),default='fold')
    p.add_argument('--stream-record',type=Path)
    p.add_argument('--resume-from',type=Path,help='接续已修复的预接触检查错误；重新采集和规划，不重放旧运动')
    p.add_argument('--rim-thickness-mm',type=float)
    p.add_argument('--task',type=Path)
    p.add_argument('--outcome',choices=('success','slip','miss','contact','aborted'))
    p.add_argument('--sdk-python',type=Path,required=True)
    p.add_argument('--sdk-site',type=Path,required=True)
    p.add_argument('--vision-python',type=Path,required=True)
    p.add_argument('--camera-profile',type=Path,default=ROOT/'config/desktop_camera.json')
    p.add_argument('--table-profile',type=Path,default=ROOT/'config/grasp_sensor_calibration.json',
        help='sensor-only calibration; support plane comes from current RGB-D, not this file')
    p.add_argument('--base-table-profile',type=Path,default=ROOT/'config/height_calibration_20261104_table.json')
    return p


def main(argv=None):
    p=parser();a=p.parse_args(argv)
    if a.grasp_backend=='legacy' and a.object not in CLASSES:
        p.error(f"argument --object: invalid choice: {a.object!r} (choose from {', '.join(CLASSES)})")
    if a.command=='native-plan' and a.task is None:p.error('native-plan requires --task DIRECTORY; offline only')
    if a.resume_from:
        if a.command!='run' or a.object!='yellow_cube':p.error('--resume-from仅用于黄方块run')
        if a.stream_record or a.start!='fold':p.error('--resume-from不与--start/--stream-record混用')
        try:
            a.stream_record,a.camera_profile=resume_height_context(a.resume_from,ROOT,time.time(),
                Path('/proc/sys/kernel/random/boot_id').read_text().strip(),normal=True)
            a.start='aligned'
        except (OSError,ValueError,KeyError) as e:p.error('未接续，未发送控制：'+str(e))
    # Reject unsupported execution BEFORE opening CAN/USB or changing a jaw.
    if a.execute and a.command not in ('run','resume-held','recover','park','return-ready','commission-speed','native-joint-test','native-linear-test'):p.error('--execute only applies to motion entries')
    if a.return_ready and a.command not in ('run','resume-held'):p.error('--return-ready only applies to run/resume-held')
    if a.carry_only and a.command not in ('run','resume-held'):p.error('--carry-only only applies to run/resume-held')
    if a.carry_only and a.return_ready:p.error('--carry-only forbids --return-ready')
    if a.command=='resume-held' and a.task is None:
        p.error('resume-held requires --task DIRECTORY and matching --object')
    if a.supported_restore and a.command!='recover':p.error('--supported-restore only applies to recover')
    if a.command in ('run','recover','park','commission-speed') or (a.command in ('return-ready','resume-held') and a.execute):
        try:require_execute(a)
        except ValueError as e:p.error(str(e))
    if a.command=='result':
        if not a.task or not a.outcome:p.error('result requires --task DIRECTORY --outcome')
        task=a.task.resolve();task.relative_to(ROOT/'output')
        if not (task/'result.json').exists():p.error('completed controller result required; failed attempts cannot be marked completed')
        with (task/'operator_result.json').open('x') as f:
            json.dump(dict(outcome=a.outcome,operator_reported=True,wall_s=time.time()),f)
        print('已记录现场结果；原始日志未修改。');return 0
    lock=open('/tmp/piper_l_desktop_task.lock','a')
    if a.command not in ('camera','monitor'):
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:p.error('已有桌面任务运行；不要重复启动')
    c=Console(a);code=0
    try:
        if a.command=='status':
            c.tool(a.sdk_python,'read_hardware_status.py','--channel','can0','--profile','v189',
                   '--seconds','3','--gripper','--driver-states',interactive=True)
        elif a.command=='camera':
            print('腕相机页面：http://127.0.0.1:8766',flush=True)
            c.tool(a.vision_python,'run_calibration_viewer.py','--serial','233622079350',
                   '--mode','tabletop')
        elif a.command=='monitor':
            print('任务/深度页面：http://127.0.0.1:8768',flush=True)
            c.tool(a.vision_python,'run_grasp_monitor.py','--profile',a.table_profile,'--sdk-site',a.sdk_site,
                   *(['--task-root',a.task.resolve()] if a.task else []),interactive=True)
        elif a.command=='native-plan':
            c.tool(sys.executable,'prepare_sdk_native_task.py','--task',a.task.resolve(),
                '--sdk-site',a.sdk_site.resolve(),'--output',c.out/'native_candidates.json')
            c.event('原生候选准备完成：仅离线，不读取硬件、不执行运动；不是原生运动实机资格。')
        elif a.command=='recover':
            c.session=create(ROOT,c.out,confirmation=a.confirm,purpose='recover')
            if a.supported_restore:
                c.tool(a.sdk_python,'recover_home.py',
                       '--camera-profile',c.camera,'--execute',
                       '--supported-restore',interactive=True)
                c.event('六轴已恢复正向零位，检查空载夹爪张开路径。')
                c.tool(a.sdk_python,'run_empty_gripper_test.py','--channel','can0',
                       '--prepare-current-pose','--empty-opening-mm','95.5',
                       '--recovery-opening',c.camera,'--output',c.out/'recovery_jaw.jsonl',
                       '--execute','--confirm','SUPERVISED_PIPER_L_EMPTY_PREGRASP_OPENING')
            else:
                c.tool(a.sdk_python,'universal_recover_zero.py',
                       '--camera-profile',c.camera,'--output',c.out/'universal_recover',
                       '--execute','--confirm','SUPERVISED_PIPER_L_ZERO_HOLD')
            c.event('六轴已恢复贴背低惯量平衡准备位（[0°, 61.0°, -6.0°, 0°, -50.0°, 0°]）；空载夹爪已张开到准备开度，保持使能。')
        elif a.command=='park':
            c.session=create(ROOT,c.out,confirmation=a.confirm,purpose='recover')
            c.tool(a.sdk_python,'park_for_poweroff.py',
                   '--channel','can0','--speed-percent','8','--output',c.out/'poweroff_park',
                   '--execute','--confirm','SUPERVISED_PIPER_L_POWEROFF_PARK')
            c.event('六轴已轻柔靠稳至断电收纳位（[0.0°, 1.0°, -1.0°, 0.0°, 27.0°, 0.0°]），保持使能；现在可以直接安全关闭机械臂电源。')
        elif a.command=='commission-speed':c.commission_speed()
        elif a.command=='native-joint-test':c.native_joint_test()
        elif a.command=='native-linear-test':c.native_joint_test(linear=True)
        elif a.command=='resume-held':c.resume_held()
        elif a.command=='return-ready':
            task=a.task or Path(read(ROOT/'output/desktop_latest.json')['directory'])
            c.return_ready(task)
        elif a.command=='inspect':
            obs=c.capture('observation')
            c.tool(a.vision_python,'inspect_desktop_object.py','--object',a.object,'--observation',obs,
                *(['--rim-thickness-mm',a.rim_thickness_mm] if a.rim_thickness_mm is not None else []),interactive=True)
        else:c.run_cube()
    except (Exception,KeyboardInterrupt) as e:
        code=2
        failure=dict(reason=str(e) or '用户中断',automatic_retry=False,automatic_reset=False)
        write_json_atomic(c.out/'failure.json',failure)
        from piper_l_task.terminal_status import explain_failure,format_failure
        script,log=getattr(c,'failed_tool',('',None))
        summary=explain_failure(c.out,e,script,log)
        write_json_atomic(c.out/'failure_summary.json',summary)
        c.event(format_failure(summary),blocked=True)
    finally:
        c.cleanup_daemons()
        if c.session:
            (c.out/'session_finished.json').write_text(json.dumps(dict(exit_code=code,wall_s=time.time()))+'\n')
        print('日志：'+str(c.out),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
