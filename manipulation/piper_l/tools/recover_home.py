#!/usr/bin/env python3
"""One supervised command: inspect -> supported preparation -> continuous zero.

Uses the caller's SDK Python. Default only reads. Recognized first-target
feedback discrepancy permits one immediate synchronization and fresh replan.
Does not set calibration zero or operate the gripper. Physical support/clearance
cannot be inferred from CAN. Default execution accepts normal quiet folded
power-on with one desktop initialization, or existing healthy hold without
reset. Unknown faults and a second failure never enter an automatic retry.
"""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
from datetime import datetime
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.restart_signature import first_target_resync_candidate


def require_existing_hold(state):
    """Reject lost holding state before any control, never auto-reset/re-enable."""
    enabled=state.get('enabled',())
    if (not isinstance(enabled,(list,tuple)) or len(enabled)!=6 or any(v is not True for v in enabled)
        or (state.get('ctrl_mode'),state.get('arm_status'),state.get('motion_mode'),state.get('teach_status'))!=(1,0,1,0)
        or state.get('driver_fault') is not False or state.get('joint_fault') is not False
        or len(state.get('velocities',[]))!=6
        or any(not math.isfinite(v) for v in state['velocities'])):
        count=sum(v is True for v in enabled) if isinstance(enabled,(list,tuple)) else 0
        raise RuntimeError(f"自动返回未发送控制：实际使能{count}/6轴，ctrl_mode={state.get('ctrl_mode')}，arm_status={state.get('arm_status')}，motion_mode={state.get('motion_mode')}，teach_status={state.get('teach_status')}。需要六轴已使能且CAN/J正常保持；失能/电子停止不可无支撑自动复位重试。")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--supported-restore',action='store_true',help='separate attended lost-force preparation, with support prompts; never blind retries')
    p.add_argument('--motion-session',type=Path)
    p.add_argument('--observation-fold',action='store_true')
    p.add_argument('--camera-profile',type=Path,
                   help='registered camera/mount geometry; observation fold defaults to config/desktop_camera.json')
    a=p.parse_args()
    recovery_stage='restart-observe' if a.observation_fold else 'restart-zero'
    root=Path(__file__).resolve().parents[1]
    camera=a.camera_profile or (root/'config/desktop_camera.json' if a.observation_fold else None)
    if camera is not None:
        # Check before reset/enable, rather than discovering a missing model
        # only after the arm has recovered holding force.
        camera=camera.resolve()
        try:
            geometry=json.loads(camera.read_text())
            if not geometry.get('boxes') or not geometry.get('meshes'):
                raise ValueError('camera housing and registered mount geometry required')
            for mesh in geometry['meshes']:
                if not Path(mesh['mesh_file']).is_file():
                    raise ValueError('registered camera mount mesh missing: '+mesh['mesh_file'])
        except (OSError,ValueError,KeyError) as exc:
            p.error('恢复用相机/支架模型无效，尚未复位或使能：'+str(exc))
    output=root/'output'/('recover_home_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    output.mkdir(parents=True)
    runner=root/'tools'/'run_bench_home.py'
    attempt=0
    resync_evidence=None
    def path(name,execute=False):
        return output/(name+('_execute' if execute else '_read')+f'_{attempt}.jsonl')
    def stage(name,execute=False,plan=None):
        cmd=[sys.executable,str(runner),'--channel','can0','--stage',name,
             '--speed-percent','1','--output',str(path(name,execute))]
        if execute: cmd+=['--execute','--confirm','SUPERVISED_PIPER_L_ZERO_HOLD']
        if name=='restart-prepare' and resync_evidence is not None:
            cmd+=['--restart-resync-evidence',str(resync_evidence)]
        elif not a.supported_restore:
            cmd+=['--allow-normal-boot'] if name=='restart-prepare' and normal_start else ['--require-existing-hold']
        if execute and name in ('restart-zero','restart-observe'):cmd+=['--continuous-segments']
        if a.motion_session:cmd+=['--motion-session',str(a.motion_session.resolve())]
        if plan is not None:cmd+=['--restart-plan',str(plan)]
        return subprocess.run(cmd,check=True)
    def plan_motion(rows, prefix='plan_start'):
        current=next(r['data'] for r in rows if r.get('phase')=='INITIAL_FRESH_STATE')
        width=next(r['data']['width_m'] for r in rows if r.get('phase')=='RESTART_GRIPPER_GEOMETRY')
        snapshot=output/f'{prefix}_{attempt}.json'
        data=dict(q_deg=[math.degrees(v) for v in current['joints']],gripper_width_m=width)
        if camera is not None:data['camera_profile']=str(camera)
        snapshot.write_text(json.dumps(data)+'\n')
        plan=output/f'{prefix}_collision_{attempt}.json'
        subprocess.run([sys.executable,str(root/'tools'/'run_calibration_collision_check.py'),
            '--restart-observe-snapshot' if a.observation_fold else '--restart-snapshot',str(snapshot),'--continuous-segments','--output',str(plan)],check=True)
        checked=json.loads(plan.read_text())
        if checked.get('valid') is not True:raise RuntimeError('回零路径碰撞检查未通过；不使能、不运动')
        return plan
    def checked_motion():
        stage(recovery_stage)
        rows=[json.loads(s) for s in path(recovery_stage).read_text().splitlines()]
        plan=plan_motion(rows)
        if a.supported_restore:
            print('准备段完成。现在移开手及临时支撑物；下一段按整段关节路径连续回零，不逐度停顿。')
            if input('整臂路径清空，输入“手已移开”：').strip()!='手已移开':
                raise RuntimeError('motion clearance not confirmed; no zero target sent')
        else:
            print('已使能健康返回：路径检查通过，按命令行现场确认自动执行；不复位、不重新使能、不操作夹爪。')
        stage(recovery_stage,True,plan=plan)
    normal_start=not a.supported_restore
    try:
        stage('restart-prepare')
        if not a.execute:
            print('只读检查结束。执行入口：同一命令追加 --execute。')
            return 0
        if not sys.stdin.isatty():
            raise RuntimeError('execute requires an attended interactive terminal')
        if a.supported_restore:
            print('底座必须牢固、夹爪空载，整臂回零扫掠及线缆清空；复位可能失能。')
            if input('从下方可靠支撑下垂臂段，现场看护且停止手段可用，输入“已支撑”：').strip()!='已支撑':
                raise RuntimeError('supported preparation not confirmed')
        else:
            rows=[json.loads(s) for s in path('restart-prepare').read_text().splitlines()]
            state=next(r['data'] for r in rows if r.get('phase')=='INITIAL_FRESH_STATE')
            if state['arm_status']==1:
                from piper_l_task.automatic_recovery import stopped_recovery
                width=next(r['data']['width_m']for r in rows if r.get('phase')=='RESTART_GRIPPER_GEOMETRY')
                stopped_recovery(state,width)
                plan_motion(rows,'before_enable')
                print('电子停止：已验证收拢起姿、静止反馈及路径；自动执行SDK复位、使能和回零，不要求文字确认。',flush=True)
            elif not any(state['enabled']):
                from piper_l_task.automatic_recovery import normal_boot
                width=next(r['data']['width_m'] for r in rows if r.get('phase')=='RESTART_GRIPPER_GEOMETRY')
                normal_boot(state,width)
                plan_motion(rows,'before_enable')
                print('正常上电失能：起始路径已检查，沿用桌面初始化、使能后连续回零；仅识别到首次反馈跳变时自动同步一次，不操作夹爪。')
            else:
                require_existing_hold(state)
                normal_start=False
        stage('restart-prepare',True)
        try:
            checked_motion()
        except subprocess.CalledProcessError:
            # A healthy, already-enabled arm must never escalate a
            # motion fault into a reset/resynchronization attempt.
            # Preserve the existing one-time resync for supported
            # restore and normal/stopped boot initialization only.
            if not (a.supported_restore or normal_start):
                raise
            evidence=path(recovery_stage,True)
            if not evidence.exists() or not first_target_resync_candidate(
                [json.loads(s) for s in evidence.read_text().splitlines()]):raise
            print('匹配已记录的首次目标反馈跳变：自动执行本次唯一同步恢复；复位可能撤去保持力。不需要文字确认。',flush=True)
            resync_evidence=evidence.resolve()
            attempt=1
            # Re-read and screen the actual stopped pose before any reset;
            # the runner independently verifies the trace and fresh feedback.
            stage('restart-prepare')
            rows=[json.loads(s)for s in path('restart-prepare').read_text().splitlines()]
            plan_motion(rows,'before_resync')
            if a.supported_restore:
                print('同步恢复可能再次复位并撤去保持力；必须重新确认机械臂受到可靠支撑。',flush=True)
                if input('从下方可靠支撑下垂臂段，输入“已支撑”：').strip()!='已支撑':
                    raise RuntimeError('resync support not confirmed; no reset sent')
            stage('restart-prepare',True)
            checked_motion()  # Outside the first try: a second failure exits.
        rows=[json.loads(s) for s in path(recovery_stage,True).read_text().splitlines()]
        if not any(x.get('phase')==('OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED' if a.observation_fold else 'HOME_AND_TELEMETRY_HOLD_VERIFIED') for x in rows):
            raise RuntimeError('stage ended without complete zero-and-hold evidence')
        print(('回到J1=90°的收拢观察基准' if a.observation_fold else '回到原标定零位')+'并保持10秒；保持使能，不操作夹爪。')
        return 0
    except (subprocess.CalledProcessError,RuntimeError,ValueError,EOFError,KeyboardInterrupt) as exc:
        print('恢复未完成，不自动重试：'+str(exc),file=sys.stderr)
        return 2
    finally:
        print('本次日志：'+str(output))


if __name__=='__main__':
    raise SystemExit(main())
