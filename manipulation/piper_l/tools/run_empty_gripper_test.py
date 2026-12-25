#!/usr/bin/env python3
"""Empty gripper 90mm -> 95mm, preserving existing arm zero hold.

Default read-only. No arm motion/enable/reset/stop, no gripper calibration or
range setting. SDK force is a requested parameter, not measured force acceptance.
"""
import argparse
from collections import deque
import fcntl
import json
import math
from pathlib import Path
import subprocess
import sys
import threading
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.feedback import FeedbackStore,SOURCE_IDS,GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.hold_evidence import HoldEvidence
from piper_l_task.gripper_bench import make_plan,check_status,supported_cube_plan,cube_contact_candidate
from piper_l_task.watchdog import DeadlineWatchdog
from piper_l_task.cube_gripper import CubeGripper
from monitor_feedback import receive_loop


def screen_zero_opening(anchor,width,target,camera,output):
    if max(map(abs,anchor.joints))>math.radians(.25):
        raise ValueError('verified positive zero required before recovery jaw opening')
    if not math.isfinite(width) or not 0<=width<=.105:
        raise ValueError('valid measured gripper width required')
    opening=[max(0.,min(width,target)-.001),min(.105,max(width,target)+.001)]
    snapshot=output.with_suffix('.sweep.json')
    result=output.with_suffix('.collision.json')
    snapshot.write_text(json.dumps(dict(q_deg=list(map(math.degrees,anchor.joints)),
        gripper_width_m=width,opening_range_m=opening,camera_profile=str(camera.resolve())))+'\n')
    subprocess.run([sys.executable,str(Path(__file__).with_name('run_calibration_collision_check.py')),
        '--restart-snapshot',str(snapshot),'--output',str(result)],check=True)
    proof=json.loads(result.read_text())
    if (proof.get('valid') is not True or proof.get('purpose')!='ZERO_GRIPPER_SWEEP'
            or proof.get('opening_range_m')!=opening):
        raise RuntimeError('gripper sweep collision proof unavailable')
    return opening


def prepare_recovery_watchdog(screen,recheck,*,clock=time.monotonic):
    """Offline planning is followed by fresh feedback, then control arming."""
    opening=screen()
    recheck()
    return opening,DeadlineWatchdog(started=clock(),heartbeat_timeout=.5,call_timeout=.5)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--channel',required=True,choices=('can0',))
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--supported-cube',action='store_true',
                   help='nominal 60mm cube supported, hands clear; arm stays at zero')
    p.add_argument('--prepare-current-pose',action='store_true',
                   help='enable empty jaws at measured width, preserving the current arm pose')
    p.add_argument('--empty-opening-mm',type=float,
                   help='explicit empty near-open preparation90..100mm; arm remains at its current pose')
    p.add_argument('--recovery-opening',type=Path,metavar='CAMERA_PROFILE',
                   help='review the complete empty-jaw opening sweep at positive zero')
    p.add_argument('--confirm',default='')
    a=p.parse_args()
    if a.prepare_current_pose and a.supported_cube:p.error('preparation and cube contact are separate operations')
    if a.empty_opening_mm is not None and (not a.prepare_current_pose or not 90<=a.empty_opening_mm<=100):
        p.error('empty-opening requires current-pose preparation and a90..100mm target')
    if a.recovery_opening is not None and (a.empty_opening_mm!=95.5 or not a.recovery_opening.is_file()):
        p.error('recovery opening requires registered scene and 95.5mm stock target')
    token=('SUPERVISED_PIPER_L_EMPTY_PREGRASP_OPENING' if a.empty_opening_mm is not None else
           'SUPERVISED_PIPER_L_GRIPPER_HOLD' if a.prepare_current_pose else 'SUPERVISED_PIPER_L_SUPPORTED_CUBE' if a.supported_cube
           else 'SUPERVISED_PIPER_L_EMPTY_GRIPPER')
    if a.execute and a.confirm!=token:
        p.error('supervised empty-gripper authorization required')
    from importlib.metadata import version
    if version('pyAgxArm')!='1.0.0': raise RuntimeError('review changed SDK')
    import can
    from pyAgxArm import create_agx_arm_config,AgxArmFactory,ArmModel
    lock=open('/tmp/piper_l_bench_home_can0.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    stopped=threading.Event()
    records,record_lock=deque(maxlen=20000),threading.Lock()
    arm=bus=gripper=reader=watcher=None
    moved=False
    with a.output.open('x',encoding='utf-8') as log:
        def emit(phase,data):
            log.write(json.dumps(dict(phase=phase,monotonic=time.monotonic(),data=data))+'\n')
            with record_lock:
                batch=list(records)
                records.clear()
            for row in batch: log.write(json.dumps(row)+'\n')
            log.flush()
            print(phase,json.dumps(data),flush=True)
        try:
            bus,store=open_feedback_capture(can.Bus,interface='socketcan',channel=a.channel,receive_own_messages=False,
                        can_filters=[dict(can_id=i,can_mask=0x7FF,extended=False)
                                     for i in SOURCE_IDS+(GRIPPER_ID,0x159)])
            wall,mono=store.wall_anchor,store.started
            reader=threading.Thread(target=receive_loop,args=(bus,store,stopped,records,record_lock),daemon=True)
            reader.start()
            cfg=create_agx_arm_config(robot=ArmModel.PIPER_L,firmeware_version='v189',
                                      interface='socketcan',channel=a.channel,local_loopback=True)
            arm=AgxArmFactory.create_arm(cfg)
            gripper=arm.init_effector('agx_gripper')
            arm.connect()
            time.sleep(.5)
            fw=arm.get_firmware(timeout=2.)
            if not fw or fw.get('software_version')!='S-V1.9-1': raise RuntimeError('firmware changed')
            param=gripper.get_gripper_teaching_pendant_param(timeout=2.)
            if param is None: raise RuntimeError('gripper range query missing')
            anchor=store.snapshot()
            hold_goal=(0.,)*6 if a.recovery_opening else anchor.joints
            hold=HoldEvidence(anchor,goal=hold_goal,adaptive_velocity=True) if a.prepare_current_pose else HoldEvidence(anchor)
            watchdog=None if a.recovery_opening else DeadlineWatchdog(
                started=time.monotonic(),heartbeat_timeout=.5,call_timeout=.5)
            def read():
                from piper_l_task.velocity_monitor import DISAGREEMENT_TIMEOUT_S,MOTOR_PERIOD_S
                deadline=time.monotonic()+DISAGREEMENT_TIMEOUT_S+2*MOTOR_PERIOD_S
                while True:
                    if watchdog is not None:
                        watchdog.heartbeat()
                        if watchdog.fault:raise RuntimeError(watchdog.fault)
                    if arm.has_comm_error(): raise RuntimeError('SDK communication fault')
                    s=store.snapshot()
                    if a.recovery_opening and s.teach_status!=0:
                        raise RuntimeError('teach mode active during recovery opening')
                    speed_ready=hold.check(s,time.monotonic())
                    if not a.prepare_current_pose or speed_ready:break
                    if time.monotonic()>=deadline:raise RuntimeError('arm velocity pending before jaw preparation')
                    time.sleep(.01)
                samples,health=store.view()
                if health['fault'] or health['stale'] or health['missing']:
                    raise RuntimeError(str(health))
                sample=samples[GRIPPER_ID]
                mode,width,force,flags=sample.values
                if not a.prepare_current_pose:check_status(mode,width,flags)
                return sample
            if a.prepare_current_pose:
                first=read()
                if abs(param.msg.max_range_config-.1)>1e-6:raise ValueError('stock100mm range required')
                emit('CURRENT_POSE_GRIPPER_PREPARE',dict(width_m=first.values[1],flags=first.values[3],arm_unchanged=True))
                if not a.execute:
                    emit('READONLY_NO_CONTROL_SENT',{});return 0
                checked_range=None
                if a.recovery_opening:
                    checked_range,watchdog=prepare_recovery_watchdog(
                        lambda:screen_zero_opening(anchor,first.values[1],a.empty_opening_mm/1000.,
                                                    a.recovery_opening,a.output), read)
                def watch_prepare():
                    while not stopped.wait(.02):
                        if watchdog.poll():store.fail(watchdog.fault)
                        h=store.view()[1]
                        if h['stale'] or h['missing']:store.fail('feedback source lost')
                watcher=threading.Thread(target=watch_prepare,daemon=True);watcher.start()
                class GuardedEffector:
                    def move_gripper_m(self,**kw):
                        nonlocal moved
                        watchdog.begin('move_gripper_m')
                        try:
                            moved=True
                            gripper.move_gripper_m(**kw)
                        finally:watchdog.end()
                        if a.recovery_opening:emit('RECOVERY_GRIPPER_TARGET_SENT',kw)
                control=CubeGripper(GuardedEffector(),read,lambda:None,
                    clock=time.monotonic,sleep=time.sleep,emit=emit)
                proof=(control.prepare_open_empty(a.empty_opening_mm/1000.,checked_opening_range=checked_range)
                       if a.empty_opening_mm is not None else control.enable_hold())
                emit('EMPTY_PREGRASP_OPENING_READY_ARM_UNCHANGED' if a.empty_opening_mm is not None
                     else 'GRIPPER_ENABLED_AT_CURRENT_WIDTH_ARM_UNCHANGED',proof)
                return 0
            first=read()
            planner=supported_cube_plan if a.supported_cube else make_plan
            plan=planner(first.values[0],first.values[1],first.values[3],param.msg.max_range_config)
            emit('PLAN',dict(width_m=first.values[1],device_limit_m=param.msg.max_range_config,targets=plan))
            if not a.execute:
                emit('READONLY_NO_CONTROL_SENT',{})
                return 0
            def watch():
                while not stopped.wait(.02):
                    fault=watchdog.poll()
                    if fault: store.fail(fault)
                    h=store.view()[1]
                    if h['stale'] or h['missing']: store.fail('feedback source lost')
            watcher=threading.Thread(target=watch,daemon=True)
            watcher.start()
            for index,(target,force) in enumerate(plan):
                read()
                at=time.monotonic()
                moved=True
                watchdog.begin('move_gripper_m')
                try: gripper.move_gripper_m(value=target,force=force)
                finally: watchdog.end()
                emit('GRIPPER_TARGET',dict(width_m=target,sdk_force_parameter=force))
                deadline=at+5.
                stable=None
                contact_width=None
                prior_stamp=-1.
                while time.monotonic()<deadline:
                    sample=read()
                    if sample.timestamp>max(at,prior_stamp):
                        prior_stamp=sample.timestamp
                        contact=a.supported_cube and index==0
                        reached=(cube_contact_candidate(sample.values[1]) if contact
                                 else abs(sample.values[1]-target)<=.001)
                        if contact and contact_width is not None and abs(sample.values[1]-contact_width)>.0005:
                            stable=None
                        if reached:
                            if stable is None: contact_width=sample.values[1]
                            stable=time.monotonic() if stable is None else stable
                            if time.monotonic()-stable>=(.5 if contact else .3):
                                emit('CONTACT_CANDIDATE' if contact else 'GRIPPER_REACHED',dict(width_m=sample.values[1],flags=sample.values[3],reported_force=sample.values[2]))
                                break
                        else: stable=None
                    time.sleep(.02)
                else: raise TimeoutError('gripper endpoint not reached; no retry')
                if a.supported_cube and index==0:
                    until=time.monotonic()+3.
                    while time.monotonic()<until:
                        sample=read()
                        if not cube_contact_candidate(sample.values[1]) or abs(sample.values[1]-contact_width)>.001:
                            raise RuntimeError('supported cube width unstable; grasp not verified')
                        time.sleep(.02)
                    emit('SUPPORTED_CONTACT_HELD_3S',dict(width_m=sample.values[1],reported_force=sample.values[2],lifted=False))
            until=time.monotonic()+2.
            while time.monotonic()<until:
                read()
                time.sleep(.02)
            emit('SUPPORTED_CUBE_CYCLE_COMPLETE_NEEDS_VISUAL_CONFIRMATION' if a.supported_cube else 'EMPTY_GRIPPER_TEST_COMPLETE_ARM_HOLD_UNCHANGED',dict(final_width_m=read().values[1],lifted=False))
            return 0
        except BaseException as exc:
            if moved and gripper is not None:
                try:
                    gripper.disable_gripper()
                    emit('GRIPPER_ONLY_DISABLE_REQUESTED',{})
                except Exception as stop_error: emit('GRIPPER_STOP_UNCONFIRMED',repr(stop_error))
            emit('FAILED_ARM_HOLD_NOT_CHANGED',repr(exc))
            return 2
        finally:
            stopped.set()
            for thread in (reader,watcher):
                if thread is not None: thread.join(.2)
            if arm is not None: arm.disconnect()
            if bus is not None and (reader is None or not reader.is_alive()): bus.shutdown()
            with record_lock:
                for row in records: log.write(json.dumps(row)+'\n')
            lock.close()


if __name__=='__main__': raise SystemExit(main())
