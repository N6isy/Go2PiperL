#!/usr/bin/env python3
"""Supervised PiPER-L J1 +1 degree and back. Default: preflight only.

Requires an already enabled, stationary arm and clear workspace. Uses the
installed, reviewed pyAgxArm 1.0.0 mode-message API because its public
set_motion_mode chooses MOVE_J but does not expose STANDBY -> CAN control.
Never enables/disables motors, zeroes, clears faults or operates the gripper.
"""
import argparse
import math
import signal
import time


def target_for(current, limits):
    if len(current)!=6 or not all(math.isfinite(v) for v in current):
        raise ValueError('invalid six-joint feedback')
    q=list(current); q[0]+=math.radians(1.)
    for candidate in (current,q):
        for i,v in enumerate(candidate):
            low,high=limits[f'joint{i+1}']
            if not low<=v<=high:
                raise ValueError(f'joint{i+1} outside SDK bounds; refusing silent clamping')
    return q


def envelope(q, anchor):
    if len(q)!=6 or not all(math.isfinite(v) for v in q):
        raise RuntimeError('invalid feedback')
    if not -math.radians(.3)<=q[0]-anchor[0]<=math.radians(1.5):
        raise RuntimeError('J1 left short-test envelope')
    if any(abs(q[i]-anchor[i])>math.radians(.5) for i in range(1,6)):
        raise RuntimeError('another joint moved more than 0.5deg: measured_deg='+
                           str([round(math.degrees(v),3) for v in q])+
                           ' anchor_deg='+str([round(math.degrees(v),3) for v in anchor]))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--channel',required=True)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--confirm',default='')
    a=p.parse_args()
    if a.execute:
        p.error('Live execution suspended: legacy mode-handoff test failed; '
                'offline lifecycle validation must precede new commissioning')
    if a.execute and a.confirm!='SUPERVISED_PIPER_L_ONE_DEGREE':p.error('explicit confirmation required')
    from importlib.metadata import version
    if version('pyAgxArm')!='1.0.0':raise RuntimeError('SDK changed; re-review low-level mode API')
    from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, resolve_firmware_profile
    cfg=create_agx_arm_config(robot=ArmModel.PIPER_L,
        firmeware_version=resolve_firmware_profile(ArmModel.PIPER_L,'S-V1.9-1'),
        interface='socketcan',channel=a.channel)
    arm=AgxArmFactory.create_arm(cfg)
    control_sent=False
    def feedback(require_can=False):
        ja=arm.get_joint_angles(); st=arm.get_arm_status()
        if ja is None or st is None:raise RuntimeError('feedback missing')
        if any(not -.1<=time.time()-m.timestamp<=.25 for m in (ja,st)):
            raise RuntimeError('feedback stale')
        if arm.has_comm_error():raise RuntimeError('CAN SDK error')
        s=st.msg
        if int(s.arm_status)!=0:raise RuntimeError('arm fault: '+str(s))
        if any(getattr(s.err_status,f'joint_{i}_angle_limit') or
               getattr(s.err_status,f'communication_status_joint_{i}') for i in range(1,7)):
            raise RuntimeError('joint limit/communication flag')
        if require_can and int(s.ctrl_mode)!=1:raise RuntimeError('CAN control lost')
        if not all(arm.get_joints_enable_status_list()):
            raise RuntimeError('all six joints must already be enabled; no auto-enable')
        return list(ja.msg),ja.timestamp,int(s.ctrl_mode)
    def await_mode(mode,anchor):
        end=time.monotonic()+2.
        while time.monotonic()<end:
            q,_,actual=feedback(); envelope(q,anchor)
            if max(abs(x-y) for x,y in zip(q,anchor))>math.radians(.3):
                raise RuntimeError('arm shifted during mode handoff')
            if actual==mode:return
            time.sleep(.02)
        raise RuntimeError('mode handoff not confirmed')
    def wait_at(target,anchor,seconds=4.):
        deadline=time.monotonic()+seconds; stable=None; last_stamp=None; count=0
        while time.monotonic()<deadline:
            q,stamp,_=feedback(True); envelope(q,anchor)
            if stamp!=last_stamp:
                count+=1; last_stamp=stamp
                error=max(abs(x-y) for x,y in zip(q,target))
                if count%10==0:print('MEASURED_DEG',[round(math.degrees(x),3) for x in q],flush=True)
                if error<=math.radians(.2):
                    if stable is None:stable=time.monotonic()
                    if time.monotonic()-stable>=.3:return q
                else:stable=None
            time.sleep(.02)
        raise RuntimeError('endpoint not reached; no automatic retry/return')
    try:
        arm.connect(); time.sleep(.4)
        samples=[]; stamps=set(); end=time.monotonic()+2.
        while time.monotonic()<end:
            q,stamp,mode=feedback()
            if stamp not in stamps:stamps.add(stamp);samples.append(q)
            if len(samples)>=6:break
            time.sleep(.05)
        if len(samples)<6 or any(max(q[i] for q in samples)-min(q[i] for q in samples)>math.radians(.2) for i in range(6)):
            raise RuntimeError('insufficient stationary distinct feedback')
        fw=arm.get_firmware(timeout=2.)
        if not fw or fw.get('software_version')!='S-V1.9-1':raise RuntimeError('firmware not confirmed')
        start,_,mode=feedback()
        if mode not in (0,1,2):raise RuntimeError('unsupported current control mode')
        target=target_for(start,cfg['joint_limits'])
        print('START_DEG',[round(math.degrees(x),3) for x in start],flush=True)
        print('TARGET_DEG',[round(math.degrees(x),3) for x in target],flush=True)
        print('PREFLIGHT PASS: J1 +1deg, speed=1%, others unchanged; no gripper',flush=True)
        if not a.execute:print('PREFLIGHT ONLY; NO CONTROL SENT',flush=True);return 0
        signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
        arm.set_auto_set_motion_mode_enabled(False)  # Local SDK flag only.
        control_sent=True  # Even a failed send can have reached the device.
        arm._msg_mode=arm._MSG_ModeCtrl(ctrl_mode=0,move_mode=1,move_spd_rate_ctrl=1)
        arm._set_mode();await_mode(0,start)
        # Stage the CURRENT target in standby before requesting CAN control;
        # prevents replay of a prior target at the mode handoff.
        arm.move_j(list(start))
        arm._msg_mode.ctrl_mode=1;arm._set_mode();await_mode(1,start)
        wait_at(start,start,seconds=2.)
        arm.move_j(target)
        out=wait_at(target,start)
        print('OUTBOUND VERIFIED',[round(math.degrees(x),3) for x in out],flush=True)
        hold=time.monotonic()+1.
        while time.monotonic()<hold:
            q,_,_=feedback(True);envelope(q,start);time.sleep(.02)
        arm.move_j(list(start))
        result=wait_at(start,start)
        print('SHORT TEST COMPLETE: returned within 0.2deg; CAN hold retained at 1%; no disable/gripper',flush=True)
        print('FINAL_DEG',[round(math.degrees(x),3) for x in result],flush=True)
        return 0
    except BaseException:
        if control_sent:
            try:
                arm.electronic_emergency_stop()
                print('FAULT: ELECTRONIC STOP REQUESTED; no reset, retry, auto-return or motor disable',flush=True)
            except Exception as stop_error:print('CRITICAL: stop request failed: '+str(stop_error),flush=True)
        raise
    finally:
        arm.disconnect()


if __name__=='__main__':
    raise SystemExit(main())
