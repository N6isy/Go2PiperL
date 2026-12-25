#!/usr/bin/env python3
"""Read-only preflight for a prospective one-degree J1 nudge. NO motion API.

Do not let the SDK's silent joint-limit clamping turn a one-axis test into an
unannounced multi-axis move. This tool does not switch modes or enable motors.
"""
import argparse
import math
import time


def make_target(current, limits):
    if len(current) != 6 or not all(math.isfinite(v) for v in current):
        raise ValueError('invalid six-joint feedback')
    target=list(current)
    target[0]+=math.radians(1.)
    clamped=[min(max(v,limits[f'joint{i+1}'][0]),limits[f'joint{i+1}'][1])
             for i,v in enumerate(target)]
    changes=[{'joint':i+1,'measured_deg':math.degrees(current[i]),
              'requested_deg':math.degrees(target[i]),'sdk_clamped_deg':math.degrees(clamped[i])}
             for i in range(6) if abs(target[i]-clamped[i])>1e-8]
    return target,changes


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--channel',required=True)
    a=p.parse_args()
    from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, resolve_firmware_profile
    profile=resolve_firmware_profile(ArmModel.PIPER_L,'S-V1.9-1')
    config=create_agx_arm_config(robot=ArmModel.PIPER_L,firmeware_version=profile,
                                channel=a.channel,interface='socketcan')
    arm=AgxArmFactory.create_arm(config)
    try:
        arm.connect()
        deadline=time.monotonic()+4.
        seen=set(); samples=[]
        while time.monotonic()<deadline:
            ja=arm.get_joint_angles(); st=arm.get_arm_status()
            if ja is not None and st is not None and ja.timestamp not in seen:
                if not -.1 <= time.time()-ja.timestamp <= .5:
                    raise RuntimeError('stale angle feedback')
                seen.add(ja.timestamp); samples.append(list(ja.msg))
                if len(samples)>=5:break
            time.sleep(.05)
        if len(samples)<5:raise RuntimeError('insufficient distinct feedback')
        if any(max(q[i] for q in samples)-min(q[i] for q in samples)>math.radians(.2) for i in range(6)):
            raise RuntimeError('arm is not stationary')
        current=samples[-1]
        firmware=arm.get_firmware(timeout=2.)
        print('FIRMWARE_REPLY',repr(firmware),flush=True)
        print('PROFILE',profile,'FIRMWARE',firmware,flush=True)
        print('JOINT_DEG',[round(math.degrees(v),3) for v in current],flush=True)
        print('ENABLE_STATUS',arm.get_joints_enable_status_list(),flush=True)
        print('ARM_STATUS',st.msg,flush=True)
        _,changes=make_target(current,config['joint_limits'])
        if changes:
            print('PREFLIGHT BLOCKED: SDK would change requested joint targets:',changes,flush=True)
            print('NO mode switch, enable, zeroing or motion command sent.',flush=True)
            return 2
        if not firmware or firmware.get('software_version')!='S-V1.9-1':
            raise RuntimeError('firmware changed/unknown; no control permitted')
        print('TARGET LIMIT CHECK PASS ONLY; no motion command sent.',flush=True)
        return 0
    finally:
        arm.disconnect()


if __name__=='__main__':
    raise SystemExit(main())
