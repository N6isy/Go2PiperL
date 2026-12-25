"""Explicit software fault injection with live, stationary hold verification.

Never modifies feedback storage or raw CAN logs; does not induce motor speed.
This checks branch/transport behaviour, not real overspeed deceleration.
"""
from dataclasses import replace
import math
from .bench_home import healthy
from .bench_failure import ReportedSpeedLimitExceeded,protected_speed_position_hold

def run(policy,reported_speed_rad_s):
    if not math.isfinite(reported_speed_rad_s) or not math.radians(25)<abs(reported_speed_rad_s)<=math.radians(40):
        raise ValueError('bounded recorded overspeed sample required')
    if policy.speed_percent!=1:raise ValueError('commissioning speed must be1%')
    history=[];at=policy.clock()
    while policy.clock()-at<.22:
        s=policy.read('speed_injection_raw_preflight');healthy(s)
        if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):raise ValueError('healthy enabled CAN/J required')
        if max(abs(v) for v in s.velocities)>math.radians(25):raise ValueError('real overspeed present; injection forbidden')
        if history and max(abs(a-b) for a,b in zip(s.joints+s.motors,history[0].joints+history[0].motors))>math.radians(.05):
            raise ValueError('physical position not stationary; injection forbidden')
        history.append(s);policy.emit('speed_injection_raw_preflight',s);policy.sleep(.02)
    last=history[-1]
    synthetic=replace(last,velocities=last.velocities[:4]+(reported_speed_rad_s,)+last.velocities[5:])
    injected=history[:-1]+[synthetic]
    policy.emit('SOFTWARE_ONLY_J5_SPEED_FAULT_INJECTED',dict(
        actual_velocities=last.velocities,injected_velocities=synthetic.velocities,
        hardware_overspeed_induced=False,raw_feedback_modified=False))
    policy.wrote=True
    if not protected_speed_position_hold(ReportedSpeedLimitExceeded('explicit software injection'),
        injected,policy.read,policy.port,clock=policy.clock,sleep=policy.sleep,emit=policy.emit):
        raise RuntimeError('injected speed-fault hold was not verified')
    anchor=policy.read('speed_injection_post_hold');until=policy.clock()+5.
    while policy.clock()<until:
        s=policy.read('speed_injection_post_hold');healthy(s)
        if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
            or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor.joints+anchor.motors))>math.radians(.15)
            or max(abs(v) for v in s.velocities)>math.radians(25)):
            raise RuntimeError('post-injection position hold failed')
        policy.emit('speed_injection_post_hold',s);policy.sleep(.02)
    policy.emit('J5_INJECTED_SPEED_FAULT_HOLD_VERIFIED_NOT_REAL_OVERSPEED_CERTIFIED',s)
