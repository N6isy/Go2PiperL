"""Position hold evidence with bounded persistence for small velocity reports.

Does not send commands or prove holding force. A single low-speed packet with
unchanged controller/motor positions must not trigger a damped emergency stop.
Large speed, pose drift, unhealthy mode/enable still fail immediately.
"""
import math


class HoldEvidence:
    def __init__(self, anchor,goal=(0.,)*6,*,adaptive_velocity=False):
        if len(goal)!=6 or not all(math.isfinite(v) for v in goal):
            raise ValueError('six finite hold goal angles required')
        self.goal=tuple(goal)
        self.anchor = anchor.joints+anchor.motors
        self.reported_motion_since = [None]*6
        self.reported_motion_direction = [0]*6
        self.last = -math.inf
        from .velocity_monitor import VelocityMonitor
        self.velocity_monitor=VelocityMonitor() if adaptive_velocity else None

    def check(self, s, now):
        speed_ready=True
        if not math.isfinite(now) or now < self.last:
            raise RuntimeError('hold monotonic clock regressed')
        self.last = now
        if (s.arm_status != 0 or s.driver_fault or s.joint_fault or
            s.teach_status not in (0,2) or not all(s.enabled) or
            (s.ctrl_mode,s.motion_mode)!=(1,1)):
            raise RuntimeError('hold controller/mode/enable protection')
        if (max(abs(v-g) for v,g in zip(s.joints,self.goal))>math.radians(.25) or
            max(abs(a-b) for a,b in zip(s.joints+s.motors,self.anchor))>math.radians(.25)):
            raise RuntimeError('hold position drift')
        if self.velocity_monitor is not None:
            result=self.velocity_monitor.observe(s,now,reference_rate_deg_s=0.)
            speed_ready=result['verdict']=='ok'
            if result['verdict']=='stop':
                from .bench_failure import ReportedSpeedLimitExceeded
                raise ReportedSpeedLimitExceeded('adaptive hold velocity: '+result['reason'])
        for i,v in enumerate(s.velocities):
            if not math.isfinite(v) or (self.velocity_monitor is None and abs(v)>math.radians(25)):
                raise RuntimeError('hold speed exceeded unchanged bench envelope')
            if abs(v)>math.radians(.5):
                direction=1 if v>0 else -1
                # Differentiate sign-reversing reports in one encoder bin
                # (0.001rad ~=0.057deg) from sustained directional motion.
                # Both position sources must independently remain below0.05deg.
                stationary=(abs(s.joints[i]-self.anchor[i])<=math.radians(.05)
                            and abs(s.motors[i]-self.anchor[6+i])<=math.radians(.05))
                if self.reported_motion_since[i] is None:
                    self.reported_motion_since[i] = now
                elif direction!=self.reported_motion_direction[i] and stationary:
                    self.reported_motion_since[i] = now
                elif now-self.reported_motion_since[i]>.2:
                    raise RuntimeError('persistent hold velocity report; holding not verified')
                self.reported_motion_direction[i]=direction
            else:
                self.reported_motion_since[i] = None
                self.reported_motion_direction[i]=0
        return speed_ready
