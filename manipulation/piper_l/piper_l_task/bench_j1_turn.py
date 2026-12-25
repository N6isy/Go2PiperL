"""Bounded tabletop J1 left quarter-turn from verified zero, using injected I/O.

No reset/enable, gripper or arbitrary trajectory API. Does not certify collision
clearance; the operator must clear the physical sweep before authorizing motion.
"""
import math
from .bench_home import BenchHome, healthy
from .lifecycle import bounded, vector
from .bench_failure import ReportedSpeedLimitExceeded


class BenchJ1Turn(BenchHome):
    def check_health(self,s):
        healthy(s)

    def wait(self, predicate, *, timeout, after=-math.inf, anchor=None,dwell=.3):
        deadline = self.clock()+timeout
        since = reference = last_times = None
        while self.clock() < deadline:
            s = self.read(self.phase)
            self.check_health(s)
            vector(s.joints); vector(s.motors); vector(s.velocities)
            if not all(s.enabled):
                raise RuntimeError('J1 turn requires all axes already enabled')
            speed_ready=self.check_speed(s)
            self.emit(self.phase,s)
            if anchor is not None and max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.5):
                raise RuntimeError('pose changed while configuring J1 turn')
            if not speed_ready or any(t<=after for t in s.source_times):
                since = reference = None
            elif last_times is None or all(a>b for a,b in zip(s.source_times,last_times)):
                last_times = s.source_times
                if predicate(s):
                    pose = s.joints+s.motors
                    if reference is None or max(abs(a-b) for a,b in zip(pose,reference))>math.radians(.2):
                        reference,since = pose,self.clock()
                    elif self.clock()-since>=dwell:
                        return s
                else:
                    since = reference = None
            self.sleep(.02)
        raise TimeoutError(self.phase+' timeout; no retry')

    def turn_left(self):
        if self.speed_percent != 1:
            raise ValueError('J1 tabletop turn restricted to 1%')
        self.phase = 'j1_preflight'
        def at_zero(s):
            if max(abs(v) for v in s.joints)>math.radians(.15):
                raise ValueError('J1 turn starts only from verified six-axis zero')
            return (s.ctrl_mode,s.motion_mode)==(1,1)
        s = self.wait(at_zero,timeout=3.)
        initial_q,initial_m = s.joints,s.motors
        self.phase = 'j1_configure'
        at = self.clock()
        self.call('set_speed_percent',1)
        self.call('set_motion_mode','j')
        s = self.wait(lambda x:(x.ctrl_mode,x.motion_mode)==(1,1),
            timeout=3.,after=at,anchor=s.joints+s.motors)
        for degree in range(1,91):
            target = bounded((math.radians(degree),0.,0.,0.,0.,0.))
            origin,motors = s.joints,s.motors
            self.phase = 'j1_left_'+str(degree)
            at = self.clock()
            self.call('move_j',list(target))
            def arrived(x):
                if (x.ctrl_mode,x.motion_mode)!=(1,1):
                    raise RuntimeError('CAN/J lost during J1 turn')
                for q,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    margin = math.radians(.5)
                    if not min(o,t)-margin<=q<=max(o,t)+margin:
                        raise RuntimeError('J1 controller path envelope exceeded')
                    if not min(0,t-o)-margin<=m-m0<=max(0,t-o)+margin:
                        raise RuntimeError('J1 motor path envelope exceeded')
                if max(abs(q-q0) for q,q0 in zip(x.joints[1:],initial_q[1:]))>math.radians(.35):
                    raise RuntimeError('another axis moved during J1 turn')
                if max(abs(m-m0) for m,m0 in zip(x.motors[1:],initial_m[1:]))>math.radians(.35):
                    raise RuntimeError('another motor moved during J1 turn')
                return (max(abs(q-t) for q,t in zip(x.joints,target))<=math.radians(.25)
                    and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,motors,target,origin))<=math.radians(.35))
            s = self.wait(arrived,timeout=8.,after=at)
            self.emit('J1_STEP_VERIFIED',s)
        self.phase = 'j1_hold'
        anchor = s.joints+s.motors
        until = self.clock()+5.
        while self.clock()<until:
            s = self.read(self.phase)
            healthy(s)
            if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.35)
                or max(abs(q-t) for q,t in zip(s.joints,target))>math.radians(.35)
                or max(abs(v) for v in s.velocities)>math.radians(25)):
                raise RuntimeError('J1 final hold not verified')
            self.emit(self.phase,s)
            self.sleep(.02)
        self.emit('J1_LEFT_90_AND_HOLD_VERIFIED',s)
        return s
