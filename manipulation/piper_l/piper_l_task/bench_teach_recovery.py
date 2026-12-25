"""S-V1.9-1 ended-teach recovery near J1=90 observation, no reset/enable.

For the official >=1.8.5 seamless-switch firmware only. The transport verifies
actual firmware. Active recording/replay, disabled axes and broad poses refuse.
"""
import math
from .bench_home import healthy
from .bench_j1_turn import BenchJ1Turn
from .lifecycle import bounded


def observe_recovery_start(q):
    limits=((89.7,90.3),(-1,1),(-1,1),(-1,1),(-4,4),(-1,1))
    if len(q)!=6 or any(not math.isfinite(v) or not lo<=math.degrees(v)<=hi for v,(lo,hi) in zip(q,limits)):
        raise ValueError('ended-teach recovery limited to the existing J1=90 observation neighborhood')


class BenchTeachRecovery(BenchJ1Turn):
    def check_health(self,s):
        healthy(s,allow_ended_teach=self.phase in ('ended_teach_preflight','ended_teach_standby'))

    def recover_observe(self):
        if self.speed_percent!=1: raise ValueError('ended-teach recovery requires 1%')
        self.phase='ended_teach_preflight'
        def ready(s):
            observe_recovery_start(s.joints)
            if (s.ctrl_mode,s.teach_status)!=(2,2):
                raise ValueError('only ended teaching state2/2 accepted; do not toggle buttons automatically')
            return True
        s=self.wait(ready,timeout=3.)
        self.phase='ended_teach_standby'
        at=self.clock(); self.call('set_standby')
        s=self.wait(lambda x:x.ctrl_mode==0,timeout=2.,after=at,
                    anchor=s.joints+s.motors,dwell=.1)
        # Valid target for all six axes; canonical small integers avoid the
        # observed nonzero near-zero reporting ambiguity. Preserve J1=90.
        target=bounded((math.pi/2,0.,0.,0.,math.radians(round(math.degrees(s.joints[4]))),0.))
        origin,motors=s.joints,s.motors
        self.phase='ended_teach_switch_and_small_correction'
        at=self.clock()
        self.call('set_speed_percent',1)
        self.call('set_motion_mode','j')
        # No wait while CAN still holds an old target: submit the reviewed
        # nearby target in the same short configuration sequence.
        self.call('move_j',list(target))

        def endpoint(x,goal,start,start_m):
            observe_recovery_start(x.joints)
            for q,o,t,m,m0 in zip(x.joints,start,goal,x.motors,start_m):
                margin=math.radians(.5)
                if not min(o,t)-margin<=q<=max(o,t)+margin:
                    raise RuntimeError('ended-teach controller path exceeded')
                if not min(0,t-o)-margin<=m-m0<=max(0,t-o)+margin:
                    raise RuntimeError('ended-teach motor path exceeded')
            return ((x.ctrl_mode,x.motion_mode)==(1,1)
                and max(abs(q-t) for q,t in zip(x.joints,goal))<=math.radians(.25)
                and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,start_m,goal,start))<=math.radians(.35))
        s=self.wait(lambda x:endpoint(x,target,origin,motors),timeout=5.,after=at)
        planned=list(target)
        while abs(planned[4])>1e-9:
            planned[4]-=math.copysign(min(abs(planned[4]),math.radians(1)),planned[4])
            target=bounded(planned)
            origin,motors=s.joints,s.motors
            self.phase='ended_teach_restore_wrist'
            at=self.clock(); self.call('move_j',list(target))
            s=self.wait(lambda x:endpoint(x,target,origin,motors),timeout=5.,after=at)
        self.phase='ended_teach_observe_hold'
        anchor=s.joints+s.motors
        until=self.clock()+5.
        while self.clock()<until:
            s=self.read(self.phase); healthy(s)
            if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.25)
                or max(abs(a-b) for a,b in zip(s.joints,target))>math.radians(.25)
                or max(abs(v) for v in s.velocities)>math.radians(25)):
                raise RuntimeError('ended-teach observation hold not verified')
            self.emit(self.phase,s); self.sleep(.02)
        self.emit('TEACH_MODE_RECOVERED_AND_OBSERVE_HELD',s)
        return s
