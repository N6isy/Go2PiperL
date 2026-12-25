"""Fixed left-table observation: J1=90 and J5 0<->15 degrees, 1% only."""
import math
from .bench_j1_turn import BenchJ1Turn
from .bench_home import healthy
from .lifecycle import bounded


def observe_start(q):
    if (len(q)!=6 or any(not math.isfinite(v) for v in q)
        or abs(math.degrees(q[0])-90)>.15
        or max(abs(math.degrees(q[i])) for i in (1,2,3,5))>.15
        or min(abs(math.degrees(q[4])-v) for v in (0,15))>.25):
        raise ValueError('table observation starts only at reviewed J1=90/J5=0 or15 pose')


def observe_path(q,degree=15):
    observe_start(q)
    if degree not in (0,15):raise ValueError('fixed observation endpoints0/15 only')
    current=round(math.degrees(q[4]));direction=1 if degree>current else -1
    path=[]
    for step in range(current+direction,degree+direction,direction):
        goal=list(q);goal[4]=math.radians(step);path.append(bounded(goal))
    return path


class BenchTabletopObserve(BenchJ1Turn):
    def observe(self,degree=15,*,continuous=False):
        if self.speed_percent!=1:raise ValueError('1% observation speed required')
        self.phase='table_observe_preflight'
        def ready(s):
            observe_start(s.joints)
            return (s.ctrl_mode,s.motion_mode)==(1,1)
        s=self.wait(ready,timeout=3.)
        fixed_q,fixed_m=s.joints,s.motors
        path=observe_path(s.joints,degree)
        self.phase='table_observe_configure';at=self.clock()
        self.call('set_speed_percent',1);self.call('set_motion_mode','j')
        s=self.wait(lambda x:(x.ctrl_mode,x.motion_mode)==(1,1),timeout=3.,after=at,anchor=s.joints+s.motors)
        if continuous and path:
            from .near_zero_feedback import NearZeroReference
            from .trajectory_stream import follow
            self.reference=NearZeroReference(s)
            # Fixed one-axis observation geometry; preserve all checked points.
            # No live object is required until the new view has been acquired.
            s=follow(self,s.joints,path,s,target_then_mode=True,readiness=lambda:True)
            path=[]
        for i,target in enumerate(path):
            self.phase=f'table_observe_step_{i+1}'
            origin,motors=s.joints,s.motors
            at=self.clock();self.call('move_j',list(target))
            def arrived(x):
                if (x.ctrl_mode,x.motion_mode)!=(1,1):raise RuntimeError('CAN/J lost during observation')
                for a,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    margin=math.radians(.5)
                    if not min(o,t)-margin<=a<=max(o,t)+margin:raise RuntimeError('observation controller path exceeded')
                    if not min(0,t-o)-margin<=m-m0<=max(0,t-o)+margin:raise RuntimeError('observation motor path exceeded')
                for j in (0,1,2,3,5):
                    if abs(x.joints[j]-fixed_q[j])>math.radians(.35) or abs(x.motors[j]-fixed_m[j])>math.radians(.35):
                        raise RuntimeError('non-J5 observation axis moved')
                return (max(abs(a-b) for a,b in zip(x.joints,target))<=math.radians(.25)
                    and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,motors,target,origin))<=math.radians(.35))
            budget=5.+abs(math.degrees(target[4]-origin[4])) if continuous else 8.
            s=self.wait(arrived,timeout=budget,after=at)
        self.phase='table_observe_hold';anchor=s.joints+s.motors;end=self.clock()+3.
        while self.clock()<end:
            s=self.read(self.phase);healthy(s)
            if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.25)
                or max(abs(v) for v in s.velocities)>math.radians(25)):
                raise RuntimeError('observation hold failed')
            self.emit(self.phase,s);self.sleep(.02)
        self.emit('TABLETOP_OBSERVATION_POSE_HELD',s)
        return s
