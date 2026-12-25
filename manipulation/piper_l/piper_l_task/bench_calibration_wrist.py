"""Restricted calibration wrist motion; feedback, owner and watchdog by caller."""
import math
from .bench_home import healthy
from .bench_j1_turn import BenchJ1Turn
from .calibration_sweep import calibration_start,wrist_path,POSES


class CalibrationObservationUnavailable(RuntimeError):
    """No next command; prior waypoint is already stationary and remains held."""


class BenchCalibrationWrist(BenchJ1Turn):
    def move_to(self,j4,j5):
        return self._move_to(j4,j5)

    def return_from_occlusion(self):
        # Only retrace the observed <=3deg negative-J5 visibility loss.
        return self._move_to(0,0,occlusion_return=True)

    def _move_to(self,j4,j5,occlusion_return=False):
        if self.speed_percent!=1 or (j4,j5) not in {(p[0],p[1]) for p in POSES}:
            raise ValueError('only fixed checked calibration poses at 1%')
        self.phase='calibration_preflight'
        def ready(s):
            calibration_start(s.joints)
            if occlusion_return:
                if abs(math.degrees(s.joints[3]))>.15 or not -3.5<=math.degrees(s.joints[4])<=0:
                    raise ValueError('visibility return restricted to J4=0 and J5 between -3.5 and0 degrees')
            elif not any(max(abs(math.degrees(s.joints[i])-d) for i,d in ((3,a),(4,b)))<=.25
                       for a,b,_ in POSES):
                raise ValueError('start is not an established calibration waypoint')
            return (s.ctrl_mode,s.motion_mode)==(1,1)
        s=self.wait(ready,timeout=3.)
        if not occlusion_return and not self.port.calibration_view_ready():
            raise CalibrationObservationUnavailable('fresh full checkerboard not visible; holding last waypoint')
        fixed_q,fixed_m=s.joints,s.motors
        self.phase='calibration_configure'
        at=self.clock()
        self.call('set_speed_percent',1); self.call('set_motion_mode','j')
        s=self.wait(lambda x:(x.ctrl_mode,x.motion_mode)==(1,1),timeout=3.,after=at,
                    anchor=s.joints+s.motors)
        goals=wrist_path(s.joints,j4,j5)
        for index,target in enumerate(goals):
            origin,motors=s.joints,s.motors
            if not occlusion_return and not self.port.calibration_view_ready():
                raise CalibrationObservationUnavailable('checkerboard lost; no next target, last waypoint remains held')
            self.phase=f'calibration_wrist_step_{index+1}'
            at=self.clock(); self.call('move_j',list(target))
            def arrived(x):
                if (x.ctrl_mode,x.motion_mode)!=(1,1): raise RuntimeError('CAN/J lost')
                for a,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    margin=math.radians(.5)
                    if not min(o,t)-margin<=a<=max(o,t)+margin:
                        raise RuntimeError('calibration controller path exceeded')
                    if not min(0,t-o)-margin<=m-m0<=max(0,t-o)+margin:
                        raise RuntimeError('calibration motor path exceeded')
                for i in (0,1,2,5):
                    if abs(x.joints[i]-fixed_q[i])>math.radians(.35) or abs(x.motors[i]-fixed_m[i])>math.radians(.35):
                        raise RuntimeError('non-wrist axis moved')
                return (max(abs(a-t) for a,t in zip(x.joints,target))<=math.radians(.25)
                    and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,motors,target,origin))<=math.radians(.35))
            s=self.wait(arrived,timeout=8.,after=at)
        goal=(math.pi/2,0.,0.,math.radians(j4),math.radians(j5),0.)
        if max(abs(a-t) for a,t in zip(s.joints,goal))>math.radians(.25):
            raise RuntimeError('calibration waypoint endpoint not reached')
        self.phase='calibration_stationary'
        anchor=s.joints+s.motors
        until=self.clock()+1.
        while self.clock()<until:
            s=self.read(self.phase); healthy(s)
            if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.25)
                or max(abs(v) for v in s.velocities)>math.radians(25)):
                raise RuntimeError('calibration waypoint did not remain stationary')
            self.emit(self.phase,s); self.sleep(.02)
        self.emit('CALIBRATION_WRIST_WAYPOINT_VERIFIED',s)
        return s
