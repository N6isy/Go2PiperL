"""One supervised first 10mm NO-CONTACT descent. Never enables, resets or grips.

Requires an independently checked, bound manifest. Validation and authorisation
of that manifest is done by the restricted CLI, not by this class.
"""
import math
from .bench_tabletop_hover import BenchTabletopHover
from .bench_home import healthy
from .bench_calibration_wrist import CalibrationObservationUnavailable
from .lifecycle import bounded
from .near_zero_feedback import NearZeroReference
from .bench_failure import ReportedSpeedLimitExceeded




def sdk_grasp_feedback(policy, s, *, label):
    """Check live CAN, driver, enable and mode health."""
    from .bench_failure import TrackingDeviation
    healthy(s)
    now = policy.clock()
    times = tuple(s.source_times)
    if (len(times) != 16 or any(not math.isfinite(t) or t > now+0.02 or now-t > .3 for t in times)
        or not all(s.enabled) or (s.ctrl_mode, s.motion_mode) != (1, 1)):
        raise TrackingDeviation(label + ': SDK grasp CAN/mode/enable feedback invalid')
    if any(not math.isfinite(v) for v in s.joints):
        raise TrackingDeviation(label + ': SDK grasp nonfinite telemetry')


def sdk_grasp_hold_sample(policy, s, anchor, *, label):
    from .bench_failure import TrackingDeviation
    sdk_grasp_feedback(policy, s, label=label)
    if max(abs(a-b) for a,b in zip(s.joints, anchor[:6])) > math.radians(1.0):
        raise TrackingDeviation(label + ': SDK grasp controller hold position drift')
    return True

class BenchTabletopDescent(BenchTabletopHover):
    def descend(self, plan):
        if (plan.get('kind') != 'TABLETOP_FIRST_DESCENT_10MM_SUPERVISED'
            or plan.get('operation') != 'FIRST_10MM_NO_CONTACT_DESCENT'
            or plan.get('gripper_operation') is not False
            or self.speed_percent != 1):
            raise ValueError('only the separately reviewed first 10mm no-contact descent is supported')
        return self.follow_no_contact(plan)

    def follow_no_contact(self, plan, *, maximum_commands=60, completed_phase='TABLETOP_FIRST_DESCENT_10MM_HELD'):
        start = bounded(plan['start_joints_rad'])
        goals = [bounded(q) for q in plan['command_joints_rad']]
        if not 1 <= len(goals) <= maximum_commands:
            raise ValueError('bounded first-descent command budget required')
        if max(abs(a-b) for a,b in zip(goals[-1], bounded(plan['goal_joints_rad']))) > 1e-9:
            raise ValueError('descent endpoint differs from checked command path')
        prev = start
        for q in goals:
            if max(abs(a-b) for a,b in zip(q,prev)) > math.radians(1) + 1e-8:
                raise ValueError('descent command path discontinuity')
            prev = q

        self.phase = 'descent_preflight'
        sdk = bool(getattr(self, 'use_sdk_checked_waypoints', False))
        start_tol = math.radians(1.0) if sdk else math.radians(.15)
        def ready(s):
            if max(abs(a-b) for a,b in zip(s.joints,start)) > start_tol:
                raise ValueError('actual arm differs from reviewed descent start')
            return (s.ctrl_mode,s.motion_mode) == (1,1)
        s = (self._sdk_wait_stationary(ready, timeout=3.) if sdk
             else self.wait(ready, timeout=3.))
        self.reference = NearZeroReference(s)
        self.phase = 'descent_configure'
        at = self.clock()
        self.call('set_speed_percent',self.speed_percent)
        self.call('set_motion_mode','j')
        configured = lambda x:(x.ctrl_mode,x.motion_mode)==(1,1)
        s = (self._sdk_wait_stationary(configured, timeout=3., after=at) if sdk
             else self.wait(configured, timeout=3., after=at, anchor=s.joints+s.motors))
        if plan.get('execution_mode') == 'timed_stream':
            from .trajectory_stream import follow
            self.stream_phase='descent'
            if sdk and not self.port.tabletop_view_ready():
                gate_anchor = s.joints + s.motors
                gate_deadline = self.clock() + 1.5
                while self.clock() < gate_deadline:
                    self.sleep(.02)
                    s = self.read('descent_camera_gate')
                    sdk_grasp_hold_sample(self, s, gate_anchor, label='descent_camera_gate')
                    if self.port.tabletop_view_ready():
                        break
                else:
                    raise CalibrationObservationUnavailable('fresh wrist camera required at SDK contact-descent boundary')
            s = follow(self, start, goals, s, target_then_mode=True)
            goals = []
        for index,target in enumerate(goals):
            if not self.port.tabletop_view_ready():
                raise CalibrationObservationUnavailable('tabletop camera unavailable; no next descent target sent')
            self.phase = f'descent_step_{index+1}'
            origin,motors=self.reference.estimate(s),s.motors
            at=self.clock()
            self.call('move_j',list(target))
            def arrived(x):
                if (x.ctrl_mode,x.motion_mode)!=(1,1):
                    raise RuntimeError('CAN/J lost during first descent')
                for a,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    margin=math.radians(.5)
                    if not min(o,t)-margin<=a<=max(o,t)+margin:
                        raise RuntimeError('descent controller path exceeded')
                    if not min(0,t-o)-margin<=m-m0<=max(0,t-o)+margin:
                        raise RuntimeError('descent motor path exceeded')
                angle_ok=all(abs(a-b)<=math.radians(.15) or self.reference.corroborated_zero(x,i,b)
                    for i,(a,b) in enumerate(zip(x.joints,target)))
                return (angle_ok and max(abs((m-m0)-(t-o)) for m,m0,t,o
                    in zip(x.motors,motors,target,origin))<=math.radians(.25))
            s=self.wait(arrived,timeout=8.,after=at)
            self.reference.rebase_nonzero(s)
        self.phase='descent_hold'
        anchor=s.joints+s.motors
        until=self.clock()+(.25 if sdk else (1. if self.speed_percent==5 else 5.))
        while self.clock()<until:
            s=self.read(self.phase)
            healthy(s)
            if sdk:
                sdk_grasp_hold_sample(self, s, anchor, label='descent_hold')
            else:
                self.check_speed(s,reference_rate_deg_s=0.)
                if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                    or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.25)):
                    raise RuntimeError('descent hold feedback failed')
            self.emit(self.phase,s)
            self.sleep(.02)
        self.emit(completed_phase,s)
        return s
