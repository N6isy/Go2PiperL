"""Supervised no-contact hover only; no grip, enable/reset or automatic grasp."""
import math
from .bench_j1_turn import BenchJ1Turn
from .bench_home import healthy
from .lifecycle import bounded, LIMITS
from .bench_calibration_wrist import CalibrationObservationUnavailable
from .near_zero_feedback import NearZeroReference
from .hover_commands import collinear_segments
from .bench_failure import TrackingDeviation


class BenchTabletopHover(BenchJ1Turn):
    def holding_target(self,snapshot):
        if not hasattr(self, 'reference'):
            return snapshot.joints

        target = list(self.reference.estimate(snapshot))

        # Fault-stop only: corroborate near-zero boundary feedback.
        # Never change ordinary trajectory limits or force-clamp a joint.
        for i, (lo, hi) in enumerate(LIMITS):
            if lo <= target[i] <= hi:
                continue
            if i not in (1, 2):
                continue

            raw = snapshot.joints[i]
            anchor = self.reference.q[i]
            motor_estimate = (
                anchor + snapshot.motors[i] - self.reference.m[i]
            )

            tolerance = math.radians(.15)
            near_boundary = math.radians(.05)

            if not (
                abs(anchor) <= near_boundary
                and abs(raw) <= near_boundary
                and abs(motor_estimate - raw) <= tolerance
            ):
                continue

            # Prefer independently corroborated motor displacement.
            # Fall back to legal raw feedback only when both agree.
            for candidate in (motor_estimate, raw):
                if lo <= candidate <= hi:
                    target[i] = candidate
                    break

        return tuple(target)

    def _sdk_wait_stationary(self, predicate, *, timeout, after=-math.inf, dwell=.2):
        """Lightweight fresh-CAN + controller-joint gate for SDK entry."""
        from .lifecycle import vector

        deadline = self.clock() + timeout
        first_joints = None
        stable_since = None
        while self.clock() < deadline:
            s = self.read(self.phase)
            healthy(s)
            vector(s.joints)
            if not all(s.enabled):
                raise RuntimeError('SDK hover preflight requires six enabled axes')
            self.emit(self.phase, s)
            now = self.clock()
            times = tuple(s.source_times)
            if (len(times) != 16 or not all(math.isfinite(t) for t in times)
                    or any(t > now + .02 or now - t > .3 for t in times)):
                raise RuntimeError('SDK hover preflight CAN feedback stale/incomplete')
            if any(t <= after for t in times):
                first_joints = stable_since = None
                self.sleep(.02)
                continue
            if predicate(s):
                if first_joints is None:
                    first_joints = tuple(s.joints)
                    stable_since = now
                elif max(abs(a-b) for a,b in zip(s.joints, first_joints)) > math.radians(1.0):
                    raise RuntimeError('SDK hover preflight controller position drift')
                elif now - stable_since >= dwell:
                    self.emit('SDK_HOVER_STATIONARY_ENTRY_VERIFIED', dict(
                        stage=self.phase, measured_dwell_s=now-stable_since,
                        controller_window_deg=1.0))
                    return s
            else:
                first_joints = stable_since = None
            self.sleep(.02)
        raise TimeoutError(self.phase + ' timeout; no retry')

    def hover(self,plan,*,reverse=False):
        if (plan.get('kind')!='TABLETOP_NO_CONTACT_HOVER' or plan.get('units')!='m_rad'
            or plan.get('gripper_operation') is not False or self.speed_percent not in (1,5)):
            raise ValueError('reviewed 1% no-contact hover only')
        if self.speed_percent==5 and (plan.get('execution_mode')!='timed_stream' or plan.get('speed_percent')!=5):
            raise ValueError('normal 5% requires explicitly profiled timed-stream manifest')
        start=bounded(plan['start_joints_rad']);goals=[bounded(q) for q in plan['command_joints_rad']]
        if not 1<=len(goals)<=250:raise ValueError('bounded hover waypoint budget required')
        if max(abs(a-b) for a,b in zip(goals[-1],bounded(plan['goal_joints_rad'])))>1e-9:
            raise ValueError('hover goal differs from checked path endpoint')
        previous=start
        continuous=plan.get('execution_mode')=='continuous_segments'
        source=[bounded(q) for q in plan.get('uncompressed_command_joints_rad',[])] if continuous else goals
        if continuous and (not source or list(map(list,collinear_segments(start,source)))!=list(map(list,goals))):
            raise ValueError('continuous commands must preserve every non-collinear corner')
        if continuous:
            anchor=start
            for goal in goals:
                changes=[abs(a-b) for a,b in zip(goal,anchor)]
                if max(changes)>math.radians(1)+1e-8 and sum(v>1e-8 for v in changes)>1:
                    raise ValueError('multi-axis consolidated move_j suspended after measured path deviation; trajectory backend required')
                anchor=goal
        for q in source:
            if max(abs(a-b) for a,b in zip(q,previous))>math.radians(1)+1e-8:
                raise ValueError('hover path joint discontinuity')
            previous=q
        if reverse:start,goals=goals[-1],list(reversed([start]+goals[:-1]))
        self.phase='hover_preflight'
        preflight_anchor = None
        preflight_reference = None

        sdk_entry = (getattr(self, 'use_sdk_checked_waypoints', False)
                     and plan.get('execution_mode') == 'timed_stream')
        start_tol = math.radians(1.0) if sdk_entry else math.radians(.15)

        def ready(s):
            nonlocal preflight_anchor, preflight_reference

            if preflight_anchor is None:
                if max(abs(a-b) for a,b in zip(s.joints,start)) > start_tol:
                    raise ValueError('actual arm differs from reviewed hover start')
                preflight_anchor = s
                preflight_reference = NearZeroReference(s)

            if not sdk_entry:
                estimated = preflight_reference.estimate(s)
                if max(abs(a-b) for a,b in zip(estimated,start)) > start_tol:
                    raise ValueError('actual arm differs from reviewed hover start')
                if max(abs(a-b) for a,b in zip(s.motors,preflight_anchor.motors)) > math.radians(.15):
                    raise ValueError('motor moved during reviewed hover preflight')

            return (s.ctrl_mode,s.motion_mode)==(1,1)

        s = (self._sdk_wait_stationary(ready, timeout=3.) if sdk_entry
             else self.wait(ready,timeout=3.))
        self.reference=preflight_reference
        self.phase='hover_configure';at=self.clock()
        self.call('set_speed_percent',self.speed_percent);self.call('set_motion_mode','j')
        configured = lambda x:(x.ctrl_mode,x.motion_mode)==(1,1)
        s = (self._sdk_wait_stationary(configured, timeout=3., after=at) if sdk_entry
             else self.wait(configured,timeout=3.,after=at,anchor=s.joints+s.motors))
        if plan.get('execution_mode')=='timed_stream':
            from .trajectory_stream import follow
            self.stream_phase='fine' if plan.get('operation')=='LOCAL_NO_DESCENT_FINETUNE' else 'transit'
            s=follow(self,start,goals,s,target_then_mode=True)
            goals=[]
        for index,target in enumerate(goals):
            if not self.port.tabletop_view_ready():
                raise CalibrationObservationUnavailable('tabletop camera unavailable; no next target, last stationary target held')
            self.phase=f'hover_step_{index+1}'
            origin,motors=self.reference.estimate(s),s.motors;at=self.clock();self.call('move_j',list(target))
            progress_at=self.clock();motor_anchor=motors
            def arrived(x):
                nonlocal progress_at,motor_anchor
                if (x.ctrl_mode,x.motion_mode)!=(1,1):raise RuntimeError('CAN/J lost during hover')
                for a,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    margin=math.radians(.5)
                    if not min(o,t)-margin<=a<=max(o,t)+margin:raise RuntimeError('hover controller path exceeded')
                    if not min(0,t-o)-margin<=m-m0<=max(0,t-o)+margin:raise RuntimeError('hover motor path exceeded')
                if continuous:
                    # A larger goal must follow the checked LINE, not merely
                    # remain inside the box spanning the six endpoint angles.
                    direction=[t-o for t,o in zip(target,origin)];length=sum(v*v for v in direction)
                    for estimate in (x.joints,tuple(o+m-m0 for o,m,m0 in zip(origin,x.motors,motors))):
                        f=sum((a-o)*d for a,o,d in zip(estimate,origin,direction))/length if length>1e-20 else 1.
                        if max(abs(a-(o+f*d)) for a,o,d in zip(estimate,origin,direction))>math.radians(.5):
                            raise TrackingDeviation('continuous hover left checked joint-space line')
                angle_ok=all(abs(a-b)<=math.radians(.15) or self.reference.corroborated_zero(x,i,b)
                    for i,(a,b) in enumerate(zip(x.joints,target)))
                complete=(angle_ok
                    and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,motors,target,origin))<=math.radians(.25))
                if max(abs(a-b) for a,b in zip(x.motors,motor_anchor))>=math.radians(.1):
                    progress_at=self.clock();motor_anchor=x.motors
                elif continuous and not complete and self.clock()-progress_at>3.:
                    raise TimeoutError('continuous hover has no encoder progress')
                return complete
            budget=min(150.,5.+max(abs(math.degrees(t-o)) for t,o in zip(target,origin))) if continuous else 8.
            s=self.wait(arrived,timeout=budget,after=at)
            self.reference.rebase_nonzero(s)
        sdk_mode = bool(getattr(self, 'use_sdk_checked_waypoints', False))
        self.phase='hover_hold';anchor=self.holding_target(s)+s.motors;anchor_j=tuple(s.joints)
        until=self.clock()+(.25 if sdk_mode else (1. if self.speed_percent==5 else 5.))
        while self.clock()<until:
            s=self.read(self.phase);healthy(s)
            if sdk_mode:
                if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                    or max(abs(a-b) for a,b in zip(s.joints,anchor_j))>math.radians(1.0)):
                    raise RuntimeError('hover holding feedback failed')
            else:
                self.check_speed(s,reference_rate_deg_s=0.)
                estimated_pose=self.holding_target(s)+s.motors
                if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                    or max(abs(a-b) for a,b in zip(estimated_pose,anchor))>math.radians(.25)):
                    raise RuntimeError('hover holding feedback failed')
            self.emit(self.phase,s);self.sleep(.02)
        self.emit('TABLETOP_NO_CONTACT_RETURN_HELD' if reverse else 'TABLETOP_NO_CONTACT_HOVER_HELD',s)
        return s
