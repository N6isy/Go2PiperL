"""Supervised tabletop return to existing zero; not a calibration or task backend.

Restricted recovery start envelope for the observed drooped near-home arm only.
No SDK imports here. Caller supplies fresh independent CAN feedback, monitoring,
single-owner transport, logging and a monotonic clock.
"""
import math
from .lifecycle import bounded
from .hold_evidence import HoldEvidence


def near_home(q):
    ranges = ((-5,5), (-3,5), (-5,3), (-5,5), (-35,35), (-5,5))
    if len(q) != 6 or any(not math.isfinite(v) or not lo <= math.degrees(v) <= hi
                          for v, (lo, hi) in zip(q, ranges)):
        raise ValueError('outside commissioned near-home recovery start envelope')


def healthy(s, *, allow_estop=False, allow_ended_teach=False):
    control_ok = s.ctrl_mode in (0,1) or (
        allow_ended_teach and s.ctrl_mode == 2 and s.teach_status == 2)
    if (s.driver_fault or s.joint_fault or s.teach_status not in (0,2)
            or not control_ok or s.arm_status not in ((0,1) if allow_estop else (0,))):
        names={0:'NORMAL',1:'EMERGENCY_STOP',2:'NO_SOLUTION',3:'SINGULARITY_POINT',
               4:'TARGET_POS_EXCEEDS_LIMIT',5:'JOINT_COMMUNICATION_ERR',6:'JOINT_BRAKE_NOT_RELEASED',
               7:'COLLISION_OCCURRED',8:'OVERSPEED_DURING_TEACHING_DRAG',9:'JOINT_STATUS_ERR'}
        raise RuntimeError('controller/driver/teaching protection; no automatic recovery; '
            f'arm_status=0x{s.arm_status:02X}({names.get(s.arm_status,"OTHER")}), '
            f'ctrl={s.ctrl_mode}, mode={s.motion_mode}, teach={s.teach_status}, '
            f'driver_fault={s.driver_fault}, joint_fault={s.joint_fault}')


class BenchHome:
    check_start = staticmethod(near_home)
    step_limit = 40

    def zero_joint_index(self, planned):
        return max(range(6),key=lambda i:abs(planned[i]))

    def __init__(self, port, read, *, clock, sleep, emit, speed_percent=5):
        if type(speed_percent) is not int or not 1 <= speed_percent <= 5:
            raise ValueError('bench speed must be 1..5 percent')
        self.speed_percent = speed_percent
        self.port, self.read = port, read
        self.clock, self.sleep, self.emit = clock, sleep, emit
        self.wrote = False
        self.phase = 'preflight'
        self.reset_wait_active = False

    def wait(self, predicate, *, timeout, after=-math.inf, dwell=.5,
             reset_transition=False, anchor=None, position_dwell=False):
        if reset_transition and (self.phase!='reset' or not math.isfinite(after)):
            raise ValueError('reset transition requires the existing reset wait and command timestamp')
        self.reset_wait_active=reset_transition
        try:
            return self._wait(predicate,timeout=timeout,after=after,dwell=dwell,
                reset_transition=reset_transition,anchor=anchor,position_dwell=position_dwell)
        finally:
            self.reset_wait_active=False

    def _wait(self, predicate, *, timeout, after, dwell,
              reset_transition, anchor, position_dwell):
        deadline = self.clock()+timeout
        since = reference = last_times = None
        while self.clock() < deadline:
            try:
                s = self.read(self.phase)
            except ValueError:
                if not reset_transition:
                    raise
                since = reference = None
                self.sleep(.02)
                continue
            self.emit(self.phase, s)
            if reset_transition:
                if s.driver_fault or s.arm_status not in (0,1,5):
                    raise RuntimeError('unexpected protection during reset')
                # The first read after sending can still be the pre-command
                # teach frame. Await a new standby acknowledgement, bounded to
                # 0.5 s; never treat the SDK return as that acknowledgement.
                if s.source_times[0] <= after or s.ctrl_mode != 0:
                    if self.clock()-after >= .5:
                        raise RuntimeError('reset standby acknowledgement timeout')
                    since = reference = None
                    self.sleep(.02)
                    continue
                if s.arm_status != 0 or s.joint_fault or s.teach_status != 0:
                    since = reference = None
                    self.sleep(.02)
                    continue
                # Controller/motor values can briefly look normal while its
                # reset initialization is still running. Do not apply the
                # commissioned start envelope to those intermediate values.
                if self.clock()-after < 2.:
                    since = reference = None
                    self.sleep(.02)
                    continue
                # Same 0.3s freshness budget as FeedbackStore.snapshot().
                # Every source must be new since reset. Cached/mixed-age
                # snapshots cannot bridge a gap in the stable feedback dwell.
                if (len(s.source_times)!=16 or any(not(after<t<=self.clock())
                        or self.clock()-t>.3 for t in s.source_times)):
                    since = reference = None
                    self.sleep(.02)
                    continue
            else:
                healthy(s, allow_estop=self.phase == 'preflight',
                        allow_ended_teach=self.phase == 'preflight')
            if anchor is not None and max(abs(a-b) for a,b in zip(s.joints+s.motors, anchor)) > math.radians(.5):
                raise RuntimeError('unexpected pose change before commanded home motion')
            if any(t <= after for t in s.source_times):
                since = reference = None
            elif last_times is None or all(a>b for a,b in zip(s.source_times,last_times)):
                last_times = s.source_times
                if not reset_transition:
                    self.check_start(s.joints)
                pose = s.joints+s.motors
                # For target arrival, the predicate already checks bounded
                # controller/motor endpoint errors and the hard speed guard.
                # Require positional stability for dwell rather than resetting
                # it on isolated low-speed reports with unchanged encoders.
                if predicate(s) and (position_dwell or max(abs(v) for v in s.velocities) <= math.radians(.5)):
                    if reference is None or max(abs(a-b) for a,b in zip(pose,reference)) > math.radians(.2):
                        reference, since = pose, self.clock()
                    elif self.clock()-since >= dwell:
                        self.check_start(s.joints)
                        return s
                else:
                    since = reference = None
            self.sleep(.02)
        raise TimeoutError(self.phase+' timeout; no retry')

    def call(self, name, *args):
        self.wrote = True  # A throwing SDK call may already have sent a frame.
        self.emit('command', dict(api=name, args=args))
        getattr(self.port, name)(*args)

    def check_speed(self,s,*,reference_rate_deg_s=None):
        from .velocity_monitor import check_task_speed
        return check_task_speed(self,s,reference_rate_deg_s=reference_rate_deg_s)

    def prepare(self):
        s = self.wait(lambda _: True, timeout=3.)
        if any(s.enabled) and not all(s.enabled):
            raise RuntimeError('mixed enable state')
        exiting_teach = s.ctrl_mode == 2
        if exiting_teach and max(abs(v) for v in s.joints) > math.radians(5):
            raise ValueError('ended teach requires physically near-zero pose before standby')
        if s.arm_status == 1 or exiting_teach:
            self.phase = 'reset'
            at = self.clock()
            self.call('reset')
            # Recovery data gets a new baseline; do not compare reset telemetry
            # to pre-reset angles or infer physical motion from initialization.
            s = self.wait(lambda x: not any(x.enabled), timeout=10., after=at,
                          reset_transition=True)
            if exiting_teach and max(abs(v) for v in s.joints) > math.radians(5):
                raise ValueError('post-reset pose left near-zero teach-exit envelope; no CAN switch')
        if s.ctrl_mode != 1:
            self.phase = 'standby'
            at = self.clock()
            self.call('set_standby')
            s = self.wait(lambda x: x.ctrl_mode == 0, timeout=3., after=at,
                          anchor=s.joints+s.motors)
        self.phase = 'configure'
        anchor = s.joints+s.motors
        at = self.clock()
        self.call('set_speed_percent', self.speed_percent)
        self.call('set_motion_mode', 'j')
        s = self.wait(lambda x: x.ctrl_mode == 1 and x.motion_mode == 1,
                      timeout=3., after=at, anchor=anchor)
        if not all(s.enabled):
            self.phase = 'enable'
            at = self.clock()
            self.call('enable', 255)
            s = self.wait(lambda x: all(x.enabled) and x.ctrl_mode == 1 and x.motion_mode == 1,
                          timeout=5., after=at, anchor=s.joints+s.motors)
        self.emit('PREPARED_NO_HOME_TARGET_SENT', s)
        return s

    def home_and_hold(self, *, hold_seconds=10.):
        if not math.isfinite(hold_seconds) or not 5 <= hold_seconds <= 30:
            raise ValueError('holding observation must be 5..30 seconds')
        self.phase = 'home_preflight'
        s = self.wait(lambda x: all(x.enabled) and x.ctrl_mode == 1 and x.motion_mode == 1,
                      timeout=3.)
        # This stage may use a NEW SDK instance, whose cached speed defaults
        # to 50%. Its move_j auto-mode frame must not overwrite bench speed.
        self.phase = 'home_configure'
        at = self.clock()
        self.call('set_speed_percent',self.speed_percent)
        self.call('set_motion_mode','j')
        s = self.wait(lambda x: all(x.enabled) and x.ctrl_mode == 1 and x.motion_mode == 1,
                      timeout=3.,after=at,anchor=s.joints+s.motors)
        origin, motor_origin = s.joints, s.motors
        self.phase = 'home'
        at = self.clock()
        self.call('move_j', list(bounded((0.,)*6)))

        def arrived(x):
            if not all(x.enabled) or (x.ctrl_mode,x.motion_mode) != (1,1):
                raise RuntimeError('CAN/J/enable lost')
            # The only allowed path is toward zero, with a 1-degree margin.
            if any(not min(o,0)-math.radians(1) <= a <= max(o,0)+math.radians(1)
                   for a,o in zip(x.joints,origin)):
                raise RuntimeError('home controller envelope exceeded')
            if any(not min(0,-o)-math.radians(1) <= m-m0 <= max(0,-o)+math.radians(1)
                   for m,m0,o in zip(x.motors,motor_origin,origin)):
                raise RuntimeError('home motor envelope exceeded')
            if max(abs(v) for v in x.velocities) > math.radians(25):
                raise RuntimeError('home speed exceeded bench envelope')
            return (max(abs(v) for v in x.joints) <= math.radians(.25)
                    and max(abs((m-m0)+o) for m,m0,o in zip(x.motors,motor_origin,origin)) <= math.radians(.35))

        reached = self.wait(arrived, timeout=20., after=at,position_dwell=True)
        self.phase = 'hold'
        hold = HoldEvidence(reached)
        end = self.clock()+hold_seconds
        while self.clock() < end:
            s = self.read(self.phase)
            hold.check(s,self.clock())
            if not arrived(s):
                raise RuntimeError('zero hold drift or motion detected')
            self.emit(self.phase, s)
            self.sleep(.02)
        self.emit('HOME_AND_TELEMETRY_HOLD_VERIFIED', s)
        return s

    def incremental_zero(self, *, max_steps=1, hold_seconds=10.):
        """1% only, explicit boundary correction then <=1deg goals with feedback.

        A single-stage checkpoint is not home success. Does not disable limits
        or silently clamp; each complete legal target and its delta are logged.
        """
        if self.speed_percent != 1 or type(max_steps) is not int or not 1 <= max_steps <= self.step_limit:
            raise ValueError('incremental commissioning restricted to 1%, 1..40 steps')
        if not math.isfinite(hold_seconds) or not 5 <= hold_seconds <= 30:
            raise ValueError('holding observation must be 5..30 seconds')
        self.phase = 'incremental_preflight'
        goal=getattr(self,'recovery_goal',(0.,)*6)
        s = self.wait(lambda x: all(x.enabled) and (x.ctrl_mode,x.motion_mode)==(1,1), timeout=3.)
        at = self.clock()
        self.phase = 'incremental_configure'
        self.call('set_speed_percent',1)
        self.call('set_motion_mode','j')
        s = self.wait(lambda x: all(x.enabled) and (x.ctrl_mode,x.motion_mode)==(1,1),
                      timeout=3.,after=at,anchor=s.joints+s.motors)

        def move(target, phase):
            nonlocal s
            target = bounded(target)
            origin, motors = s.joints, s.motors
            self.phase = phase
            at = self.clock()
            self.call('move_j',list(target))
            def endpoint(x):
                if not all(x.enabled) or (x.ctrl_mode,x.motion_mode)!=(1,1):
                    raise RuntimeError('CAN/J/enable lost during incremental zero')
                for a,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    margin = math.radians(.5)
                    if not min(o,t)-margin <= a <= max(o,t)+margin:
                        raise RuntimeError('incremental controller envelope exceeded')
                    if not min(0,t-o)-margin <= m-m0 <= max(0,t-o)+margin:
                        raise RuntimeError('incremental motor envelope exceeded')
                if max(abs(v) for v in x.velocities)>math.radians(25):
                    raise RuntimeError('incremental speed exceeded unchanged bench envelope')
                return (max(abs(a-t) for a,t in zip(x.joints,target))<=math.radians(.15)
                        and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,motors,target,origin))<=math.radians(.25))
            s = self.wait(endpoint,timeout=8.,after=at,position_dwell=True)

        planned = list(s.joints)
        if s.joints[1] < 0 or s.joints[2] > 0:
            # Both invalid start axes must be corrected together: SDK accepts
            # full six-axis LEGAL targets, so holding an invalid axis is not a
            # genuine one-axis command and would otherwise be silently clamped.
            target = list(s.joints)
            target[1],target[2] = max(0.,target[1]),min(0.,target[2])
            move(target,'boundary_correction')
            planned = list(target)
            self.emit('BOUNDARY_CORRECTION_VERIFIED',s)

        # Plan from the previous COMMAND, not a noisy endpoint; this keeps
        # successive command deltas <=1deg and avoids repeating near-1deg goals.
        for step in range(max_steps):
            errors=[p-g for p,g in zip(planned,goal)]
            if max(abs(v) for v in errors)<=1e-10:
                break
            index = self.zero_joint_index(errors)
            target = list(planned)
            amount = min(abs(errors[index]),math.radians(1.))
            target[index] -= math.copysign(amount,errors[index])
            # Near-zero nonzero feedback can be reported as zero by this
            # controller, while motor feedback still tracks the small target.
            # Use a canonical +/-1deg goal, then explicit zero, instead.
            if 1e-10 < abs(target[index]) < math.radians(.5):
                target[index] = math.copysign(math.radians(1.),planned[index])
            # Explicitly keep boundary targets legal despite encoder quantization.
            target[1],target[2] = max(0.,target[1]),min(0.,target[2])
            move(target,f'incremental_step_{step+1}_joint_{index+1}')
            planned = list(target)
            self.emit('INCREMENTAL_STEP_VERIFIED',s)

        if max(abs(v-g) for v,g in zip(s.joints,goal))>math.radians(.15) or max(abs(v-g) for v,g in zip(planned,goal))>1e-10:
            self.emit('CHECKPOINT_NOT_YET_AT_ZERO',s)
            return s
        self.phase = 'incremental_hold'
        hold = HoldEvidence(s,goal=goal)
        until = self.clock()+hold_seconds
        while self.clock()<until:
            s = self.read(self.phase)
            hold.check(s,self.clock())
            self.emit(self.phase,s)
            self.sleep(.02)
        self.emit('OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED' if any(goal) else 'HOME_AND_TELEMETRY_HOLD_VERIFIED',s)
        return s
