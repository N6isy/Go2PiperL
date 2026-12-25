"""Fixed tabletop reboot recovery, not an arbitrary-pose homing service."""
import math
from .bench_home import BenchHome, near_home, healthy
from .lifecycle import bounded
from .hold_evidence import HoldEvidence


def recovery_segments(joints,goal):
    """Fold whole joint segments, with the base last. Check the entire new path."""
    restart_start(joints);q=list(joints);targets=[]
    if q[1]<0 or q[2]>0:
        q[1],q[2]=max(0.,q[1]),min(0.,q[2]);targets.append(tuple(bounded(q)))
    remaining=sorted(range(1,6),key=lambda i:abs(q[i]-goal[i]),reverse=True)+[0]
    for i in remaining:
        if abs(q[i]-goal[i])<1e-9:continue
        q[i]=goal[i];targets.append(tuple(bounded(q)))
    return targets


def restart_envelope(q):
    # Keep the envelope consistent with restart_start's existing ±5deg sector
    # around90. Nov4 disabled boot feedback: J1=92.578, J5=35.156deg.
    # These are recovery-start bounds, never firmware limits or motion permits;
    # every outgoing motion still requires its actual-start collision report.
    if len(q)!=6 or not math.isfinite(q[0]) or not -95<=math.degrees(q[0])<=95:
        raise ValueError('restart J1 outside forward/left/right folded sectors')
    # Separate reboot profile, derived from the observed 2026-10-27 droop.
    # Do not expand the older near_home entry used by other bench tools.
    bounds=((-3,5),(-5,3),(-20,20),(-36,36),(-22,22))
    if any(not math.isfinite(v) or not lo<=math.degrees(v)<=hi
           for v,(lo,hi) in zip(q[1:],bounds)):
        raise ValueError('outside recorded drooped reboot profile')


def restart_start(q):
    restart_envelope(q)
    if min(abs(math.degrees(q[0])-v) for v in (-90,0,90))>5:
        raise ValueError('restart must begin near a folded J1=-90/0/90 endpoint, not an arbitrary pose')


class BenchRestart(BenchHome):
    check_start=staticmethod(restart_envelope)
    step_limit=190

    def prepare_normal_boot(self,width_m):
        """Desktop initialization for normal boot or a clean folded stop."""
        from dataclasses import asdict
        from .automatic_recovery import normal_boot,stopped_recovery
        self.phase='preflight'
        initial_status=self.read(self.phase).arm_status
        def ready(s):
            if s.arm_status!=initial_status:
                raise RuntimeError('恢复准备期间控制器状态改变，停止初始化')
            if s.arm_status==1:stopped_recovery(asdict(s),width_m)
            elif not any(s.enabled):normal_boot(asdict(s),width_m)
            else:
                if (not all(s.enabled) or (s.ctrl_mode,s.arm_status,s.motion_mode,s.teach_status)!=(1,0,1,0)):
                    raise RuntimeError('normal boot changed to mixed/unknown holding state')
            return True
        self.wait(ready,timeout=3.)
        self.emit('STOPPED_RECOVERY_DESKTOP_INITIALIZATION_NO_TARGET' if initial_status==1
                  else 'NORMAL_BOOT_PREPARE_DESKTOP_INITIALIZATION_NO_TARGET',dict(gripper_width_m=width_m))
        # Existing desktop initialization resets a fully disabled controller
        # once, then configures/enables. Already-enabled arms are not reset.
        return self.prepare()

    def holding_target(self,snapshot):
        return self.reference.estimate(snapshot) if hasattr(self,'reference') else snapshot.joints

    def recover_stream(self):
        """One time-interpolated checked fold; no reset, enable or gripper call.

        Uses the existing joint-space recovery polyline and stream feedback
        checks. The target->mode sequence is explicit commissioning, not a
        general firmware fix. Only the already-enabled near90 legal start is
        accepted; no boundary legalization is hidden inside this stage.
        """
        from .near_zero_feedback import NearZeroReference
        from .trajectory_stream import follow
        if self.speed_percent!=1:raise ValueError('recovery stream requires1%')
        self.phase='stream_recovery_preflight'
        s=self.wait(lambda x:all(x.enabled) and (x.ctrl_mode,x.motion_mode)==(1,1),timeout=3.)
        start=bounded(s.joints);restart_start(start)
        if abs(math.degrees(start[0])-90)>5:
            raise ValueError('stream recovery restricted to reviewed near90 start')
        goal=(math.pi/2,0.,0.,0.,0.,0.)
        goals=[bounded(q) for q in recovery_segments(start,goal)]
        self.reference=NearZeroReference(s)
        self.phase='stream_recovery_configure';at=self.clock()
        self.call('set_speed_percent',1);self.call('set_motion_mode','j')
        s=self.wait(lambda x:(x.ctrl_mode,x.motion_mode)==(1,1),timeout=3.,after=at,
                    anchor=s.joints+s.motors)
        self.emit('RECOVERY_STREAM_CONFIGURED',dict(reference_rate_deg_s=1.,frequency_hz=20.,
            target_then_mode=True,geometric_corners=len(goals),camera_target_required=False))
        if goals:
            # This fixed return uses the already-checked robot/environment
            # geometry, just like recover_segments; no live object is tracked.
            s=follow(self,start,goals,s,target_then_mode=True,readiness=lambda:True)
        self.phase='stream_recovery_hold';hold=HoldEvidence(s,goal=goal);until=self.clock()+10.
        while self.clock()<until:
            s=self.read(self.phase);hold.check(s,self.clock());self.emit(self.phase,s);self.sleep(.02)
        self.emit('CONTINUOUS_OBSERVATION_RECOVERY_AND_HOLD_VERIFIED',s)
        return s

    def recover_observation(self):
        s=self.read('observation_recovery_preflight')
        restart_start(s.joints)
        if abs(math.degrees(s.joints[0])-90)>1:
            raise ValueError('observation recovery requires base already near90degrees')
        self.recovery_goal=(math.pi/2,0.,0.,0.,0.,0.)
        return self.incremental_zero(max_steps=self.step_limit)

    def recover_segments(self,*,observation=False,manual_first_target_only=False):
        if self.speed_percent!=1:raise ValueError('recovery remains at1% speed')
        goal=(math.pi/2,0.,0.,0.,0.,0.) if observation else (0.,)*6
        self.phase='segmented_recovery_preflight'
        s=self.wait(lambda x:all(x.enabled) and (x.ctrl_mode,x.motion_mode)==(1,1),timeout=3.)
        # Continuous mode also supports the verified zero start. The existing
        # recovery_segments folds every other axis before the base turns;
        # the CLI still requires the exact actual-start collision report.
        restart_start(s.joints)
        targets=recovery_segments(s.joints,goal)
        if manual_first_target_only:
            # Diagnostic subset of the SAME checked recovery path. Never use
            # this transport comparison to bypass a large recovery or proceed
            # to a grasp. No per-degree go/stop and no automatic retry.
            if (not observation or abs(math.degrees(s.joints[0])-90)>5
                or not targets
                or max(abs(a-b) for a,b in zip(targets[0],s.joints))>math.radians(5)):
                raise ValueError('manual first-target comparison requires reviewed near90 start and <=5deg target')
            targets=targets[:1]
            goal=targets[0]
        self.phase='segmented_recovery_configure';at=self.clock()
        self.call('set_speed_percent',1);self.call('set_motion_mode','j')
        s=self.wait(lambda x:(x.ctrl_mode,x.motion_mode)==(1,1),timeout=3.,after=at,anchor=s.joints+s.motors)
        for index,target in enumerate(targets):
            origin,motors=s.joints,s.motors
            self.phase='boundary_correction' if index==0 and (origin[1]<0 or origin[2]>0) else f'recovery_segment_{index+1}'
            at=self.clock();self.call('move_j',list(target))
            # Same target-then-mode ordering as the successful bounded manual
            # comparison and stream backend, including the first legalisation
            # target. The full CLI must not regress to the old target-only
            # branch when SDK auto-mode is explicitly disabled. This does not
            # excuse a reference jump or alter its controller/motor envelope.
            self.call('set_motion_mode','j')
            progress_at=self.clock();motor_anchor=motors
            def arrived(x):
                nonlocal progress_at,motor_anchor
                if not all(x.enabled) or (x.ctrl_mode,x.motion_mode)!=(1,1):
                    raise RuntimeError('CAN/J/enable lost during recovery')
                for a,o,t,m,m0 in zip(x.joints,origin,target,x.motors,motors):
                    if not min(o,t)-math.radians(.5)<=a<=max(o,t)+math.radians(.5):
                        raise RuntimeError('incremental controller envelope exceeded')
                    if not min(0,t-o)-math.radians(.5)<=m-m0<=max(0,t-o)+math.radians(.5):
                        raise RuntimeError('recovery motor envelope exceeded')
                if max(abs(v) for v in x.velocities)>math.radians(25):raise RuntimeError('recovery speed envelope exceeded')
                complete=(max(abs(a-t) for a,t in zip(x.joints,target))<=math.radians(.15)
                    and max(abs((m-m0)-(t-o)) for m,m0,t,o in zip(x.motors,motors,target,origin))<=math.radians(.25))
                if max(abs(a-b) for a,b in zip(x.motors,motor_anchor))>=math.radians(.1):
                    progress_at=self.clock();motor_anchor=x.motors
                elif not complete and self.clock()-progress_at>3.:
                    raise TimeoutError('recovery segment has no encoder progress; no retry')
                return complete
            budget=min(100.,5.+max(abs(math.degrees(t-o)) for t,o in zip(target,origin)))
            s=self.wait(arrived,timeout=budget,after=at,position_dwell=True)
            self.emit('RECOVERY_SEGMENT_VERIFIED',s)
        self.phase='segmented_recovery_hold';hold=HoldEvidence(s,goal=goal);until=self.clock()+10.
        while self.clock()<until:
            s=self.read(self.phase);hold.check(s,self.clock());self.emit(self.phase,s);self.sleep(.02)
        self.emit('MANUAL_FIRST_TARGET_AND_HOLD_VERIFIED_NOT_FULL_RECOVERY' if manual_first_target_only
                  else 'OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED' if observation
                  else 'HOME_AND_TELEMETRY_HOLD_VERIFIED',s)
        return s

    def zero_joint_index(self,planned):
        # Fold the wrist/arm before rotating the base back across the table.
        remaining=[i for i in range(1,6) if abs(planned[i])>1e-10]
        return max(remaining,key=lambda i:abs(planned[i])) if remaining else 0

    def prepare(self, *, resync=False):
        s=self.wait(lambda _:True,timeout=3.)
        restart_start(s.joints)
        healthy(s,allow_estop=True)
        if any(s.enabled) and not all(s.enabled):
            raise RuntimeError('mixed enable state; manual diagnosis required')
        # Reset only once while physically supported. It can remove torque.
        # Also reinitialize a fully disabled reboot, avoiding reuse of the
        # unsynchronized baseline observed on 2026-10-24.
        if resync or s.arm_status==1 or not any(s.enabled):
            self.phase='reset'
            at=self.clock(); self.call('reset')
            s=self.wait(lambda x:not any(x.enabled),timeout=10.,after=at,reset_transition=True)
            restart_start(s.joints)
        return super().prepare()
