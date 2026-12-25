"""Bounded stationary timeout handling; never treats damping as a hold."""
import math
from .bench_home import healthy
from .lifecycle import bounded


class TrackingDeviation(RuntimeError):
    """A monitored path-tube deviation, without driver/communication failure."""

class RequestedTrajectoryStop(TrackingDeviation):
    """Explicit commissioning stop request, not a simulated hardware fault."""


class ReportedSpeedLimitExceeded(RuntimeError):
    """Reported speed violation; never permission to continue the task."""

class InjectedJ5SpeedFault(ReportedSpeedLimitExceeded):
    """Commissioning event only; raw CAN and actual velocities stay untouched."""

def stop_injected_speed_fault(exc,history,read,port,*,clock,sleep,emit,target_from_snapshot=None):
    """An inconclusive synthetic test is not itself a real overspeed fault.

    Returns (position_held, injected_branch_verified). If the branch rejects
    test data, request the ordinary stop against UNMODIFIED live telemetry.
    Live hardware/feedback/velocity faults can still reject that stop.
    """
    if not isinstance(exc,InjectedJ5SpeedFault):raise ValueError('injection only')
    kw=dict(clock=clock,sleep=sleep,emit=emit,target_from_snapshot=target_from_snapshot)
    if protected_speed_position_hold(exc,history,read,port,**kw):return True,True
    emit('INJECTION_INCONCLUSIVE_REQUESTING_NORMAL_STOP',{})
    held=stop_tracking_with_position_hold(RequestedTrajectoryStop('injection could not be verified'),read,port,**kw)
    return held,False


def protected_speed_position_hold(exc,history,read,port,*,clock,sleep,emit,target_from_snapshot=None):
    """Protected commissioning only. A successful hold still terminates the task.

    Caller must have verified a current protected-test record. Genuine movement,
    bad/stale feedback or a persistent speed violation cannot pass this check.
    """
    if not isinstance(exc,ReportedSpeedLimitExceeded):return False
    from .speed_stop_review import review_speed_stop
    review=review_speed_stop(list(history),clock());emit('SPEED_FAULT_HOLD_REVIEW',review)
    if not review['hold_candidate']:return False
    try:
        prior=history[-1]
        s=read('speed_stop_preflight');healthy(s)
        if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):return False
        anchor=s.joints+s.motors
        if max(abs(a-b) for a,b in zip(anchor,prior.joints+prior.motors))>math.radians(.15):return False
        target=bounded(target_from_snapshot(s) if target_from_snapshot else s.joints)
        # Use the same bounded stop corridor as stop_tracking_with_position_hold.
        # A stop can include deceleration. The tighter stationary drift bound
        # applies only once fresh, below-limit feedback has begun to settle.
        at=clock();port.move_j(list(target));since=None;settled_anchor=None
        emit('SPEED_STOP_DECELERATION_VERIFY',dict(maximum_stop_displacement_deg=.5,
             stationary_drift_deg=.15,maximum_high_speed_s=.15))
        while clock()-at<2.:
            s=read('speed_stop_verify');healthy(s)
            if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):return False
            pose=s.joints+s.motors
            if max(abs(a-b) for a,b in zip(pose,anchor))>math.radians(.5):return False
            high=max(abs(v) for v in s.velocities)>math.radians(25)
            if high:
                since=settled_anchor=None
                if clock()-at>.15:return False
            elif all(t>at for t in s.source_times):
                if settled_anchor is None or max(abs(a-b) for a,b in zip(pose,settled_anchor))>math.radians(.15):
                    settled_anchor=pose;since=clock()
                elif clock()-since>=.5:
                    emit('SPEED_FAULT_POSITION_HOLD_VERIFIED_TASK_STOPPED',s);return True
            sleep(.02)
    except Exception as e:emit('SPEED_FAULT_HOLD_NOT_VERIFIED',repr(e))
    return False


def stop_tracking_with_position_hold(exc,read,port,*,clock,sleep,emit,target_from_snapshot=None):
    """Modern official ROS driver's measured-position stop, with verification.

    Only a positively identified tracking error qualifies. Does not swallow a
    hardware error, lost feedback, excessive velocity, or promise no-fall under
    every fault. Failed verification leaves fallback handling to the caller.
    """
    if not isinstance(exc,TrackingDeviation):return False
    try:
        s=read('tracking_stop_feedback');healthy(s)
        if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):return False
        if max(abs(v) for v in s.velocities)>math.radians(25):return False
        target=bounded(target_from_snapshot(s) if target_from_snapshot else s.joints)
        anchor=s.joints+s.motors
        port.set_speed_percent(1);port.set_motion_mode('j');at=clock();port.move_j(list(target))
        since=None;position=None
        while clock()-at<2.:
            s=read('tracking_stop_verify');healthy(s)
            if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):return False
            if (max(abs(v) for v in s.velocities)>math.radians(25)
                or max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.5)):
                return False
            if all(t>at for t in s.source_times):
                pose=s.joints+s.motors
                if position is None or max(abs(a-b) for a,b in zip(pose,position))>math.radians(.1):
                    position=pose;since=clock()
                elif clock()-since>=.5:
                    emit('TRACKING_STOP_POSITION_HOLD_VERIFIED_NO_DAMPING',s);return True
            sleep(.02)
        return False
    except Exception as error:
        emit('TRACKING_STOP_POSITION_HOLD_UNVERIFIED',repr(error));return False



def _retain_quantized_sdk_endpoint_timeout(read,port,*,clock,sleep,emit,target_from_snapshot):
    """Best-effort measured-position hold after SDK *endpoint* timeout only.

    Never equates position stability with a certified torque/physical stop.
    It rejects missing/unfresh CAN, real encoder/controller drift, loss of
    enable/CAN-J, invalid target, and hard raw speed violations.  The known
    0.001-rad motor quantization and uncorroborated raw speed spikes are NOT
    sufficient alone to remove holding torque.  Callers must abort the task
    regardless of whether this hold is verified.
    """
    from .sdk_checked_waypoints import endpoint_still_within_window
    from .velocity_monitor import CORRIDOR_DEG, MOTOR_PERIOD_S
    from .motion_speed import limits

    # Reuse the existing SDK-hover hard speed envelope, not an arbitrary
    # extra permissive motor-speed threshold.
    hard_speed = math.radians(limits(5, 'transit')['rate_deg_s']
                              + CORRIDOR_DEG / MOTOR_PERIOD_S)
    max_fresh_gap = .15
    prior_times = None
    prior_at = None
    anchor = None

    def sample(phase):
        nonlocal prior_times, prior_at, anchor
        s = read(phase)
        healthy(s)
        if (len(s.enabled) != 6 or not all(s.enabled)
            or (s.ctrl_mode,s.motion_mode,s.teach_status)!=(1,1,0)
            or len(s.source_times)!=16 or len(s.motor_interval_max_s)!=6
            or not all(math.isfinite(v) for v in
                       s.joints+s.motors+s.velocities+s.source_times+s.motor_interval_max_s)
            or any(not 0 < gap <= max_fresh_gap for gap in s.motor_interval_max_s)
            or max(abs(v) for v in s.velocities) > hard_speed):
            raise RuntimeError('SDK timeout hold: unsafe or incomplete CAN telemetry')
        now=clock()
        if (any(not 0 <= now-t <= .3 for t in s.source_times)
            or (prior_at is not None and now-prior_at > max_fresh_gap)
            or (prior_times is not None
                and any(t <= old for t,old in zip(s.source_times,prior_times)))):
            raise RuntimeError('SDK timeout hold: CAN sources not continuously fresh')
        pose=s.joints+s.motors
        if anchor is None:
            anchor=pose
        elif not endpoint_still_within_window(s,anchor):
            raise RuntimeError('SDK timeout hold: controller or motor drift')
        prior_times=tuple(s.source_times)
        prior_at=now
        return s

    try:
        start=clock()
        while clock()-start<.3:
            s=sample('sdk_timeout_hold_preflight')
            # A currently measured target may be used only when it matches the
            # controller-reported position; never send a distant pending goal.
            target=bounded(target_from_snapshot(s) if target_from_snapshot else s.joints)
            if max(abs(a-b) for a,b in zip(target,s.joints))>math.radians(.25):
                raise RuntimeError('SDK timeout hold target differs from measured joint pose')
            sleep(.02)
        # The SDK pose-hold request is NOT a physical-stop certification.  The
        # 1% command mirrors the existing stationary-timeout hold approach.
        port.set_speed_percent(1)
        port.set_motion_mode('j')
        port.move_j(list(target))
        emit('SDK_TIMEOUT_MEASURED_POSITION_HOLD_REQUESTED',dict(
            task_aborted=True, controller_window_deg=.12, motor_window_deg=.15))
        start=clock()
        while clock()-start<1.:
            sample('sdk_timeout_position_hold')
            sleep(.02)
        emit('TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING',s)
        emit('SDK_TIMEOUT_POSITION_FEEDBACK_STABLE_TASK_ABORTED',dict(
            hardware_torque_not_certified=True, task_aborted=True))
        return True
    except Exception as error:
        emit('SDK_TIMEOUT_POSITION_HOLD_NOT_VERIFIED',repr(error))
        return False

def retain_stationary_timeout(exc,read,port,*,clock,sleep,emit,
                              target_from_snapshot=None,quantized_sdk_endpoint=False):
    # Only an ordinary deadline with live, stationary telemetry qualifies.
    # Interrupts, path violations, hardware faults and feedback loss do not.
    if not isinstance(exc,TimeoutError):
        return False
    if quantized_sdk_endpoint:
        # Never expand this exception to other timeouts, stages or unsafe
        # tracking errors.  The normal task is always aborted after holding.
        if str(exc) != 'SDK waypoint endpoint not stable; no retry':
            return False
        return _retain_quantized_sdk_endpoint_timeout(
            read,port,clock=clock,sleep=sleep,emit=emit,
            target_from_snapshot=target_from_snapshot)
    try:
        anchor=None
        fast_since=[None]*6
        def stationary_velocity(s):
            for i,v in enumerate(s.velocities):
                speed=abs(v)
                if speed>math.radians(25):return False
                if speed>math.radians(.5):
                    if fast_since[i] is None:fast_since[i]=clock()
                    if clock()-fast_since[i]>=.2:return False
                else:fast_since[i]=None
            return True
        until=clock()+.3
        while clock()<until:
            s=read('timeout_hold_precheck'); healthy(s)
            if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1): return False
            if not stationary_velocity(s): return False
            bounded(target_from_snapshot(s) if target_from_snapshot else s.joints)
            pose=s.joints+s.motors
            if anchor is None: anchor=pose
            if max(abs(a-b) for a,b in zip(pose,anchor))>math.radians(.15): return False
            sleep(.02)
        # Replace the unsatisfied target with the fresh measured position.
        # This is the official modern-driver stop approach, not 0x150 damping.
        target=bounded(target_from_snapshot(s) if target_from_snapshot else s.joints)
        port.set_speed_percent(1); port.set_motion_mode('j'); port.move_j(list(target))
        until=clock()+1.
        while clock()<until:
            s=read('timeout_position_hold'); healthy(s)
            if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1): return False
            if (max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.15)
                or not stationary_velocity(s)): return False
            sleep(.02)
        emit('TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING',s)
        return True
    except Exception as hold_error:
        emit('TIMEOUT_POSITION_HOLD_NOT_VERIFIED',repr(hold_error))
        return False


SPEED_STOP_STAGES=frozenset(('tabletop-hover','tabletop-observe','tabletop-descent',
    'protected-first-grasp','protected-carry-return','cube-approach'))


def stop_moving_speed_event(exc,history,read,port,*,clock,sleep,emit,target_from_snapshot=None):
    """Abort and verify braking/holding for healthy bounded moving telemetry.

    Distinct from stationary speed-disagreement review: does NOT classify a
    raw speed violation as false, approve continued motion or retry a task.
    Genuine drive/communication faults and failed braking verification remain
    faults. Hardware commissioning of this response is separate from unit tests.
    """
    if not isinstance(exc,ReportedSpeedLimitExceeded):return False
    try:
        now=clock();recent=[s for s in list(history) if now-.15<=min(s.source_times[1:4])<=now]
        if len(recent)<6:return False
        for s in recent:
            healthy(s)
            if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode,s.teach_status)!=(1,1,0)
                or len(s.source_times)!=16 or any(not 0<=now-t<=.3 for t in s.source_times)
                or not all(math.isfinite(v) for v in s.joints+s.motors+s.velocities)):return False
        first,last=recent[0],recent[-1]
        if min(last.source_times[1:4])-min(first.source_times[1:4])<.1 or now-max(last.source_times[1:4])>.03:return False
        # Bound the history to the normal 5deg/s reference over150ms plus
        # its existing 0.25deg lead. A large discontinuity is not a brake proof.
        if max(max(s.joints[i] for s in recent)-min(s.joints[i] for s in recent) for i in range(6))>math.radians(1):return False
        if max(max(s.motors[i] for s in recent)-min(s.motors[i] for s in recent) for i in range(6))>math.radians(1):return False
        anchor_sample=read('moving_speed_stop_preflight');healthy(anchor_sample)
        if not all(anchor_sample.enabled) or (anchor_sample.ctrl_mode,anchor_sample.motion_mode)!=(1,1):return False
        anchor=anchor_sample.joints+anchor_sample.motors
        if max(abs(a-b) for a,b in zip(anchor,last.joints+last.motors))>math.radians(.25):return False
        target=bounded(target_from_snapshot(anchor_sample) if target_from_snapshot else anchor_sample.joints)
        # Same documented target-before-mode ordering; request a hold, not 0x150.
        port.set_speed_percent(1);at=clock();port.move_j(list(target));port.set_motion_mode('j')
        emit('MOVING_SPEED_FAULT_BRAKE_REQUESTED_TASK_ABORTED',dict(
            raw_speed_not_ignored=True,maximum_braking_displacement_deg=.5,maximum_high_speed_s=.15))
        since=settled=None
        while clock()-at<2.:
            s=read('moving_speed_stop_verify');healthy(s)
            if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):return False
            pose=s.joints+s.motors
            if max(abs(a-b) for a,b in zip(pose,anchor))>math.radians(.5):return False
            if max(abs(v) for v in s.velocities)>math.radians(25):
                since=settled=None
                if clock()-at>.15:return False
            elif all(t>at for t in s.source_times):
                if settled is None or max(abs(a-b) for a,b in zip(pose,settled))>math.radians(.15):
                    settled=pose;since=clock()
                elif clock()-since>=.5:
                    emit('MOVING_SPEED_FAULT_HOLD_VERIFIED_TASK_STOPPED',s);return True
            sleep(.02)
    except Exception as e:emit('MOVING_SPEED_FAULT_HOLD_UNVERIFIED',repr(e))
    return False
