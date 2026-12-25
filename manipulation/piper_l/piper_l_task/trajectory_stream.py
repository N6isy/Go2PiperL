"""Time-interpolated position trajectory, matching the D1/ROS trajectory seam.

Does not collapse a multi-axis path into a point-to-point move_j. Sends small
position setpoints at the versioned rate without endpoint dwell at each sample. The
caller owns the independent CAN watchdog, firmware gate and collision proof.
Not hardware commissioned; the CLI keeps execution separately blocked.
"""
import math
from .bench_home import healthy
from .bench_failure import TrackingDeviation, ReportedSpeedLimitExceeded, RequestedTrajectoryStop, InjectedJ5SpeedFault


def validate_short_commissioning(plan):
    if plan.get('purpose')!='TRAJECTORY_STREAM_SHORT_COMMISSIONING' or plan.get('execution_mode')!='timed_stream':
        raise ValueError('only explicit short stream commissioning path accepted')
    start=plan['start_joints_rad'];goals=plan['command_joints_rad']
    if len(start)!=6 or not 1<=len(goals)<=40 or abs(math.degrees(start[0])-90)>.15:
        raise ValueError('commissioning requires left observation-fold start')
    if (max(abs(start[i]) for i in (1,2,3,5))>math.radians(.15)
        or min(abs(start[4]),abs(start[4]-math.radians(15)))>math.radians(.15)):
        raise ValueError('verified folded or15degree observation start required')
    for q in goals:
        if len(q)!=6 or not all(math.isfinite(v) for v in q):raise ValueError('finite6-axis targets required')
        if (max(abs(a-b) for a,b in zip(q,start))>math.radians(2)+1e-9
            or any(abs(q[i]-start[i])>1e-9 for i in (0,3,5))
            or not -.00001<=q[1]-start[1]<=math.radians(2)+1e-9
            or not -math.radians(2)-1e-9<=q[2]-start[2]<=.00001
            or not -.00001<=q[4]-start[4]<=math.radians(1)+1e-9):
            raise ValueError('short-path physical envelope exceeded')
    if max(abs(a-b) for a,b in zip(goals[-1],start))>1e-9:raise ValueError('short commissioning must return to start')


def distance_to_polyline(q,points):
    best=math.inf
    for a,b in zip(points,points[1:]):
        d=[y-x for x,y in zip(a,b)];length=sum(v*v for v in d)
        t=min(1.,max(0.,sum((v-x)*k for v,x,k in zip(q,a,d))/length)) if length>1e-20 else 0.
        best=min(best,max(abs(v-(x+t*k)) for v,x,k in zip(q,a,d)))
    return best


def transient_view_decision(ready, now, since, grace_s):
    """Pure decision: ready, pause without new target, or abort."""
    if ready:
        return "ready", None
    if since is None:
        since = now
    if now - since < grace_s:
        return "pause", since
    return "abort", since


def follow(policy,start,goals,snapshot,*,target_then_mode=False,readiness=None):
    # Explicit offline-reviewable alternate backend.  The original controller
    # remains in place until the SDK adapter receives hardware qualification.
    if getattr(policy, 'use_sdk_checked_waypoints', False):
        from .sdk_checked_waypoints import follow as sdk_follow
        return sdk_follow(policy, start, goals, snapshot,
            target_then_mode=target_then_mode, readiness=readiness)
    """Versioned timed reference, with a0.25degree maximum command lead.

    target_then_mode preserves the first-target synchronization only. Reissuing
    a mode command throughout the position stream is not a trajectory update.
    Loss of CAN/J mode is still rejected on every feedback read.
    """
    points=[tuple(start)]+[tuple(v) for v in goals]
    selector=getattr(policy,'native_request_selector',None)
    if selector is not None:
        from .sdk_native_motion import execute
        request=selector(points,getattr(policy,'stream_phase','transit'))
        if request.get('backend')=='sdk_native':
            return execute(policy,request,snapshot,authorize=getattr(policy,'native_path_authorizer',None))
        if request.get('backend')!='checked_stream':
            raise ValueError('unsupported selected motion backend; no silent native/stream substitution')
        policy.emit('CHECKED_STREAM_BACKEND_SELECTED',dict(reason=request.get('reason')))
    from .motion_speed import reference,limits
    percent=getattr(policy,'speed_percent',1);phase=getattr(policy,'stream_phase','transit')
    config=limits(percent,phase)
    schedule,config=reference(start,goals,percent,phase) if percent!=1 else (None,config)
    policy.emit('TRAJECTORY_SPEED_PROFILE',config)
    rate=math.radians(config['rate_deg_s']);dt=config['period_s'];lead=math.radians(.25)
    cursor=0
    index=1;fraction=0.;last_target=tuple(start);s=snapshot
    at=progress_at=policy.clock();motor_anchor=s.motors
    ctrl_anchor=policy.reference.estimate(s)
    from .incremental_agreement import IncrementalAgreement
    agreement=IncrementalAgreement(s,ctrl_anchor,at,config['rate_deg_s'])
    length=sum(max(abs(a-b) for a,b in zip(x,y)) for x,y in zip(points,points[1:]))
    deadline=at+min(600.,10.+4*(config.get('duration_s',length/rate)))
    last_observed=snapshot
    def check(s):
        nonlocal progress_at,motor_anchor,last_observed
        last_observed=s
        healthy(s)
        if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):raise RuntimeError('stream control/enable fault')
        speed_ready=policy.check_speed(s,reference_rate_deg_s=config['rate_deg_s'])
        q=policy.reference.estimate(s)
        if distance_to_polyline(q,points)>math.radians(.5):raise TrackingDeviation('stream feedback left checked path')
        comparison=agreement.observe(s,q,policy.clock())
        if comparison['verdict']=='stop':
            policy.emit('INCREMENTAL_AGREEMENT_STOP',comparison)
            policy.emit('INCREMENTAL_AGREEMENT_FAULT_SNAPSHOT',s)
            raise TrackingDeviation('stream controller/encoder incremental disagreement: '+comparison['reason'])
        if comparison['verdict']=='pending' and comparison['first']:
            policy.emit('INCREMENTAL_AGREEMENT_PENDING',comparison)
        if comparison.get('resolved'):policy.emit('INCREMENTAL_AGREEMENT_RESOLVED',comparison)
        speed_ready=speed_ready and comparison['verdict']=='ok'
        tracking_error = max(policy.reference.endpoint_errors(s,last_target))
        needs_progress = tracking_error > math.radians(.15)

        if not needs_progress:
            # No significant tracking demand:
            # start a fresh progress window.
            progress_at = policy.clock()
            motor_anchor = s.motors
        elif max(
            abs(a-b) for a, b in zip(s.motors, motor_anchor)
        ) >= math.radians(.1):
            # Encoder progress observed.
            progress_at = policy.clock()
            motor_anchor = s.motors
        elif policy.clock() - progress_at > 3.:
            policy.emit('STREAM_ENCODER_PROGRESS_TIMEOUT',dict(
                target_deg=list(map(math.degrees,last_target)),
                controller_deg=list(map(math.degrees,s.joints)),
                inferred_deg=list(map(math.degrees,q)),
                motor_deg=list(map(math.degrees,s.motors)),
                error_deg=math.degrees(tracking_error)))
            raise TrackingDeviation(
                'stream has no encoder progress'
            )
        policy.reference.rebase_nonzero(s)
        return q,speed_ready
    from .sdk_native_joint import eligible,follow as native_joint
    if (getattr(policy,'native_joint_qualified',False) and eligible(points) and not getattr(policy,'commission_controlled_stop',False)
        and not getattr(policy,'commission_speed_fault_stop',False)):
        last_target=points[-1]
        result=native_joint(policy,points,snapshot,check,readiness=readiness,
            target_then_mode=target_then_mode,rate=rate)
        if result is not None:return result
        last_target=tuple(start)
    camera_stale_since = None
    while cursor<len(schedule) if schedule is not None else index<len(points):
        if policy.clock()>deadline:raise TimeoutError('stream trajectory deadline; no retry')
        policy.phase='trajectory_stream';s=policy.read(policy.phase);q,speed_ready=check(s)
        policy.emit('trajectory_stream_feedback',s)
        if ((getattr(policy,'commission_controlled_stop',False) or getattr(policy,'commission_speed_fault_stop',False))
            and policy.clock()-at>=.5
            and max(abs(a-b) for a,b in zip(s.motors,snapshot.motors))>=math.radians(.05)):
            if getattr(policy,'commission_speed_fault_stop',False):
                policy.emit('MOVING_SOFTWARE_J5_FAULT_REQUESTED_RAW_STATE',s)
                raise InjectedJ5SpeedFault('explicit software fault injection during bounded motion')
            policy.emit('COMMISSIONING_STOP_REQUESTED_DURING_MOTION',s)
            raise RequestedTrajectoryStop('operator-authorized controlled stop test')
        # Object-relative approaches require the live view by default. A fixed
        # recovery can supply its own readiness predicate; CAN/path/encoder
        # checks above remain mandatory in either case.
        camera_ok = (
            readiness() if readiness is not None
            else policy.port.tabletop_view_ready()
        )
        previous_stale_since = camera_stale_since
        camera_action, camera_stale_since = transient_view_decision(
            camera_ok,
            policy.clock(),
            camera_stale_since,
            .25 if getattr(policy, 'allow_transient_view_pause', False) else 0.
        )
        if camera_action == 'pause':
            if previous_stale_since is None:
                policy.emit(
                    'CAMERA_TRANSIENT_PAUSE_NO_NEW_TARGET',
                    {'maximum_pause_s': .25}
                )
            # Keep reading real CAN on every iteration.
            # Do not advance trajectory or issue another move_j.
            policy.sleep(dt)
            continue
        if camera_action == 'abort':
            raise TrackingDeviation(
                'camera lost while streaming; replace pending goal with measured hold'
            )
        if previous_stale_since is not None:
            policy.emit('CAMERA_TRANSIENT_RECOVERED', {
                'pause_duration_s': policy.clock() - previous_stale_since
            })
        if not speed_ready:
            # No new target while an isolated sample is being classified.
            # Last checked target is at most the existing0.25deg lead away.
            policy.sleep(dt);continue
        # Freeze the virtual clock when feedback is behind, rather than letting
        # a timed reference run arbitrarily far ahead of the actual robot.
        if max(abs(a-b) for a,b in zip(q,last_target))<=lead:
            if schedule is not None:
                candidate=schedule[cursor]
                if max(abs(a-b) for a,b in zip(q,candidate))>lead:
                    policy.sleep(dt);continue
                last_target=candidate;cursor+=1
                if cursor==len(schedule):index=len(points)
            else:
                a,b=points[index-1],points[index]
                duration=max(dt,max(abs(y-x) for x,y in zip(a,b))/rate)
                fraction=min(1.,fraction+dt/duration)
                last_target=tuple(x+fraction*(y-x) for x,y in zip(a,b))
                if fraction>=1.:index+=1;fraction=0.
            policy.call('move_j',list(last_target))
            if target_then_mode:
                policy.call('set_motion_mode','j')
                target_then_mode=False
        policy.sleep(dt)
    sent_at=policy.clock()
    def arrived(s):
        q,speed_ready=check(s)
        arrived=speed_ready and max(policy.reference.endpoint_errors(s,goals[-1]))<=math.radians(.15)
        if arrived and max(abs(a-b) for a,b in zip(q,goals[-1]))>math.radians(.15):
            policy.emit('ZERO_ENDPOINT_WITHIN_FEEDBACK_RESOLUTION',dict(
                inferred_residual_deg=list(map(math.degrees,(a-b for a,b in zip(q,goals[-1])))),
                goal_tolerance_deg=.15,
                encoder_difference_resolution_deg=math.degrees(policy.reference.delta_quantization_rad)))
        return arrived
    try:
        return policy.wait(arrived,timeout=8.,after=sent_at)
    except TimeoutError:
        # Capture the final observed state without another read or control
        # command. Arrival failure is not proof of either a bad target or noise.
        observed=last_observed
        policy.emit('STREAM_ARRIVAL_TIMEOUT',dict(
            target_deg=list(map(math.degrees,goals[-1])),
            controller_deg=list(map(math.degrees,observed.joints)),
            motor_deg=list(map(math.degrees,observed.motors)),
            raw_velocity_deg_s=list(map(math.degrees,observed.velocities)),
            error_deg=list(map(math.degrees,policy.reference.endpoint_errors(observed,goals[-1]))),
            timeout_s=8.,holding_verified=False))
        raise
