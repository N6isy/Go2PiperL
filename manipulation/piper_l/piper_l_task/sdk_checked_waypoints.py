"""Small MOVE_J waypoint adapter for a collision-checked multi-axis path.

The vendor SDK owns the servo/controller.  This adapter does *not* invent an
alternative Cartesian path or collapse a MoveIt polyline to one target: the
SDK only exposes joint targets, so a checked multi-axis polyline still needs
bounded intermediate targets.  The only runtime checks here are CAN/SDK health,
controller/encoder agreement with the checked path and measured endpoint dwell.

No HTTP, image inference, joint-speed classifier, controller reset, gripper
operation, automatic retry or fallback to a different motion mode occurs here.
Hardware behavior (including stop/hold) is NOT certified by offline tests.
"""
from dataclasses import dataclass
import math
import os
from typing import Callable

from .bench_failure import TrackingDeviation
from .bench_calibration_wrist import CalibrationObservationUnavailable
from .bench_home import healthy
from .lifecycle import bounded
from .motion_speed import reference
from .near_zero_feedback import NearZeroReference
from .trajectory_stream import distance_to_polyline

_PATH_TUBE = math.radians(3.0)
_LEAD = math.radians(2.0)
_TARGET_TOL = math.radians(1.0)
_ENCODER_TOL = math.radians(1.5)
_START_TOL = math.radians(1.0)
# The hardware motor-position report is quantized in 0.001 rad increments
# (0.0573 deg per tick).  Keep helper windows for backwards compatibility,
# while SDK follow() relies on official motion_status + controller joints.
_CONTROLLER_STILL_TOL = math.radians(.12)
_MOTOR_STILL_TOL = math.radians(.20)
_ARRIVAL_TIGHT_TOL = math.radians(.20)
_ENDPOINT_DWELL_S = .25
_ENDPOINT_MAX_FRESH_GAP_S = .3


def _effective_sdk_speed(base_percent, phase):
    """Map logical speed profile to SDK percent; override via PIPER_SDK_SPEED_PERCENT."""
    if base_percent == 1:
        return 1
    raw = os.environ.get('PIPER_SDK_SPEED_PERCENT', '35').strip()
    try:
        speed = int(raw)
    except ValueError:
        speed = 35
    speed = max(5, min(40, speed))
    if phase in ('descent', 'fine', 'replace'):
        return min(speed, 15)
    if phase == 'lift':
        return min(speed, 22)
    if phase in ('carry', 'return_to_lift', 'retreat'):
        return min(speed, 30)
    return speed


def compiled_path_distance(points):
    """Same global six-axis path-tube geometry, with immutable segment arrays.

    This is NOT a shortcut to just the next waypoint: every segment of the
    original collision-reviewed path is still examined at each CAN feedback.
    The scalar fallback matches the pre-existing implementation when NumPy is
    unavailable in the selected SDK runtime.
    """
    try:
        import numpy as np
    except ImportError:
        return lambda q: distance_to_polyline(q, points)
    a = np.asarray(points[:-1], dtype=np.float64)
    b = np.asarray(points[1:], dtype=np.float64)
    if a.ndim != 2 or b.shape != a.shape or a.shape[1] != 6 or not len(a):
        raise ValueError('reviewed path requires at least one six-axis segment')
    d = b-a
    length2 = np.einsum('ij,ij->i', d, d)
    nonzero = length2 > 1e-20
    denominator = np.where(nonzero, length2, 1.)

    def distance(q):
        actual = np.asarray(q, dtype=np.float64)
        if actual.shape != (6,) or not bool(np.all(np.isfinite(actual))):
            raise ValueError('nonfinite six-axis feedback')
        delta = actual[None, :] - a
        projection = np.clip(np.einsum('ij,ij->i', delta, d) / denominator, 0., 1.)
        projection = np.where(nonzero, projection, 0.)
        return float(np.min(np.max(np.abs(delta-projection[:, None]*d), axis=1)))
    return distance


def raw_increment_errors(snapshot, previous_joints, previous_motors):
    # Compare independent feedback reports, not the mixed near-zero estimate.
    return tuple(
        abs((a-b)-(m-n))
        for a,b,m,n in zip(
            snapshot.joints, previous_joints,
            snapshot.motors, previous_motors)
    )


def endpoint_still_within_window(snapshot, reference_pose):
    """Quantization-aware bounded drift, not a speed-report classifier.

    Controller joint positions and absolute motor positions have different
    offsets.  Each is compared only to its own fresh endpoint reference.
    Does not certify physical stop/holding torque during a hardware fault.
    """
    joints, motors = reference_pose[:6], reference_pose[6:]
    return (max(abs(a-b) for a,b in zip(snapshot.joints, joints))
            <= _CONTROLLER_STILL_TOL
            and max(abs(a-b) for a,b in zip(snapshot.motors, motors))
            <= _MOTOR_STILL_TOL)


def arrival_evidence(snapshot, goal, estimate):
    """SDK joint target plus inferred pose; encoder *motion* verified separately.

    Do not incorrectly treat the motor absolute position as another joint
    encoder: motor and controller report different offsets on the real PiPER.
    """
    raw = tuple(snapshot.joints)
    return (max(abs(a-b) for a,b in zip(raw,goal)) <= _TARGET_TOL
            and max(abs(a-b) for a,b in zip(estimate,goal)) <= _ENCODER_TOL)


def terminal_zero_tail(schedule, goal):
    """First index after which each exact-zero axis stays in the path tube."""
    starts = [0 if abs(value) < 1e-12 else len(schedule) for value in goal]
    for index, target in enumerate(schedule):
        for axis, value in enumerate(target):
            if abs(value) > _PATH_TUBE:
                starts[axis] = max(starts[axis], index + 1)
    return starts


def settled_zero_axes(snapshot, estimate, target_index, tail_start):
    return tuple(axis for axis, (raw, inferred) in enumerate(zip(snapshot.joints, estimate))
                 if target_index >= tail_start[axis] and abs(raw) < 1e-12
                 and abs(inferred) <= (
                     _TARGET_TOL + NearZeroReference.delta_quantization_rad))


def pacing_error(errors, already_at_zero):
    # This axis can finish its remaining micro-waypoints early, provided it
    # still tracks inside the original checked path and the same path tube.
    return max((0. if i in already_at_zero and error <= _PATH_TUBE else error)
               for i,error in enumerate(errors))


@dataclass(frozen=True)
class PreparedWaypoints:
    points: tuple
    percent: int
    phase: str
    schedule: tuple
    config: tuple
    path_distance: Callable
    zero_tail: tuple | None


def prepare_waypoints(start, goals, percent, phase):
    if not goals:
        raise ValueError('at least one reviewed waypoint is required')
    points = tuple(tuple(bounded(q)) for q in (start, *goals))
    schedule, config = reference(points[0], points[1:], percent, phase)
    zero_tail = tuple(terminal_zero_tail(schedule, points[-1])) if phase == 'carry' else None
    return PreparedWaypoints(points, percent, phase, tuple(schedule), tuple(config.items()),
                             compiled_path_distance(points), zero_tail)


def follow(policy, start, goals, snapshot, *, target_then_mode=False, readiness=None):
    """Execute a previously reviewed MoveIt joint polyline through SDK MOVE_J.

    Does NOT perform collision screening itself.  It is called only after the
    existing manifest, current-start, gripper and collision checks.  By default
    callers must explicitly opt into this not-yet-hardware-qualified backend.
    """
    if not goals:
        raise ValueError('at least one reviewed waypoint is required')
    points = tuple(tuple(bounded(q)) for q in (start, *goals))
    # This adapter is authorized only for a reviewed NO-CONTACT hover path.
    # The caller has already obtained fresh, joint-synchronized RGB-D and
    # collision-checked the complete fixed geometric path.  A separate
    # asynchronous HTTP status probe is NOT evidence of path deviation and
    # must not turn one transient 150-ms camera HTTP timeout into a tracking
    # fault or a hardware damping stop.  Require fresh vision again at the
    # *next* vision-dependent task boundary, not inside the joint servo.
    # CAN, controller mode, enables, start/encoder agreement, checked-path
    # deviation and endpoint stability remain mandatory below.
    # Preserve an explicitly supplied upstream readiness requirement, if any.
    # The normal no-contact SDK route supplies no such predicate; it must not
    # implicitly call the asynchronous camera HTTP status monitor here.
    if readiness is not None and not readiness():
        raise CalibrationObservationUnavailable(
            'explicit SDK no-contact readiness unavailable before target')
    healthy(snapshot)
    if not all(snapshot.enabled) or (snapshot.ctrl_mode, snapshot.motion_mode) != (1, 1):
        raise RuntimeError('SDK waypoint entry requires enabled CAN/J')
    if max(abs(a-b) for a,b in zip(snapshot.joints, points[0])) > _START_TOL:
        raise TrackingDeviation('SDK waypoint start differs from checked path')

    percent = policy.speed_percent
    phase = getattr(policy, 'stream_phase', 'transit')
    sdk_speed = _effective_sdk_speed(percent, phase)
    prepared = getattr(policy, 'prepared_sdk_paths', {}).get(phase)
    if prepared is None:
        schedule, config = reference(points[0], points[1:], percent, phase)
        path_distance = compiled_path_distance(points)
        tail_start = terminal_zero_tail(schedule, points[-1]) if phase == 'carry' else None
    else:
        if (prepared.points, prepared.percent, prepared.phase) != (points, percent, phase):
            raise ValueError('prepared SDK trajectory differs from the reviewed path or speed')
        schedule, config = prepared.schedule, dict(prepared.config)
        path_distance, tail_start = prepared.path_distance, prepared.zero_tail
    policy.call('set_speed_percent', sdk_speed)
    policy.call('set_motion_mode', 'j')
    mode_sent_at = policy.clock()
    mode_deadline = mode_sent_at + 1.5
    mode_stable_since = None
    while policy.clock() < mode_deadline:
        s_mode = policy.read('sdk_checked_waypoints_mode')
        healthy(s_mode)
        now_mode = policy.clock()
        fresh_mode = all(t > mode_sent_at for t in s_mode.source_times)
        if fresh_mode and all(s_mode.enabled) and (s_mode.ctrl_mode, s_mode.motion_mode) == (1, 1):
            if mode_stable_since is None:
                mode_stable_since = now_mode
            elif now_mode - mode_stable_since >= .06:
                snapshot = s_mode
                break
        else:
            mode_stable_since = None
        policy.sleep(.015)
    else:
        raise TrackingDeviation('SDK waypoint mode did not return to CAN/J after speed update')
    policy.emit('TRAJECTORY_SPEED_PROFILE', dict(config, effective_sdk_percent=sdk_speed))
    policy.emit('SDK_CHECKED_WAYPOINTS_SELECTED', dict(
        sdk_api='move_j', source_waypoints=len(goals), sdk_targets=len(schedule),
        phase=phase, effective_sdk_percent=sdk_speed, vision_checked_at_boundary=False,
        no_redundant_camera_http_gate=True, original_polyline_preserved=True))
    dt = config['period_s']
    t0 = policy.clock()
    # Bound elapsed real time while allowing feedback-controlled setpoint pacing.
    # Never replace a deadline with an unbounded wait.
    deadline = t0 + min(600., max(15., 4 * config.get('duration_s', len(schedule) * dt) + 12.))
    start_motors = tuple(snapshot.motors)
    last_command = points[0]
    progress_joint = tuple(snapshot.joints)
    progress_motor = start_motors
    progress_at = t0
    latest = snapshot
    last_report = -math.inf

    def feedback(index):
        nonlocal latest, progress_at, progress_joint, progress_motor, last_report
        policy.phase = 'sdk_checked_waypoints'
        s = policy.read(policy.phase)
        healthy(s)
        if not all(s.enabled) or (s.ctrl_mode, s.motion_mode) != (1, 1):
            raise TrackingDeviation('SDK waypoint control/enable fault')
        q = tuple(s.joints)
        if path_distance(q) > _PATH_TUBE:
            raise TrackingDeviation('SDK waypoint controller left reviewed joint path')
        # Sanity check for a truly frozen motor during large joint motion.
        if any(abs(q_i-q_start)>math.radians(5.0) and
               abs(m_i-m_start)<math.radians(.1)
               for q_i,q_start,m_i,m_start in
               zip(q,points[0],s.motors,start_motors)):
            raise TrackingDeviation('SDK waypoint motor frozen during reported joint motion')
        zero_axes = settled_zero_axes(s,q,index,tail_start) if tail_start is not None and index<len(schedule) else ()
        pending = max(abs(a-b) for a,b in zip(q, last_command)) > _TARGET_TOL
        if (not pending
            or max(abs(a-b) for a,b in zip(q, progress_joint)) >= math.radians(.1)
            or max(abs(a-b) for a,b in zip(s.motors, progress_motor)) >= math.radians(.08)):
            progress_joint = q
            progress_motor = tuple(s.motors)
            progress_at = policy.clock()
        elif policy.clock() - progress_at > 8.:
            policy.emit('SDK_WAYPOINT_NO_PROGRESS_DETAIL',dict(
                next_index=index, last_command_deg=list(map(math.degrees,last_command)),
                measured_deg=list(map(math.degrees,s.joints)),
                settled_zero_axes=list(zero_axes)))
            raise TrackingDeviation('SDK waypoint encoder has no progress')
        latest = s
        if policy.clock() - last_report >= .05:
            policy.emit('trajectory_stream_feedback', s)  # commissioning evidence
            last_report = policy.clock()
        return s, q, zero_axes

    # One SDK target per point of the speed-bounded reference.  No repeated
    # mode writes after the initial target/mode synchronization.
    for index, target in enumerate(schedule):
        while True:
            if policy.clock() > deadline:
                policy.emit('SDK_WAYPOINT_DEADLINE', dict(target_index=index,
                    target_count=len(schedule), deadline_s=deadline-t0))
                raise TimeoutError('SDK checked waypoint path deadline; no retry')
            s, q, zero_axes = feedback(index)
            if (pacing_error((abs(a-b) for a,b in zip(q,last_command)),zero_axes) <= _LEAD
                and pacing_error((abs(a-b) for a,b in zip(q,target)),zero_axes) <= _LEAD):
                break
            policy.sleep(dt)
        policy.call('move_j', list(target))
        if target_then_mode:
            policy.call('set_motion_mode', 'j')
            target_then_mode = False
        last_command = target
        if index % max(1, int(.5 / dt)) == 0:
            policy.emit('SDK_WAYPOINT_PROGRESS', dict(sent=index+1,total=len(schedule)))
        policy.sleep(dt)

    # Rely on official controller motion_status (when present) plus bounded
    # controller joint error and quantization-safe stationary dwell.
    policy.phase = 'sdk_checked_waypoint_arrival'
    settle_started = policy.clock()
    settle_deadline = min(deadline, settle_started + max(10., config['settle_s'] * 4))
    stable_since = None
    stable_pose = None
    while policy.clock() < settle_deadline:
        s, q, _ = feedback(len(schedule))
        now = policy.clock()
        motion_ok = getattr(s, 'motion_status', -1) in (0, -1)
        tol = _ARRIVAL_TIGHT_TOL if now - settle_started < 1.5 else _TARGET_TOL
        near_goal = max(abs(a-b) for a,b in zip(q, points[-1])) <= tol
        if motion_ok and near_goal:
            pose = q + tuple(s.motors)
            if (stable_pose is None
                or not endpoint_still_within_window(s, stable_pose)):
                stable_pose = pose
                stable_since = now
            elif now - stable_since >= _ENDPOINT_DWELL_S:
                policy.emit('SDK_WAYPOINT_ARRIVAL_VERIFIED', dict(
                    target_deg=list(map(math.degrees, points[-1])),
                    measured_deg=list(map(math.degrees, s.joints)),
                    motion_status=getattr(s, 'motion_status', -1),
                    controller_encoder_agree=True,
                    controller_window_limit_deg=math.degrees(_CONTROLLER_STILL_TOL),
                    motor_window_limit_deg=math.degrees(_MOTOR_STILL_TOL),
                    measured_stationary_dwell_s=now-stable_since))
                policy.reference.rebase_nonzero(s)
                return s
        else:
            stable_pose = stable_since = None
        policy.sleep(.02)
    policy.emit('SDK_WAYPOINT_ARRIVAL_NOT_VERIFIED', dict(
        target_deg=list(map(math.degrees, points[-1])),
        measured_deg=list(map(math.degrees, latest.joints)),
        encoder_deg=list(map(math.degrees, latest.motors)),
        motion_status=getattr(latest, 'motion_status', -1),
        hardware_hold_verified=False))
    raise TimeoutError('SDK waypoint endpoint not stable; no retry')
