"""Offline PiPER-L lifecycle policy. Produces intents; never opens CAN/ROS.

This is NOT a hardware backend or a safety-rated controller. Timestamps must
share the caller's monotonic clock. A future transport needs separate review.
"""
from dataclasses import dataclass
from enum import Enum
import math


class State(str, Enum):
    OBSERVING = 'observing'
    BLOCKED = 'blocked'
    READY_DISABLED = 'ready_disabled'
    READY_ENABLED = 'ready_enabled'
    RESETTING = 'resetting'
    ENABLING = 'enabling'
    CONFIGURING = 'configuring'
    ARMED = 'armed'
    MOVING = 'moving'
    PAUSING = 'pausing'
    FAULT = 'fault_latched'


@dataclass(frozen=True)
class Snapshot:
    # status + three joint-pair frames + six motor + six driver frames.
    source_times: tuple
    joints: tuple
    motors: tuple
    velocities: tuple
    enabled: tuple
    ctrl_mode: int = 0
    arm_status: int = 0
    motion_mode: int = 1
    teach_status: int = 0
    driver_fault: bool = False
    joint_fault: bool = False
    # Independent receive-thread maximum raw motor packet interval over200ms.
    # Empty means unavailable (old recordings/fake sources), never evidence of
    # continuous CAN reception. Consumer polling intervals are NOT CAN gaps.
    motor_interval_max_s: tuple = ()
    # Official controller feedback; -1 means unavailable.
    motion_status: int = -1


@dataclass(frozen=True)
class Intent:
    api: str
    value: object = None
    # No real transport consumes these intents in this implementation.


LIMITS = tuple((math.radians(lo), math.radians(hi)) for lo, hi in
               ((-150, 150), (0, 180), (-170, 0), (-127, 127),
                (-89.5, 89.5), (-170, 170)))


def vector(values):
    result = tuple(values)
    if len(result) != 6 or not all(math.isfinite(v) for v in result):
        raise ValueError('six finite joint values required')
    return result


def bounded(values):
    q = vector(values)
    if any(not lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)):
        raise ValueError('outside verified PiPER-L limits; no clamping')
    return q


class Lifecycle:
    """One owner, no automatic enable/reset/retry/resume or motion after recovery."""
    def __init__(self):
        self.state = State.OBSERVING
        self.last = None
        self.reason = ''
        self.intents = []
        self._stable = None
        self._last_times = None
        self._anchor = None
        self._deadline = None
        self._source_after = -math.inf
        self._now = -math.inf
        self._writes_authorized = False
        self._stop_requested = False
        self.target = None
        self._motor_anchor = None
        self._target_origin = None
        self._last_evidence_time = None
        self._phase_origin = None

    def _time(self, now):
        if not math.isfinite(now) or now < self._now:
            raise ValueError('monotonic time required')
        self._now = now

    def _validate(self, snap, now):
        if len(snap.source_times) != 16 or any(
                not math.isfinite(t) or not 0 <= now-t <= .3
                for t in snap.source_times):
            raise ValueError('missing/stale/future per-source feedback')
        vector(snap.joints); vector(snap.motors); vector(snap.velocities)
        if len(snap.enabled) != 6 or any(type(v) is not bool for v in snap.enabled):
            raise ValueError('six explicit enable bits required')

    @staticmethod
    def _healthy(snap):
        return (snap.arm_status == 0 and not snap.driver_fault and not snap.joint_fault
                and snap.teach_status in (0, 2) and snap.ctrl_mode in (0, 1))

    def _clear_dwell(self):
        self._stable = None
        self._anchor = None

    def _fault(self, reason):
        self.reason = reason
        self.state = State.FAULT
        self.target = None
        self._clear_dwell()
        # Cancel unsent mode/enable/target intents, not just the active target.
        self.intents[:] = [item for item in self.intents
                           if item.api == 'electronic_emergency_stop']
        if self._writes_authorized and not self._stop_requested:
            self.intents.append(Intent('electronic_emergency_stop'))
            self._stop_requested = True

    def _no_pending(self):
        if self.intents:
            raise ValueError('previous intents must be explicitly drained first')

    def _current(self, now):
        self._time(now)
        if self.last is None:
            raise ValueError('no feedback')
        self._validate(self.last, now)
        return self.last

    def _stationary(self, snap, now):
        # Compare only trusted post-recovery frames, never to pre-reset angles.
        pose = snap.joints + snap.motors
        if max(abs(v) for v in snap.velocities) > math.radians(.5):
            self._clear_dwell()
            return False
        if self._anchor is None or max(abs(a-b) for a, b in zip(pose, self._anchor)) > math.radians(.2):
            self._anchor = pose
            self._stable = now
            return False
        return now-self._stable >= .5

    def observe(self, snap, now):
        self._time(now)
        try:
            self._validate(snap, now)
        except ValueError as error:
            if self.state == State.RESETTING:
                if snap.driver_fault or snap.arm_status not in (0, 1, 5) or snap.ctrl_mode != 0:
                    self._fault('unexpected fault during reset feedback gap')
                    return
                self._clear_dwell()
                if now >= self._deadline:
                    self._fault('reset feedback timeout')
            else:
                self._fault(str(error))
            return
        # Recovered telemetry NEVER clears a fault latch or resumes commands.
        self.last = snap
        if self.state == State.FAULT:
            return
        if self._deadline is not None and now >= self._deadline and self.state in (
                State.RESETTING, State.ENABLING, State.CONFIGURING,
                State.MOVING, State.PAUSING):
            self._fault('bounded phase timeout; no retry')
            return
        # A new fault status must not wait for every lower-rate frame to advance.
        if self.state != State.RESETTING and not self._healthy(snap):
            self._fault('controller/driver/teaching fault')
            return
        if self.state in (State.ARMED, State.MOVING, State.PAUSING) and (
                snap.ctrl_mode != 1 or snap.motion_mode != 1 or not all(snap.enabled)):
            self._fault('CAN/J/enable lost during armed control')
            return
        if self.state in (State.ARMED, State.MOVING, State.PAUSING, State.CONFIGURING, State.ENABLING):
            try:
                bounded(snap.joints)
            except ValueError as error:
                self._fault(str(error))
                return
        if self.state in (State.ENABLING, State.CONFIGURING, State.ARMED) and self._phase_origin is not None:
            if max(abs(a-b) for a, b in zip(snap.joints+snap.motors,
                                           self._phase_origin)) > math.radians(.5):
                self._fault('unexpected pose change outside commanded motion')
                return
        if self.state == State.RESETTING:
            if snap.ctrl_mode != 0:
                self._fault('reset unexpectedly left standby')
                return
            if not self._healthy(snap):
                if snap.arm_status in (0, 1, 5) and not snap.driver_fault:
                    self._clear_dwell()
                    return
                self._fault('unexpected reset fault')
                return
        if any(t <= self._source_after for t in snap.source_times):
            self._clear_dwell()
            return
        if self._last_times is not None:
            if any(t < previous for t, previous in zip(snap.source_times, self._last_times)):
                self._fault('source timestamp regression')
                return
            if not all(t > previous for t, previous in zip(snap.source_times, self._last_times)):
                # A repeated low-rate driver frame cannot add dwell evidence.
                return
        self._last_times = snap.source_times
        if self._last_evidence_time is not None and now-self._last_evidence_time > .3:
            self._clear_dwell()
        self._last_evidence_time = now
        try:
            bounded(snap.joints)
        except ValueError as error:
            if self.state in (State.MOVING, State.PAUSING, State.ARMED, State.CONFIGURING, State.ENABLING):
                self._fault(str(error))
            else:
                self.state = State.BLOCKED
                self.reason = str(error)
                self._clear_dwell()
            return
        if self.state == State.CONFIGURING:
            # 0xFF is allowed only as a bounded SDK speed-setting transition.
            # No target is permitted until CAN/MOVE_J is explicitly confirmed.
            if snap.ctrl_mode != 1 or snap.motion_mode != 1 or not all(snap.enabled):
                self._clear_dwell()
                return
            if self._stationary(snap, now):
                self.state = State.ARMED
                self._phase_origin = snap.joints+snap.motors
            return
        if self.state in (State.ARMED, State.MOVING, State.PAUSING):
            if snap.ctrl_mode != 1 or snap.motion_mode != 1 or not all(snap.enabled):
                self._fault('CAN/J/enable lost during armed control')
                return
            if self.state == State.ARMED:
                return
            tolerances = tuple(math.radians(1.5 if abs(t-o)>1e-8 else .5)
                               for t, o in zip(self.target, self._target_origin))
            if any(abs(a-b)>tol for a,b,tol in zip(snap.joints,self._target_origin,tolerances)) or any(
                    abs(a-b)>tol for a,b,tol in zip(snap.motors,self._motor_anchor,tolerances)):
                self._fault('small-probe envelope exceeded')
                return
            controller_error = max(abs(a-b) for a, b in zip(snap.joints, self.target))
            motor_error = max(abs((a-b)-(target-origin)) for a, b, target, origin in
                              zip(snap.motors, self._motor_anchor, self.target, self._target_origin))
            if max(controller_error, motor_error) > math.radians(.25):
                self._clear_dwell()
                return
            if self._stationary(snap, now):
                self.state = State.ARMED
                self.target = None
                self._phase_origin = snap.joints+snap.motors
            return
        if self.state == State.ENABLING and not all(snap.enabled):
            self._clear_dwell()
            return
        if not (all(snap.enabled) or not any(snap.enabled)):
            self.state = State.BLOCKED
            self.reason = 'mixed enable bits'
            self._clear_dwell()
            return
        if self._stationary(snap, now):
            self.state = State.READY_ENABLED if all(snap.enabled) else State.READY_DISABLED
            self.reason = ''
            # Ready does not grant motion authority or prove holding force.

    def request_reset(self, now, *, authorized=False, supported=False):
        snap = self._current(now)
        if not authorized or not supported:
            raise PermissionError('reset requires current authorization and physical support')
        self._no_pending()
        if snap.ctrl_mode != 0 or self.state in (State.RESETTING, State.ENABLING, State.CONFIGURING, State.MOVING, State.PAUSING):
            raise ValueError('reset requires stopped standby, not an active phase')
        self._writes_authorized = True
        self._stop_requested = False
        self.intents.append(Intent('reset'))
        self.state = State.RESETTING
        self._deadline = now+10.
        self._source_after = now
        self._last_times = None
        self._last_evidence_time = None
        self._phase_origin = None
        self.target = None
        self._clear_dwell()

    def request_enable(self, now, *, authorized=False, supported=False):
        snap = self._current(now)
        if not authorized or not supported:
            raise PermissionError('enable requires current authorization and support')
        self._no_pending()
        if self.state != State.READY_DISABLED or not self._healthy(snap):
            raise ValueError('not ready for enable; no automatic recovery')
        bounded(snap.joints)
        self._writes_authorized = True
        self._stop_requested = False
        self.intents.append(Intent('enable', 255))
        self.state = State.ENABLING
        self._deadline = now+5.
        self._phase_origin = snap.joints+snap.motors
        self._clear_dwell()

    def prepare_motion(self, now, *, authorized=False, speed_percent=1):
        snap = self._current(now)
        if not authorized:
            raise PermissionError('separate motion authorization required')
        self._no_pending()
        if self.state != State.READY_ENABLED or not self._healthy(snap) or not all(snap.enabled):
            raise ValueError('not ready for mode preparation')
        if type(speed_percent) is not int or not 1 <= speed_percent <= 5:
            raise ValueError('bench speed restricted to 1..5 percent')
        bounded(snap.joints)
        self._writes_authorized = True
        self._stop_requested = False
        # PUBLIC SDK sequence; preserve default automatic mode setting too.
        self.intents.extend((Intent('set_speed_percent', speed_percent),
                             Intent('set_motion_mode', 'j')))
        self.state = State.CONFIGURING
        self._source_after = now
        self._deadline = now+3.
        self._phase_origin = snap.joints+snap.motors
        self._clear_dwell()

    def request_probe(self, target, now, *, authorized=False):
        snap = self._current(now)
        if not authorized:
            raise PermissionError('explicit probe authorization required')
        self._no_pending()
        if self.state != State.ARMED or not self._healthy(snap) or not all(snap.enabled) or (snap.ctrl_mode, snap.motion_mode) != (1, 1):
            raise ValueError('not armed')
        bounded(snap.joints)
        q = bounded(target)
        changes = [abs(a-b) for a, b in zip(q, snap.joints)]
        if sum(delta > 1e-8 for delta in changes) != 1 or max(changes) > math.radians(1.)+1e-10:
            raise ValueError('one joint, at most one degree; no full-home command')
        self.target = q
        self._target_origin = snap.joints
        self._motor_anchor = snap.motors
        self.intents.append(Intent('move_j', q))
        self.state = State.MOVING
        self._deadline = now+8.
        self._source_after = now
        self._clear_dwell()

    def request_pause(self, now, *, authorized=False):
        snap = self._current(now)
        if not authorized:
            raise PermissionError('software hold is a motion command, not electronic estop')
        self._no_pending()
        if self.state not in (State.ARMED, State.MOVING) or not self._healthy(snap) or not all(snap.enabled) or (snap.ctrl_mode, snap.motion_mode) != (1, 1):
            raise ValueError('cannot hold from invalid/stale/fault state')
        q = bounded(snap.joints)
        self.target = self._target_origin = q
        self._motor_anchor = snap.motors
        self.intents.append(Intent('move_j', q))
        self.state = State.PAUSING
        self._deadline = now+3.
        self._source_after = now
        self._clear_dwell()

    def emergency_stop(self, *, authorized=False):
        if not authorized:
            raise PermissionError('explicit stop authorization required')
        self._writes_authorized = True
        self._fault('electronic stop requested: damping, not position lock')

    def tick(self, now):
        self._time(now)
        if self._deadline is not None and now >= self._deadline and self.state in (
                State.RESETTING, State.ENABLING, State.CONFIGURING, State.MOVING, State.PAUSING):
            self._fault('phase timeout without feedback; no retry')
        elif self.state in (State.ARMED, State.READY_ENABLED, State.READY_DISABLED,
                            State.ENABLING, State.CONFIGURING, State.MOVING, State.PAUSING) and (
                self.last is None or now-min(self.last.source_times) > .3):
            self._fault('feedback lost; no automatic re-enable')

    def drain(self):
        result = tuple(self.intents)
        self.intents.clear()
        return result

    def report(self):
        return dict(state=self.state.value, reason=self.reason,
                    hardware_execution_permitted=False, holding_force_verified=False,
                    transport_attached=False)
