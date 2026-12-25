"""Continuous shift with bounded exceptional recentering, without actuator access.

Progress and yaw are always relative to the ORIGINAL lateral-stage pose.
Translation keeps its original active-motion timeout/stall budget; settling
and recentering have separate finite limits and an overall wall-clock cap.
"""
from dataclasses import dataclass
from collections import deque
import math
from statistics import median


@dataclass(frozen=True)
class LateralDecision:
    phase: str
    stop_reason: str | None = None
    yaw_rate: float = 0.0


class SegmentedLateralPolicy:
    # Class name retained for import compatibility; no fixed-distance segments.
    # Pickup staging only needs the object beside the body, not precision yaw.
    # These task bands are distinct from the gateway's unchanged raw 8deg guard.
    ALIGN_TOLERANCE = math.radians(5.0)
    ALIGN_STOP_BAND = math.radians(3.0)
    MAX_ALIGN_ATTEMPTS = 2
    SETTLE_MIN_S = .6
    STABLE_S = .25
    SETTLE_TIMEOUT_S = 2.0
    ALIGN_TIMEOUT_S = 6.0
    # Rotation gets its own active budget. A successful correction must still
    # be allowed to finish the separately bounded StopMove settling phase.
    ALIGN_CYCLE_TIMEOUT_S = ALIGN_TIMEOUT_S + SETTLE_TIMEOUT_S
    ALIGN_STALL_S = 2.0
    WALL_TIMEOUT_S = 60.0
    MAX_SEGMENTS = 12
    ARRIVAL_REBOUND_M = .01

    def __init__(self, now, target):
        if not all(math.isfinite(v) for v in (now,target)) or target <= self.ARRIVAL_REBOUND_M:
            raise ValueError('invalid continuous lateral settings')
        self.target = target
        self.started = self.phase_started = self.last_at = now
        self.phase = 'shift'
        self.arrival_seen = False
        self.segments = 1
        self.translation_time = 0.0
        self.stable_since = None
        self.best_yaw = math.inf
        self.last_heading_progress = now
        self.failure = None
        self.align_cycle_started = None
        self.align_active_time = 0.0
        self.align_attempts = 0
        self.align_samples = deque()

    def _enter(self, phase, now):
        self.phase = phase
        self.phase_started = now
        self.stable_since = None
        if phase == 'align':
            self.align_samples.clear()

    def _fail(self, reason):
        self.failure = reason
        return LateralDecision('fault', reason)

    def step(self, now, progress, yaw, speed, yaw_speed, max_yaw_rate=.08):
        if self.failure:
            return LateralDecision('fault', self.failure)
        values = (now, progress, yaw, speed, yaw_speed, max_yaw_rate)
        if (not all(math.isfinite(v) for v in values) or now < self.last_at
                or speed < 0 or not 0 < max_yaw_rate <= .08):
            return self._fail('invalid_feedback')
        # Charge time BEFORE transitions, so pauses never erase motion time.
        if self.phase == 'shift':
            self.translation_time += now-self.last_at
        elif self.phase == 'align':
            self.align_active_time += now-self.last_at
        self.last_at = now
        if now-self.started > self.WALL_TIMEOUT_S:
            return self._fail('wall_timeout')
        if (self.align_cycle_started is not None
                and now-self.align_cycle_started > self.ALIGN_CYCLE_TIMEOUT_S):
            return self._fail('align_cycle_timeout')
        if self.align_active_time > self.ALIGN_TIMEOUT_S:
            return self._fail('align_timeout')
        if self.phase == 'done':
            return LateralDecision('done')
        # These are measured net positions in the original frame, irrespective
        # of which command caused them. Stopping/correcting can reach the goal.
        if progress >= self.target:
            self.arrival_seen = True
        if self.phase == 'shift':
            if self.arrival_seen or abs(yaw) >= self.ALIGN_TOLERANCE:
                self._enter('settle', now)
                return LateralDecision('settle')
            return LateralDecision('shift')
        if self.phase in ('settle', 'settle_aligned'):
            if now-self.phase_started > self.SETTLE_TIMEOUT_S:
                return self._fail('settle_timeout')
            if speed <= .02 and abs(yaw_speed) <= .04:
                if self.stable_since is None:
                    self.stable_since = now
            else:
                self.stable_since = None
            if (now-self.phase_started < self.SETTLE_MIN_S
                    or self.stable_since is None
                    or now-self.stable_since < self.STABLE_S):
                return LateralDecision(self.phase)
            if abs(yaw) > self.ALIGN_TOLERANCE:
                if self.align_attempts >= self.MAX_ALIGN_ATTEMPTS:
                    return self._fail('align_retry_limit')
                self.align_attempts += 1
                if self.align_cycle_started is None:
                    self.align_cycle_started = now
                self._enter('align', now)
                self.best_yaw = abs(yaw)
                self.last_heading_progress = now
                return LateralDecision('align')  # STOP once before rotation.
            if self.arrival_seen and progress >= self.target-self.ARRIVAL_REBOUND_M:
                self._enter('done', now)
                return LateralDecision('done')
            if self.segments >= self.MAX_SEGMENTS:
                return self._fail('segment_limit')
            self.segments += 1
            self.arrival_seen = False
            self.align_cycle_started = None
            self.align_active_time = 0.0
            self.align_attempts = 0
            self._enter('shift', now)
            return LateralDecision('settle')  # Resume only on next callback.
        if self.phase == 'align':
            self.align_samples.append((now,yaw))
            while self.align_samples and now-self.align_samples[0][0] > .25:
                self.align_samples.popleft()
            control_yaw = median(v for _,v in self.align_samples)
            # Raw-yaw hard guards remain in the gateway. Only the correction
            # STOP decision uses a short window and a coarse 3deg inner band.
            # After settling, accept up to 5deg: ordinary 1-2deg rebound must
            # not trigger repeated precision corrections.
            if (len(self.align_samples)>=3
                    and now-self.align_samples[0][0]>=.1
                    and abs(control_yaw) <= self.ALIGN_STOP_BAND):
                self._enter('settle_aligned', now)
                return LateralDecision('settle_aligned')
            if abs(yaw) <= self.best_yaw-math.radians(.3):
                self.best_yaw = abs(yaw)
                self.last_heading_progress = now
            if now-self.last_heading_progress > self.ALIGN_STALL_S:
                return self._fail('align_stalled')
            return LateralDecision('align', yaw_rate=-math.copysign(max_yaw_rate,control_yaw))
        return self._fail('invalid_phase')
