"""Finite lateral-stage supervision using measured, not commanded, progress."""
import math


class LateralCompletionGuard:
    # A conservative gait allowance, not a request to increase velocity.
    EFFECTIVE_SPEED_FRACTION = 0.30
    SETTLE_ALLOWANCE_S = 2.0
    STALL_TIMEOUT_S = 4.0
    PROGRESS_STEP_M = 0.005

    def __init__(self, started_at, target_m, commanded_speed, configured_timeout):
        if (not all(math.isfinite(v) for v in
                    (started_at, target_m, commanded_speed, configured_timeout)) or
                min(target_m, commanded_speed, configured_timeout) <= 0):
            raise ValueError('invalid lateral completion settings')
        self.started_at = started_at
        self.timeout = max(configured_timeout, target_m /
                           (commanded_speed * self.EFFECTIVE_SPEED_FRACTION) +
                           self.SETTLE_ALLOWANCE_S)
        self.best_progress = 0.0
        self.last_progress_at = started_at

    def stop_reason(self, now, progress_m):
        if not math.isfinite(now) or not math.isfinite(progress_m):
            return 'invalid_feedback'
        # Noise/backtracking must not prolong the stage. Only a new net gain
        # beyond the previous high-water mark resets the no-progress timer.
        if progress_m >= self.best_progress + self.PROGRESS_STEP_M:
            self.best_progress = progress_m
            self.last_progress_at = now
        if now - self.started_at > self.timeout:
            return 'timeout'
        if now - self.last_progress_at > self.STALL_TIMEOUT_S:
            return 'stalled'
        return None
