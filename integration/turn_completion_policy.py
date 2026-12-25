"""Bounded turn completion supervision, independent of ROS and actuators."""
import math


def turn_command_rate(remaining_rad, minimum_rate, maximum_rate):
    """Positive magnitude only; caller retains direction and completion guards."""
    if (not all(math.isfinite(v) for v in (remaining_rad, minimum_rate, maximum_rate))
            or not 0 < minimum_rate <= maximum_rate):
        raise ValueError('invalid turn command settings')
    return min(maximum_rate, max(minimum_rate, max(remaining_rad, 0.) * .8))


class TurnCompletionGuard:
    def __init__(self, started_at, target_rad, min_rate, configured_timeout):
        if (not all(math.isfinite(v) for v in
                    (started_at, target_rad, min_rate, configured_timeout)) or
                min(target_rad, min_rate, configured_timeout) <= 0):
            raise ValueError('invalid turn completion settings')
        self.started_at = started_at
        # Include the commanded slow final approach rather than budgeting the
        # whole turn as though it maintained the fast rate. Still finite.
        self.timeout = max(configured_timeout, target_rad/min_rate + 3.)
        self.best_progress = 0.
        self.last_progress_at = started_at

    def stop_reason(self, now, progress_rad):
        if not math.isfinite(now) or not math.isfinite(progress_rad):
            return 'invalid_feedback'
        # Accumulate real forward progress; jitter or backward rotation cannot
        # repeatedly reset the stall timer.
        if progress_rad >= self.best_progress + math.radians(.5):
            self.best_progress = progress_rad
            self.last_progress_at = now
        if now-self.started_at > self.timeout:
            return 'timeout'
        if now-self.last_progress_at > 4.:
            return 'stalled'
        return None
