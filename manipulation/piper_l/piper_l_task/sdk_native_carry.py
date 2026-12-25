"""Offline candidate for SDK-led carry completion.

This module does not open CAN, submit commands, authorize motion,
or change the existing hardware execution route.
"""

import math
from .lifecycle import bounded
from .bench_failure import TrackingDeviation


class NativeCarryCompletion:
    """Observe official MOVE_J completion after a submitted carry target.

    Input snapshots must originate from the existing fresh-feedback
    pipeline. This observer is not a collision/path authorizer.
    """

    # Reuse the existing native executor's endpoint requirement.
    # No near-zero inference or additional angular threshold.
    POSITION_TOL = math.radians(.15)

    def __init__(self, goal, submitted_at):
        self.goal = tuple(bounded(goal))

        if any(v != 0. for v in self.goal):
            raise ValueError('candidate restricted to zero carry goal')

        if not math.isfinite(submitted_at):
            raise ValueError('finite submission time required')

        self.submitted_at = submitted_at
        self.busy_at = None
        self.last_status_at = submitted_at

    def observe(self, s):
        if (
            not all(s.enabled)
            or s.ctrl_mode != 1
            or s.motion_mode != 1
            or s.arm_status != 0
            or s.teach_status != 0
            or s.driver_fault
            or s.joint_fault
        ):
            raise TrackingDeviation(
                'native carry unhealthy controller state'
            )

        if s.motion_status not in (0, 1):
            raise TrackingDeviation(
                'official motion status unavailable or invalid'
            )

        if (
            len(s.source_times) != 16
            or not all(map(math.isfinite, s.source_times))
            or len(s.joints) != 6
            or not all(map(math.isfinite, s.joints))
        ):
            raise TrackingDeviation(
                'native carry invalid feedback'
            )

        status_at = s.source_times[0]
        joint_times = s.source_times[1:4]

        # Do not accept status left over from an earlier command.
        if status_at <= self.last_status_at:
            return False

        self.last_status_at = status_at

        if s.motion_status == 1:
            if self.busy_at is None:
                self.busy_at = status_at
            return False

        # Large carry motions must first provide evidence of motion.
        if self.busy_at is None:
            return False

        if status_at <= self.busy_at:
            return False

        if min(joint_times) <= self.busy_at:
            return False

        # Official completion is primary. Raw measured joint angles
        # provide a single independent task-position verification.
        error = max(
            abs(a-b)
            for a,b in zip(s.joints, self.goal)
        )

        return error <= self.POSITION_TOL
