"""Pure watchdog decision; no publishers, no stale-feedback tolerance override."""


def feedback_fault(moving, frame_age, sport_ready, reversing=False, rear_clearance=None):
    if not moving:
        return None
    if frame_age > 1.0:
        return 'fresh RGB-D stalled during visual motion'
    if not sport_ready:
        return 'Sport state lost during visual motion'
    if reversing and rear_clearance is None:
        return 'rear scan lost during reverse motion'
    return None
