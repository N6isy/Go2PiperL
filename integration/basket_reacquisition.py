"""Exclusive arbitration: an active reverse can NEVER be interrupted by yaw."""
import math


def reacquisition_decision(observation, normal, search, reverse, xy, yaw,
                           turn_clearance, rear_clearance, now):
    if reverse is not None and reverse.active:
        return reverse.update(observation, normal, xy, yaw, rear_clearance, now)
    if normal.state == 'blocked':
        return normal  # Exhausted budgets must not restart search/reverse.
    if (reverse is not None and
            getattr(reverse, 'requires_stand_off', lambda *_: False)(observation, normal, xy)):
        # Distance lower bound precedes normal success and yaw search. This
        # also suppresses arm handoff while rear clearance is unavailable.
        return reverse.update(observation, normal, xy, yaw, rear_clearance, now)
    too_close = bool(observation is not None and
                     any(math.isfinite(v) and v <= .18 for v in
                         (observation.near_depth_m, observation.safety_depth_m)))
    if too_close:
        # Never let blind search bypass the camera's close-range guard.
        return (reverse.update(observation, normal, xy, yaw, rear_clearance, now)
                if reverse is not None else None)
    partial_rejected = bool(
        observation is not None
        and observation.narrow_side_fragment
        and normal.state == 'hold'
        and not str(normal.reason).startswith('confirming ')
    )
    candidate = (search.update(observation, yaw, xy, turn_clearance, now,
                              partial_rejected=partial_rejected) if search else None)
    if candidate is not None:
        return candidate
    return (reverse.update(observation, normal, xy, yaw, rear_clearance, now)
            if reverse is not None else None)
