"""Native MOVE_J for paths whose geometry is independent of synchronization.

Only one changing joint across an entire checked path qualifies. Multi-axis
curves MUST keep their checked executor; no unverified Cartesian mode switch.
"""
import math


def eligible(points):
    if len(points)<2:return False
    axes={i for a,b in zip(points,points[1:]) for i,(x,y)in enumerate(zip(a,b)) if abs(x-y)>1e-12}
    if len(axes)!=1:return False
    axis=next(iter(axes));deltas=[b[axis]-a[axis]for a,b in zip(points,points[1:])]
    return all(x>=-1e-12 for x in deltas) or all(x<=1e-12 for x in deltas)


def follow(policy,points,snapshot,check,*,readiness,target_then_mode,rate):
    if not eligible(points):raise ValueError('native MOVE_J requires a checked monotonic single-axis path')
    goal=points[-1];s=snapshot
    if not (readiness() if readiness else policy.port.tabletop_view_ready()):
        from .bench_failure import TrackingDeviation
        raise TrackingDeviation('camera unavailable before native joint move')
    # Check live telemetry before the ONE SDK target, never a dense stream.
    _,ready=check(s)
    if not ready:return None
    policy.call('move_j',list(goal))
    if target_then_mode:policy.call('set_motion_mode','j')
    at=policy.clock();distance=max(abs(a-b)for a,b in zip(points[0],goal))
    policy.emit('SDK_NATIVE_MOVE_J_SUBMITTED',dict(goal_deg=list(map(math.degrees,goal)),
        path='checked_monotonic_single_joint',submission_is_not_arrival=True))
    def arrived(s):
        _,ready=check(s)
        if not (readiness() if readiness else policy.port.tabletop_view_ready()):
            from .bench_failure import TrackingDeviation
            raise TrackingDeviation('camera lost during native joint move')
        return ready and max(policy.reference.endpoint_errors(s,goal))<=math.radians(.15)
    s=policy.wait(arrived,timeout=min(600.,10+4*distance/rate),after=at)
    policy.emit('SDK_NATIVE_MOVE_J_MEASURED_ENDPOINT',s)
    return s
