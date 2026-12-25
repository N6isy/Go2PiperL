"""Convert a planning path to explicitly rechecked0/whole-degree bench targets.

Small nonzero controller reports were ambiguous on this firmware. This changes
the path and therefore REQUIRES a new collision check before hardware execution.
"""
import math
from .lifecycle import bounded


def stationary_endpoint_seed(goal):
    """Avoid requiring an ambiguous sub-quarter-degree stationary endpoint.

    Only a seed for Cartesian endpoint re-solving, never an executable goal or
    a replacement for path checks. Intermediate planner precision is retained.
    The compiler must keep its existing Cartesian tolerances and independently
    recheck the resulting appended segment. No target is changed to +/-1deg.
    """
    return bounded([0. if abs(v)<math.radians(.25) else v for v in bounded(goal)])


def sampled_path(start,points):
    """Densify each checked segment without snapping its joint angles.

    The one-degree spacing is geometry sampling, not motion dwell. Streaming
    interpolates these points at20Hz; small angles retain planner precision.
    """
    previous=bounded(start);result=[];step=math.radians(1)
    for point in points:
        goal=bounded(point);span=max(abs(a-b) for a,b in zip(previous,goal))
        if span<1e-12:continue
        count=max(1,math.ceil(span/step))
        origin=previous
        for i in range(1,count+1):
            q=goal if i==count else tuple(a+(b-a)*i/count for a,b in zip(origin,goal))
            result.append(bounded(q))
        previous=goal
    return result


def collinear_segments(start,points):
    """Remove only points on the exact same directed joint-space segment.

    The new command list MUST get its own collision proof. This is not a
    Cartesian shortcut, tolerance relaxation or permission to skip a corner.
    """
    anchor=tuple(start);result=[];pending=None
    for point in points:
        point=tuple(point)
        if pending is None:pending=point;continue
        direction=[v-a for v,a in zip(point,anchor)]
        length=sum(v*v for v in direction)
        fraction=sum((v-a)*d for v,a,d in zip(pending,anchor,direction))/length if length>1e-20 else -1
        error=max(abs(v-(a+fraction*d)) for v,a,d in zip(pending,anchor,direction))
        if not (0<=fraction<=1 and error<=1e-9):
            result.append(pending);anchor=pending
        pending=point
    if pending is not None:result.append(pending)
    return result


def canonical_path(start,points):
    degree=math.radians(1);previous=bounded(start);result=[]
    for point in points:
        point=bounded([0. if abs(v)<1e-9 else v for v in point])
        goal=tuple(math.copysign(degree,v) if 1e-9<abs(v)<degree else v for v in point)
        for _ in range(400):
            largest=max(abs(a-b) for a,b in zip(previous,goal))
            if largest<1e-9:break
            fraction=min(1.,degree/largest)
            following=[]
            for origin,target in zip(previous,goal):
                value=origin+(target-origin)*fraction
                if 1e-9<abs(value)<degree-1e-10:
                    if abs(target)<1e-9 or origin*target<0:value=0.
                    else:value=math.copysign(degree,target)
                following.append(value)
            following=bounded(following)
            if max(abs(a-b) for a,b in zip(previous,following))>degree+1e-8:
                raise ValueError('canonical hover exceeded1degree command step')
            result.append(following);previous=following
        else:raise ValueError('canonical hover command generation did not converge')
    return result
