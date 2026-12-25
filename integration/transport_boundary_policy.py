"""Small geometric tolerance for empty re-entry, not obstacle avoidance."""
import math


EMPTY_ENTRY_TOLERANCE_M = .05  # One cell of the recorded 5 cm map.


def within_transport_boundary(x, y, polygon, tolerance_m=0.):
    if (len(polygon)<3 or not all(math.isfinite(v) for v in (x,y,tolerance_m)) or
            not 0<=tolerance_m<=EMPTY_ENTRY_TOLERANCE_M or
            any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in polygon)):
        return False
    inside=False
    nearest=math.inf
    for i,(ax,ay) in enumerate(polygon):
        bx,by=polygon[i-1]
        if (ay>y)!=(by>y) and x<(bx-ax)*(y-ay)/(by-ay)+ax:
            inside=not inside
        dx,dy=bx-ax,by-ay
        length2=dx*dx+dy*dy
        t=max(0.,min(1.,((x-ax)*dx+(y-ay)*dy)/length2)) if length2 else 0.
        nearest=min(nearest,math.hypot(x-(ax+t*dx),y-(ay+t*dy)))
    return inside or nearest<=tolerance_m+1e-9
