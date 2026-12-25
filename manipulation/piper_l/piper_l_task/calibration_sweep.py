"""Fixed small wrist rotations for eye-in-hand sampling; no transport."""
import math
from .lifecycle import bounded

# (J4 degrees, J5 degrees, role); base/shoulder/elbow/J6 stay fixed.
POSES=((0,0,'fit'),(12,0,'fit'),(-12,0,'fit'),(0,10,'fit'),(10,8,'fit'),
       (-10,8,'fit'),(10,4,'fit'),(-10,4,'fit'),(0,6,'fit'),
       (6,4,'held_out'),(-6,4,'held_out'),(6,6,'held_out'),(0,0,'return'))


def calibration_start(q):
    if (len(q)!=6 or any(not math.isfinite(v) for v in q)
        or abs(math.degrees(q[0])-90)>.15
        or max(abs(math.degrees(q[i])) for i in (1,2,5))>.15
        or abs(math.degrees(q[3]))>12.25 or abs(math.degrees(q[4]))>10.25):
        raise ValueError('calibration starts only in the restricted J1=90deg wrist envelope')


def wrist_path(start,j4,j5,step_deg=1.):
    calibration_start(start)
    if type(j4) is not int or type(j5) is not int or abs(j4)>12 or abs(j5)>10:
        raise ValueError('fixed calibration wrist range exceeded')
    if step_deg not in (.5,1.): raise ValueError('bounded calibration step required')
    planned=[math.pi/2,0.,0.,math.radians(round(math.degrees(start[3]))),
             math.radians(round(math.degrees(start[4]))),0.]
    goal=[math.pi/2,0.,0.,math.radians(j4),math.radians(j5),0.]
    result=[]
    while max(abs(a-b) for a,b in zip(planned,goal))>1e-9:
        i=max((3,4),key=lambda i:abs(goal[i]-planned[i]))
        delta=goal[i]-planned[i]
        planned[i]+=math.copysign(min(abs(delta),math.radians(step_deg)),delta)
        result.append(bounded(planned))
    return result
