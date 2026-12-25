"""Validate one bounded continuous descent/stop test, never a grasp permit."""
import math
from .lifecycle import bounded

def validate(p):
    if (p.get('purpose')!='CONTROLLED_DESCENT_STOP_COMMISSIONING'
        or p.get('execution_mode')!='timed_stream' or p.get('gripper_operation') is not False
        or p.get('maximum_descent_m')!=.01 or p.get('minimum_tcp_above_cube_m',0)<.08):
        raise ValueError('checked10mm no-contact stop commissioning path required')
    start=bounded(p['start_joints_rad']);prev=start
    path=p['command_joints_rad']
    if not 1<=len(path)<=20:raise ValueError('bounded stop-test path required')
    for q in path:
        q=bounded(q)
        if (max(abs(a-b) for a,b in zip(start,q))>math.radians(3)
            or max(abs(a-b) for a,b in zip(prev,q))>math.radians(1)+1e-8):
            raise ValueError('stop-test joint envelope exceeded')
        prev=q
    if prev!=bounded(p['goal_joints_rad']):raise ValueError('stop-test endpoint mismatch')
