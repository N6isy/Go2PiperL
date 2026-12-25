"""D1 LIFT -> loaded CARRY -> return -> place/release, geometry only."""
import math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .hover_commands import sampled_path

PHASES=('lift','carry','return_to_lift','replace','open_release','retreat')


def vertical_path(model,start,normal,distance_m,*,support_report=None):
    if not .02<=distance_m<=.12:raise ValueError('bounded loaded lift/retreat distance required')
    q=np.asarray(model.validate(start));pose=model.fk(q);n=np.asarray(normal,float)
    from .cube_grasp import minimum_normal_z
    if n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>.001 or n[2]<minimum_normal_z(support_report):
        raise ValueError('upright measured table required')
    free=np.array([i for i in range(6) if i != 3 or abs(q[3]) > math.radians(1.1)], dtype=int)
    if len(free)<4:raise ValueError('insufficient loaded IK axes')
    points=[]
    for f in np.linspace(0,1,math.ceil(distance_m/.002)+1)[1:]:
        desired=pose.copy();desired[:3,3]+=f*distance_m*n;anchor=q.copy()
        def residual(x):
            test=anchor.copy();test[free]=x;t=model.fk(test)
            return np.r_[t[:3,3]-desired[:3,3],.08*Rotation.from_matrix(pose[:3,:3].T@t[:3,:3]).as_rotvec()]
        lo=np.maximum(model.lower[free],q[free]-math.radians(8))
        hi=np.minimum(model.upper[free],q[free]+math.radians(8))
        fit=least_squares(residual,q[free],bounds=(lo,hi),max_nfev=180)
        goal=anchor.copy();goal[free]=fit.x;t=model.fk(goal)
        if (np.linalg.norm(t[:3,3]-desired[:3,3])>.001
                or Rotation.from_matrix(pose[:3,:3].T@t[:3,:3]).magnitude()>math.radians(1)):
            raise ValueError('loaded vertical IK residual')
        segment=sampled_path(q,[goal]);points.extend(segment);q=np.asarray(segment[-1])
    return [list(v) for v in points]


def arm_phase(name,start,points):
    if not points:raise ValueError('empty carry phase')
    return dict(phase=name,type='ARM_JOINT_PROPOSAL',from_joints_rad=list(start),
        goal_joints_rad=list(points[-1]),command_joints_rad=[list(q) for q in points],
        contact_permitted=name!='retreat',collision_checked=False)


def assemble(start,lift,carry,return_to_lift,opening_m):
    if not .09<=opening_m<=.1:raise ValueError('bounded release opening required')
    if max(abs(a-b) for a,b in zip(return_to_lift[-1],lift[-1]))>1e-8:
        raise ValueError('loaded return must reach the same lift endpoint')
    replace=list(reversed([list(start)]+[list(q) for q in lift[:-1]]))
    stages=[arm_phase('lift',start,lift),arm_phase('carry',lift[-1],carry),
        arm_phase('return_to_lift',carry[-1],return_to_lift),arm_phase('replace',lift[-1],replace),
        dict(phase='open_release',type='GRIPPER_PROPOSAL',target_width_m=opening_m,force_n=None,contact_permitted=True),
        arm_phase('retreat',start,lift)]
    return stages


def pick_place_stages(start,lift,opening_m):
    """Same guarded lift/replace executor, with NO transport-pose movement.

    Two stationary handoffs retain the existing measured/visual checkpoints;
    they are not CARRY targets derived from historical joint angles.
    """
    if not lift:raise ValueError('live checked lift required')
    stages=assemble(start,lift,[list(lift[-1])],[list(lift[-1])],opening_m)
    for phase in stages:
        phase['task_mode']='pick-place'
        if phase['phase'] in ('carry','return_to_lift'):phase['operation']='STATIONARY_PAYLOAD_HOLD'
    return stages


def assemble_held(start,lift,carry):
    """No reverse, release, or retreat motions; hold the payload at carry endpoint."""
    if not lift or not carry:
        raise ValueError('loaded lift and one-way carry paths required')
    if max(abs(a-b) for a,b in zip(carry[0],lift[-1]))>math.radians(1)+1e-8:
        raise ValueError('one-way carry must start at measured lift endpoint')
    return [arm_phase('lift',start,lift),arm_phase('carry',lift[-1],carry)]
