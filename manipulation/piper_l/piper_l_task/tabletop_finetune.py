"""One camera-relative, no-descent correction; never controls hardware."""
import math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .geometry import unit, vector
from .hover_commands import canonical_path,sampled_path


def correction(model, joints, cube_top, normal, *, step_m=.012,preserve_precision=False,gain=1.):
    q=model.validate(joints); top=vector(cube_top); n=unit(normal)
    if not .001<=step_m<=.012:raise ValueError('finetune step must be1..12mm')
    if not math.isfinite(gain) or not 0<gain<=1:raise ValueError('bounded finetune gain required')
    start=model.fk(q); error=top-start[:3,3]
    lateral=error-n*np.dot(error,n); distance=float(np.linalg.norm(lateral))
    clearance=float(-np.dot(error,n))
    if not .055<=clearance<=.15:raise ValueError('finetune requires55..150mm above cube')
    if distance>.06:raise ValueError('local target outside60mm correction envelope')
    if distance<=.004:return dict(aligned=True,error_m=distance,clearance_m=clearance,commands=[])
    delta=lateral*min(step_m/distance,gain)
    free=np.flatnonzero(np.abs(q)>math.radians(1.1))
    if len(free)<4:raise ValueError('insufficient free axes for constrained local IK')
    commands=[]; previous=q.copy()
    for f in np.linspace(0,1,max(2,math.ceil(np.linalg.norm(delta)/.002)+1))[1:]:
        desired=start.copy();desired[:3,3]+=f*delta
        anchor=previous.copy()
        def residual(x):
            value=anchor.copy();value[free]=x;actual=model.fk(value)
            return np.r_[actual[:3,3]-desired[:3,3],
                .08*Rotation.from_matrix(desired[:3,:3].T@actual[:3,:3]).as_rotvec()]
        lo=np.maximum(model.lower[free],q[free]-math.radians(8))
        hi=np.minimum(model.upper[free],q[free]+math.radians(8))
        fit=least_squares(residual,anchor[free],bounds=(lo,hi),max_nfev=150)
        target=anchor.copy();target[free]=fit.x
        path_builder=sampled_path if preserve_precision else canonical_path
        commands.extend(path_builder(previous,[target]));previous=np.array(commands[-1])
    endpoint=model.fk(previous)
    if np.linalg.norm(endpoint[:3,3]-(start[:3,3]+delta))>.001:
        raise ValueError('local IK position error exceeds1mm')
    for target in [q]+commands:
        pose=model.fk(target);motion=pose[:3,3]-start[:3,3]
        if np.linalg.norm(motion)>.014 or abs(np.dot(motion,n))>.001:
            raise ValueError('local correction must remain horizontal and within14mm')
        if Rotation.from_matrix(start[:3,:3].T@pose[:3,:3]).magnitude()>math.radians(1):
            raise ValueError('local correction orientation changed more than1degree')
    return dict(aligned=False,error_m=distance,clearance_m=clearance,
        requested_delta_base_m=delta.tolist(),commands=[list(v) for v in commands],
        end_tcp_base_m=endpoint[:3,3].tolist(),
        minimum_clearance_m=min(float((model.fk(v)[:3,3]-top)@n) for v in [q]+commands))
