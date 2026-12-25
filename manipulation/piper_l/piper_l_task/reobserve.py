"""Bounded upward-only observation retreat. No hardware I/O or depth extrapolation."""
import math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from .hover_commands import canonical_path


def upward_path(model,joints,normal,rise_m):
    if not math.isfinite(rise_m) or not .001<=rise_m<=.025:raise ValueError('upward reobserve limited to1..25mm')
    q=np.asarray(model.validate(joints));n=np.asarray(normal,float)
    if n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>1e-6 or n[2]<.99:raise ValueError('verified upward table normal required')
    start=model.fk(q);previous=q.copy();path=[];free=np.flatnonzero(np.abs(q)>math.radians(1.1))
    if len(free)<4:raise ValueError('insufficient free axes')
    for distance in np.linspace(0,rise_m,math.ceil(rise_m/.002)+1)[1:]:
        target=start[:3,3]+distance*n;anchor=previous.copy()
        def error(x):
            v=anchor.copy();v[free]=x;actual=model.fk(v)
            return np.r_[actual[:3,3]-target,.08*Rotation.from_matrix(start[:3,:3].T@actual[:3,:3]).as_rotvec()]
        fit=least_squares(error,anchor[free],bounds=(np.maximum(model.lower[free],q[free]-math.radians(8)),np.minimum(model.upper[free],q[free]+math.radians(8))),max_nfev=180)
        goal=anchor.copy();goal[free]=fit.x
        path.extend(canonical_path(previous,[goal]));previous=np.array(path[-1])
        if np.linalg.norm(model.fk(previous)[:3,3]-target)>.001:raise ValueError('upward IK residual')
    last=-.00001
    for v in [q]+path:
        pose=model.fk(v);delta=pose[:3,3]-start[:3,3];height=float(delta@n)
        if height<last-.0005 or height<-.0005 or height>rise_m+.001 or np.linalg.norm(delta-height*n)>.001:raise ValueError('reobserve left upward corridor')
        if Rotation.from_matrix(start[:3,:3].T@pose[:3,:3]).magnitude()>math.radians(1):raise ValueError('reobserve orientation drift')
        last=height
    return path
