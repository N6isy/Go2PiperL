"""Offline native endpoint check against SDK command quantization.

This is local kinematics, NOT firmware IK, path qualification or a hold-stop
permit. No transport. An unconstrained mathematical inverse is diagnostic only:
its result must never be sent to a motor or clamped into the legal interval.
"""
import math
from .lifecycle import LIMITS


def encoded_pose(pose):
    """pyAgxArm1.0.0 MOVE_L rounding; contract tested with its public method."""
    from .sdk_geometry import pose6
    p=pose6(pose)
    return [round(x*1e6)/1e6 for x in p[:3]]+[
        math.radians(round(math.degrees(x)*1e3)/1e3)for x in p[3:]]


def check_endpoint(target,seed,sdk):
    import numpy as np
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    wire=encoded_pose(target);seed=np.array(seed,dtype=float)
    if seed.shape!=(6,) or not np.isfinite(seed).all():raise ValueError('six finite seed joints required')
    result=dict(kind='SDK_ENCODED_ENDPOINT_CHECK',status='UNVERIFIED',encoded_pose=wire,
        seed_joints_rad=seed.tolist(),firmware_ik_verified=False,hardware_execution_permitted=False)
    desired=Rotation.from_euler('xyz',wire[3:])
    def residual(q):
        actual=sdk.fk(q)
        return np.r_[np.array(actual[:3])-wire[:3],
            .2*(desired.inv()*Rotation.from_euler('xyz',actual[3:])).as_rotvec()]
    # The public SDK FK is a mathematical function; it may evaluate outside the
    # motor limits for diagnosis. Bound checking happens BEFORE any permission.
    try:
        fit=least_squares(residual,seed,xtol=1e-14,ftol=1e-14,gtol=1e-14,max_nfev=200)
        error=residual(fit.x)
        result.update(local_inverse_joints_rad=fit.x.tolist(),position_residual_m=float(np.linalg.norm(error[:3])),
            orientation_residual_rad=float(np.linalg.norm(error[3:])/.2))
        if (not fit.success or not np.isfinite(fit.x).all() or np.linalg.norm(error[:3])>1e-9
                or np.linalg.norm(error[3:])/.2>1e-8):
            result['reason']='encoded endpoint local inverse not numerically established';return result
        if max(abs(fit.x-seed))>math.radians(.5):
            result['reason']='encoded endpoint inverse leaves existing0.5degree monitored joint corridor';return result
        violations=[dict(joint=i+1,value_rad=float(x),lower_rad=lo,upper_rad=hi)
            for i,(x,(lo,hi))in enumerate(zip(fit.x,LIMITS))if x<lo-1e-10 or x>hi+1e-10]
        result['violations']=violations
        if violations:
            result.update(status='REJECTED',reason='SDK-encoded Cartesian endpoint local inverse crosses official joint limit')
        else:result.update(status='PASS',reason='local encoded endpoint only; firmware/path/stop qualification still required')
    except (ValueError,RuntimeError,ArithmeticError) as exc:
        result['reason']='local inverse unavailable: '+str(exc)
    return result
