"""Select current-frame samples of the target's observed support plane.

Factory depth establishes plane membership only. Metric height still requires
calibrated pixels. No historical plane, fixed workspace or extrapolated depth.
"""
import numpy as np
import math
from .tabletop import points_from_depth
from .support_normal import orientation
from .cube_grasp import GO2_NORMAL_TRIAL_DEG

def trial_table_plane(depth, raw, intrinsics, camera, excluded, support):
    """Go2 trial of the qualified dual-depth fit; calibration sources stay frozen."""
    mask = np.asarray(support, bool) & ~np.asarray(excluded, bool)
    points, v, u = points_from_depth(depth, intrinsics, camera, mask, stride=8)
    if len(points) < 150:
        raise ValueError('insufficient visible support-surface depth')
    factory, _, _ = points_from_depth(raw, intrinsics, camera, mask, stride=8)
    n, quality = orientation(factory, (0., 0., 1.), tolerance_deg=GO2_NORMAL_TRIAL_DEG)
    # Exclude the fitter's projected-at-the-boundary results from this trial.
    if n[2] <= math.cos(math.radians(GO2_NORMAL_TRIAL_DEG)) + 1e-9:
        raise ValueError('refined ground normal violates gravity constraint')
    origin = np.asarray(camera)[:3, 3]
    ratio = raw[v, u] / depth[v, u]
    raw_metric = origin + (points-origin)*ratio[:, None]
    same_surface = np.isfinite(ratio) & (abs(raw_metric@n+quality['factory_offset_m']) <= .003)
    points = points[same_surface]
    if len(points) < 150:
        raise ValueError('insufficient calibrated samples of the raw support plane')
    d = -float(np.median(points@n))
    residuals = abs(points@n+d)
    inliers = residuals <= .006
    if inliers.mean() < .4:
        raise ValueError('table plane support too weak')
    return dict(normal=n.tolist(), offset_m=d, support_ratio=float(inliers.mean()),
        points=int(inliers.sum()), p95_residual_m=float(np.percentile(residuals[inliers],95)),
        normal_estimator='factory_depth_orientation_calibrated_offset',orientation_quality=quality,
        source='live_rgbd_support',assumption='current RGB-D support fit; Go2 stationary 9.5 degree trial')


def trial_coarse_table_plane(depth, intrinsics, camera, excluded, support):
    """Go2 9.5 deg trial for coarse/distant live RGB-D views without near-field calibration."""
    from .perception import fit_ground_plane_ransac
    mask = np.asarray(support, bool) & ~np.asarray(excluded, bool)
    points, _, _ = points_from_depth(depth, intrinsics, camera, mask, stride=8)
    if len(points) < 150:
        raise ValueError('insufficient visible support-surface depth')
    n, d, inliers = fit_ground_plane_ransac(
        points, (0., 0., 1.), distance_threshold=.006,
        normal_tolerance_deg=GO2_NORMAL_TRIAL_DEG, iterations=160)
    if n[2] <= math.cos(math.radians(GO2_NORMAL_TRIAL_DEG)) + 1e-9:
        raise ValueError('refined ground normal violates gravity constraint')
    residuals = abs(points @ n + d)
    inliers = residuals <= .006
    if inliers.mean() < .4:
        raise ValueError('table plane support too weak')
    return dict(normal=n.tolist(), offset_m=float(d), support_ratio=float(inliers.mean()),
        points=int(inliers.sum()), p95_residual_m=float(np.percentile(residuals[inliers], 95)),
        source='live_rgbd_support', assumption='current RGB-D support fit; Go2 stationary 9.5 degree trial')


def select_support(metric_depth,factory_depth,k,camera,excluded,local_region):
    excluded=np.asarray(excluded,bool);local=np.asarray(local_region,bool)&~excluded
    local_metric,_,_=points_from_depth(metric_depth,k,camera,local,stride=8)
    if len(local_metric)>=150:
        return local,dict(policy='current_target_local_region',local_metric_samples=len(local_metric))
    # Establish which physical plane belongs to the CURRENT target vicinity.
    # Reusing some other visible plane without this association is forbidden.
    local_raw,_,_=points_from_depth(factory_depth,k,camera,local,stride=8)
    n,quality=orientation(local_raw,(0.,0.,1.))
    points,v,u=points_from_depth(factory_depth,k,camera,~excluded,stride=8)
    same=abs(points@n+quality['factory_offset_m'])<=.003
    selected=np.zeros_like(excluded);selected[v[same],u[same]]=True
    metric,_,_=points_from_depth(metric_depth,k,camera,selected,stride=8)
    if len(metric)<150:
        raise ValueError('insufficient calibrated samples on current target support plane across visible frame')
    return selected,dict(policy='current_frame_same_support_plane',
        local_metric_samples=len(local_metric),local_factory_plane=quality,
        selected_metric_samples=len(metric),membership_residual_limit_m=.003,
        metric_height_from_calibrated_depth_only=True)
