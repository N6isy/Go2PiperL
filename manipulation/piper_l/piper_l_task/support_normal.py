"""Scale-invariant raw-depth orientation; metric offset is estimated separately."""
import numpy as np

def orientation(points,up,*,tolerance_deg=8.,minimum_points=150):
    from .perception import fit_ground_plane_ransac
    cloud=np.asarray(points,float)
    if cloud.ndim!=2 or cloud.shape[1]!=3 or len(cloud)<minimum_points or not np.isfinite(cloud).all():
        raise ValueError('insufficient finite factory-depth orientation support')
    n,d,inliers=fit_ground_plane_ransac(cloud,up,distance_threshold=.003,normal_tolerance_deg=tolerance_deg,iterations=160)
    p95=float(np.percentile(abs(cloud[inliers]@n+d),95))
    if inliers.mean()<.8 or p95>.003:raise ValueError('factory-depth plane orientation unreliable')
    return n,dict(factory_offset_m=float(d),points=int(inliers.sum()),support_ratio=float(inliers.mean()),p95_residual_m=p95)
