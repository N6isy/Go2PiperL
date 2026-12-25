"""Compare NEW stationary support fits; never compare to a historical plane."""
import math
import numpy as np


def consistent_pair(reference,current):
    for report in (reference,current):
        table=report['table']
        if (report.get('support_plane_policy')!='LIVE_RGBD' or report.get('diagnostic_only')
                or table.get('source')!='live_rgbd_support' or table.get('points',0)<150
                or table.get('support_ratio',0)<.4 or table.get('p95_residual_m',1)>.006):
            raise ValueError('two current high-support RGB-D planes required')
    n1=np.asarray(reference['table']['normal'],float);n2=np.asarray(current['table']['normal'],float)
    d1=float(reference['table']['offset_m']);d2=float(current['table']['offset_m'])
    if (n1.shape!=(3,) or n2.shape!=(3,) or not np.isfinite([*n1,*n2,d1,d2]).all()
            or abs(np.linalg.norm(n1)-1)>1e-6 or abs(np.linalg.norm(n2)-1)>1e-6):
        raise ValueError('finite unit support normals required')
    if n1@n2<math.cos(math.radians(1)):raise ValueError('new support observations disagree in orientation')
    for r in (reference,current):
        p=np.asarray(r['object_geometry']['surface_center_m'],float)
        if p.shape!=(3,) or not np.isfinite(p).all():raise ValueError('finite current target required')
        if abs(p@(n1-n2)+d1-d2)>.003:
            raise ValueError('new support observations disagree by more than3mm at the target')
    return True
