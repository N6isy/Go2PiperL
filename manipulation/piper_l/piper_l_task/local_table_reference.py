"""Measured local desktop reference; no depth/extrinsic edits or actuator I/O.

Two stationary views and one independent ruler height constrain a local task
reference. This is not a hand-eye recalibration or a whole-workspace certificate.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def prepare(planes, poses, samples, measured_height_m):
    if len(planes)!=2 or len(poses)!=2 or len(samples)!=2:
        raise ValueError('two independent stationary exposures required')
    if not math.isfinite(measured_height_m) or not .10<=measured_height_m<=.25:
        raise ValueError('bounded manual fingertip-to-table height required')
    if (samples[1]['camera_stamp_s']<=samples[0]['camera_stamp_s']
            or max(abs(a-b) for a,b in zip(samples[0]['joints_rad'],samples[1]['joints_rad']))>math.radians(.15)):
        raise ValueError('different stationary exposures at the measured pose required')
    for s in samples:
        if s.get('kind')!='STATIONARY_TABLETOP_RGBD' or s.get('max_stationary_range_deg',1)>.15:
            raise ValueError('stationary capture required')
    normals=[];offsets=[];heights=[]
    for plane,pose in zip(planes,poses):
        n=np.asarray(plane['normal'],float);d=float(plane['offset_m']);t=np.asarray(pose,float)
        if (n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>.001 or n[2]<.99
                or not math.isfinite(d) or plane.get('support_ratio',0)<.95
                or plane.get('p95_residual_m',1)>.003 or plane.get('points',0)<150
                or t.shape!=(4,4) or not np.isfinite(t).all()):
            raise ValueError('high-support finite local plane required')
        # Compare the ruler's VERTICAL distance, not oblique range to the plane.
        height=float((t[:3,3]@n+d)/n[2]);heights.append(height)
        if abs(height-measured_height_m)>.003:
            raise ValueError('live plane does not agree with independent ruler height within3mm')
        normals.append(n);offsets.append(d)
    if (abs(heights[0]-heights[1])>.002
            or np.dot(normals[0],normals[1])<math.cos(math.radians(1))):
        raise ValueError('local plane is not repeatable across stationary exposures')
    n=(normals[0]+normals[1])/2;length=np.linalg.norm(n);d=sum(offsets)/2/length;n/=length
    return dict(kind='MEASURED_LOCAL_TABLE_REFERENCE',normal=n.tolist(),offset_m=d,
        validation='two stationary views plus one manual vertical height; no moved-pose validation',
        measured_vertical_height_m=measured_height_m,predicted_vertical_heights_m=heights,
        reference_tcp_pose=np.asarray(poses[1]).tolist(),maximum_horizontal_shift_m=.065,
        maximum_orientation_change_deg=5.,maximum_lifetime_s=3600.,
        physical_full_pose_verified=False,hardware_execution_permitted=False)


def check_domain(reference,tcp_pose,*,now,boot_id):
    if (reference.get('kind')!='MEASURED_LOCAL_TABLE_REFERENCE'
            or reference.get('hardware_execution_permitted') is not False
            or reference.get('physical_full_pose_verified') is not False
            or reference.get('boot_id')!=boot_id
            or not 0<=now-reference['created_wall_s']<=reference['maximum_lifetime_s']):
        raise ValueError('local table reference expired, wrong boot or wrong scope')
    if (reference['maximum_lifetime_s']>3600 or reference['maximum_horizontal_shift_m']>.065
            or reference['maximum_orientation_change_deg']>5):
        raise ValueError('unreviewed local reference domain')
    current=np.asarray(tcp_pose,float);anchor=np.asarray(reference['reference_tcp_pose'],float)
    n=np.asarray(reference['normal'],float)
    delta=current[:3,3]-anchor[:3,3];lateral=delta-n*np.dot(delta,n)
    if (np.linalg.norm(lateral)>reference['maximum_horizontal_shift_m']
            or Rotation.from_matrix(anchor[:3,:3].T@current[:3,:3]).magnitude()>
                math.radians(reference['maximum_orientation_change_deg'])):
        raise ValueError('outside independently height-checked local view; no global extrapolation')
    return reference
