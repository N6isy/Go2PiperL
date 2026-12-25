"""Choose a safe, *already measured* top-view handoff before planning a second view.

Policy only: no controller, network, CAN, or SDK access. A coarse proposal is
not grasp geometry. Downstream full-object RGB-D, depth-domain, planning and
full-path collision checks remain mandatory before any motion or contact.
"""
from __future__ import annotations

import math
import numpy as np


def decision(sample, metadata, hand_eye, hint):
    """Use existing measured view only if it already covers the target.

    The old D1 pipeline unconditionally searched a SECOND 35-60 cm top pose
    even though the Go2 side-view is already nearly vertical. These tests are
    about whether to skip redundant observation motion, NOT grasp acceptance.
    """
    from .tabletop import camera_transform
    from .observation_envelope import coarse_obstacle
    from .object_profiles import profiles
    from .geometry import unit

    # Hard data-integrity checks deliberately fail rather than invoke a fallback.
    if hint['actual_start_joints_rad'] != sample['joints_rad']:
        raise ValueError('coarse hint and current measured joints differ')
    if abs(float(hint['camera_stamp_s']) - float(sample['camera_stamp_s'])) > .001:
        raise ValueError('coarse hint must be bound to this fresh RGB-D frame')
    obstacle=coarse_obstacle(hint)
    p=profiles()[hint['target_class']]
    if hint['target_class']=='bowl':
        footprint_m=float(p['radius_m'])
    elif hint['target_class']=='zucchini':
        footprint_m=.5*math.hypot(float(p['length_m']),float(p['width_m']))
    else:
        footprint_m=float(p['width_m'])/math.sqrt(2)
    camera=camera_transform(sample, metadata, hand_eye)
    gravity_angle_deg=math.degrees(math.acos(float(np.clip(-camera[2,2],-1.,1.))))
    normal=unit(hint['table']['normal'])
    optical=np.asarray(camera[:3,2],float)
    angle_deg=math.degrees(math.acos(float(np.clip(np.dot(optical,-normal),-1.,1.))))
    # Go2's live fitted tabletop normal can be 6-7 degrees from gravity even
    # when the camera is near-vertical. Do not silently change table fitting.
    target=np.asarray(hint['observation_target_base_m'],float)
    pc=camera[:3,:3].T@(target-camera[:3,3]);depth=float(pc[2])
    k=metadata['intrinsics']
    width,height=(float(k[x]) for x in ('width','height'))
    fx,fy,cx,cy=(float(k[x]) for x in ('fx','fy','cx','cy'))
    finite=all(math.isfinite(v) for v in (depth,angle_deg,width,height,fx,fy,cx,cy,*pc))
    if not finite or min(width,height,fx,fy)<=0:raise ValueError('nonfinite or invalid live camera projection')
    u,v=cx+fx*float(pc[0])/depth if depth>0 else math.inf,cy+fy*float(pc[1])/depth if depth>0 else math.inf
    # Enclose the physical object footprint in any heading plus image-boundary
    # padding around the already-detected target; avoid mistaking a clipped hint
    # for a fully observed target while not inflating by blind-search radius.
    image_radius=footprint_m*max(fx,fy)/depth if depth>0 else math.inf
    margin=12.
    framing=(u-image_radius-margin>=0 and u+image_radius+margin<width
             and v-image_radius-margin>=0 and v+image_radius+margin<height)
    reasons=[]
    if gravity_angle_deg>5.:reasons.append('camera not vertical within live top-view 5deg')
    if angle_deg>10.:reasons.append('camera not normal to fitted tabletop within 10deg')
    if not .35<=depth<=.60:reasons.append('current target distance outside existing top-view 0.35..0.60m')
    if not framing:reasons.append('coarse target uncertainty footprint not fully inside image')
    return dict(status='USE_CURRENT_VIEW' if not reasons else 'PLAN_SECOND_VIEW',
        reasons=reasons, camera_table_angle_deg=angle_deg, camera_gravity_angle_deg=gravity_angle_deg,
        target_depth_m=depth,
        target_center_pixel=[float(u),float(v)], image_radius_px=float(image_radius),
        camera_stamp_s=float(sample['camera_stamp_s']),
        grasp_geometry_valid=False, hardware_execution_permitted=False)
