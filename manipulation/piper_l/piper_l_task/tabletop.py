"""Real stationary RGB-D to portable cube grasp geometry. No hardware control."""
import math
import numpy as np
from .geometry import transform
from .model import PiperLModel
from .perception import fit_ground_plane_ransac,fit_square_on_plane,intersect_rays_with_plane,undistorted_rays
from .strategies import ObjectGeometry,candidates


def camera_transform(sample,metadata,hand_eye):
    if (sample.get('kind')!='STATIONARY_TABLETOP_RGBD'
        or sample.get('units')!='m_rad' or sample.get('stationary_span_s',0)<.4
        or not math.isfinite(sample.get('joint_camera_max_delta_s',math.inf))
        or not 0<=sample['joint_camera_max_delta_s']<=.03
        or not 0<=sample.get('max_stationary_range_deg',math.inf)<=.15):
        raise ValueError('synchronized stationary tabletop observation required')
    if (hand_eye.get('status')!='NUMERIC_FIT_AND_HELD_OUT_PASS'
        or metadata['camera']['serial_number']!=hand_eye['camera_serial']
        or hand_eye.get('parent_frame')!='link6'
        or hand_eye.get('child_frame')!='piper_l_camera_color_optical_frame'):
        raise ValueError('matching PiPER-L wrist hand-eye calibration required')
    k=metadata['intrinsics'];saved=hand_eye['color_intrinsics']
    for name in ('width','height','fx','fy','cx','cy'):
        if not math.isfinite(k[name]) or abs(k[name]-saved[name])>.01:
            raise ValueError('camera intrinsics changed since hand-eye calibration')
    if any(metadata.get('original_distortion_coefficients',[1])):
        raise ValueError('unreviewed distortion model')
    model=PiperLModel(flange_from_tcp=np.eye(4))
    flange=model.fk(sample['joints_rad'])
    if np.max(np.abs(flange-transform(sample['base_from_flange'])))>1e-7:
        raise ValueError('recorded flange pose does not match actual joint FK')
    return flange@transform(hand_eye['flange_from_camera_optical'])


def points_from_depth(depth_m,k,base_from_camera,mask=None,stride=1):
    depth=np.asarray(depth_m)
    valid=np.isfinite(depth)&(depth>=.18)&(depth<=1.2)
    if mask is not None:
        if np.asarray(mask).shape!=depth.shape:raise ValueError('mask/depth shape mismatch')
        valid &= np.asarray(mask,dtype=bool)
    select=np.zeros(depth.shape,dtype=bool);select[::stride,::stride]=True;valid &= select
    v,u=np.nonzero(valid);z=depth[v,u]
    pc=np.column_stack(((u-k['cx'])*z/k['fx'],(v-k['cy'])*z/k['fy'],z))
    t=transform(base_from_camera)
    return pc@t[:3,:3].T+t[:3,3],v,u


def table_plane(depth_m,k,base_from_camera,excluded_mask=None,*,legacy_desktop_roi=False,
                support_mask=None,gravity_up=(0.,0.,1.),orientation_depth_m=None):
    mask=None if excluded_mask is None else ~np.asarray(excluded_mask,dtype=bool)
    if support_mask is not None:
        mask=np.asarray(support_mask,dtype=bool) if mask is None else mask & np.asarray(support_mask,dtype=bool)
    points,metric_v,metric_u=points_from_depth(depth_m,k,base_from_camera,mask,stride=8)
    if legacy_desktop_roi:
        # Retained only for old diagnostics / desktop's initial folded-pose
        # clearance check. The D1 task perception explicitly disables this ROI.
        keep=(np.abs(points[:,0])<.65)&(points[:,1]>.12)&(points[:,1]<.85)&(points[:,2]>-.15)&(points[:,2]<.06)
        points=points[keep]
    if len(points)<150:raise ValueError('insufficient visible support-surface depth')
    orientation_quality=None
    if orientation_depth_m is None:
        n,d,inliers=fit_ground_plane_ransac(points,gravity_up,distance_threshold=.006,normal_tolerance_deg=8,iterations=160)
    else:
        if legacy_desktop_roi:raise ValueError('dual-depth normal is for live support only')
        from .support_normal import orientation
        factory,_,_=points_from_depth(orientation_depth_m,k,base_from_camera,mask,stride=8)
        n,orientation_quality=orientation(factory,gravity_up)
        # Keep only metric pixels that belong to the RAW support plane too.
        # Range clipping must not turn a small foreground object into the table.
        origin=transform(base_from_camera)[:3,3]
        ratio=np.asarray(orientation_depth_m)[metric_v,metric_u]/np.asarray(depth_m)[metric_v,metric_u]
        raw_metric=origin+(points-origin)*ratio[:,None]
        same_surface=np.isfinite(ratio)&(abs(raw_metric@n+orientation_quality['factory_offset_m'])<=.003)
        points=points[same_surface]
        if len(points)<150:raise ValueError('insufficient calibrated samples of the raw support plane')
        # Never use raw out-of-domain positions to set the metric plane height.
        d=-float(np.median(points@n));inliers=abs(points@n+d)<=.006

    if inliers.mean()<.4:raise ValueError('table plane support too weak')
    residual=np.abs(points[inliers]@n+d)
    return dict(normal=n.tolist(),offset_m=float(d),support_ratio=float(inliers.mean()),
        points=int(inliers.sum()),p95_residual_m=float(np.percentile(residual,95)),
        normal_estimator='factory_depth_orientation_calibrated_offset' if orientation_quality else 'single_depth_plane',
        orientation_quality=orientation_quality,
        source='legacy_desktop_depth_roi' if legacy_desktop_roi else 'live_rgbd_support',
        assumption='current RGB-D support fit; calibrated sensor and current gravity required; no historical plane')


def cube_geometry(depth_m,k,base_from_camera,detection,plane,expected_size_m=.05,*,pregrasp_m=.08):
    if not math.isfinite(pregrasp_m) or not .065<=pregrasp_m<=.12:
        raise ValueError('pregrasp clearance must be65..120mm')
    if (detection.class_name!='yellow_cube' or not detection.accepted or not detection.depth_verified
        or not math.isfinite(detection.confidence) or detection.confidence<.6):
        raise ValueError('locked yellow_cube with accepted depth and confidence >=0.6 required')
    if not .025<=expected_size_m<=.08:raise ValueError('explicit physical cube size required')
    x0,y0,x1,y1=detection.bbox_xyxy
    if x0<=4 or y0<=4 or x1>=k['width']-5 or y1>=k['height']-5:
        raise ValueError('cube is clipped by the image boundary; adjust observation pose before fitting')
    points,v,u=points_from_depth(depth_m,k,base_from_camera,detection.mask)
    n=np.asarray(plane['normal']);d=plane['offset_m']
    height=points@n+d
    top=np.abs(height-expected_size_m)<=.006
    if top.sum()<60:raise ValueError('too few depth-verified pixels at the expected cube top height')
    # As in the old FINETUNE strategy: isolate the top face, fit its rectangle.
    # No HSV or other-object fallback in this first migration test.
    # D1 FINE/FINETUNE: use depth to select the top face, then intersect its
    # image rays with the verified top plane. Raw depth noise must not move
    # each fitted XY point independently along an oblique camera ray.
    pixels=np.column_stack((u[top],v[top]))
    intrinsic=[k['fx'],0,k['cx'],0,k['fy'],k['cy'],0,0,1]
    rays=undistorted_rays(pixels,intrinsic,[0.]*5)@np.asarray(base_from_camera)[:3,:3].T
    selected=intersect_rays_with_plane(np.asarray(base_from_camera)[:3,3],rays,n,d-expected_size_m)
    center,axis,corners=fit_square_on_plane(selected,n)
    top_fraction=float(top.sum()/np.count_nonzero(detection.mask))
    valid_top_fraction=float(top.mean())
    outline_method='depth_selected_top'
    depth_sides=np.linalg.norm(np.roll(corners,-1,axis=0)-corners,axis=1)
    # Calibrated depth-range clipping can remove an entire edge of an otherwise
    # complete RGB silhouette. A partial depth patch is not the physical size.
    # D1 already provides ray/plane rectangle fitting; reuse it on the full
    # outline ONLY when substantial, correctly elevated depth corroborates it
    # and the near-down view limits visible-side projection ambiguity.
    camera_down=float(np.asarray(base_from_camera)[:3,2]@(-n))
    if top_fraction<.9 and camera_down>=.9:
        if top_fraction<.25 or valid_top_fraction<.6:
            raise ValueError('incomplete cube depth lacks distributed top-height support')
        mask_v,mask_u=np.nonzero(detection.mask)
        full_rays=undistorted_rays(np.column_stack((mask_u,mask_v)),intrinsic,[0.]*5)@np.asarray(base_from_camera)[:3,:3].T
        full_top=intersect_rays_with_plane(np.asarray(base_from_camera)[:3,3],full_rays,n,d-expected_size_m)
        center,axis,corners=fit_square_on_plane(full_top,n)
        outline_method='complete_rgb_outline_with_verified_top_depth'
    center+=(expected_size_m-(center@n+d))*n
    side=np.linalg.norm(np.roll(corners,-1,axis=0)-corners,axis=1)
    if np.min(side)<.65*expected_size_m or np.max(side)>1.25*expected_size_m:
        raise ValueError('cube top shape/scale inconsistent with the known object: '+str(dict(
            sides_mm=(side*1000).tolist(),expected_mm=expected_size_m*1000,top_depth_fraction=top_fraction,
            outline_method=outline_method)))
    geometry=ObjectGeometry('yellow_cube','piper_l_base',tuple(center),tuple(axis),expected_size_m)
    options=candidates(geometry,'yellow_cube',gravity_up=n,pregrasp_m=pregrasp_m,insertion_m=.012,lift_m=.03)
    return geometry,options,dict(top_depth_pixels=int(top.sum()),top_sides_m=side.tolist(),
        depth_selected_sides_m=depth_sides.tolist(),top_depth_mask_fraction=top_fraction,
        valid_depth_top_fraction=valid_top_fraction,outline_method=outline_method,
        top_corners_base_m=corners.tolist(),table_clearance_at_grasp_m=expected_size_m-.012,
        pregrasp_clearance_m=pregrasp_m,
        model='D1 depth-selected top rays / verified top plane / minAreaRect + portable four-way candidates')
