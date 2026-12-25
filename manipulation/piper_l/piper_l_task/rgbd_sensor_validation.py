"""Frozen-calibration validation of the RGB-D point chain actually used by D1.

Uses indexed RGB board corners + independently fitted valid DEPTH planes, not
PnP translations/rotations. Fits no camera/hand-eye/depth correction. Different
captures from parameter fitting are mandatory. Qualification covers point and
support-normal consistency in the documented depth/tool-tilt domain only.
"""
import hashlib,json,math
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import transform
from .model import PiperLModel
from .height_calibration import read_profile


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def audit(profile,samples,root):
    from .perception import fit_ground_plane_ransac,intersect_rays_with_plane
    root=Path(root).resolve();fitted=read_profile(root/profile['sensor_source_profile'],root)
    model=PiperLModel(flange_from_tcp=np.eye(4));H=transform(profile['flange_from_camera_optical'])
    lo,hi=profile['valid_raw_depth_m'];rows=[];accepted=[];board=None;seen=set()
    for name in samples:
        file=(root/name).resolve();file.relative_to(root)
        if name in fitted['source_sha256']:raise ValueError('fit capture reused as independent validation')
        s=json.loads(file.read_text());m=json.loads((file.parent/'camera_metadata.json').read_text())
        if board is None:board=s['board']
        if (board!=s['board'] or s['camera_stamp_s'] in seen or s['max_stationary_range_deg']>.15
            or s['stationary_span_s']<.4 or s['joint_camera_max_delta_s']>.03 or s['reprojection_rms_px']>.8):
            raise ValueError('invalid/duplicate synchronized independent board sample')
        seen.add(s['camera_stamp_s']);k=m['intrinsics']
        if m['serial']!=profile['camera_serial'] or abs(m['depth_scale_m']-profile['factory_depth_scale_m'])>1e-10:
            raise ValueError('validation sensor identity or depth units changed')
        if any(abs(k[a]-profile['color_intrinsics'][a])>.01 for a in ('fx','fy','cx','cy','width','height')):
            raise ValueError('validation intrinsics changed')
        F=model.fk(s['joints_rad'])
        if not np.allclose(F,transform(s['base_from_flange']),atol=1e-7,rtol=0):raise ValueError('validation FK mismatch')
        C=F@H;tilt=math.degrees(math.acos(float(np.clip(-F[2,2],-1,1))))
        row=dict(source=name,tool_tilt_deg=tilt,accepted=False)
        if tilt>profile['maximum_tool_tilt_deg']:
            rows.append(dict(row,excluded='outside calibrated absolute tool tilt'));continue
        with np.load(file.parent/'camera_snapshot.npz',allow_pickle=False) as z:raw=z['depth_u16'].copy()
        uv=np.asarray(s['image_corners'],float);mask=np.zeros(raw.shape,np.uint8)
        cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(uv).astype(np.int32)),255)
        mask=cv2.erode(mask,np.ones((7,7),np.uint8))
        v,u=np.nonzero(mask);v,u=v[::4],u[::4];factory_z=raw[v,u].astype(float)*m['depth_scale_m']
        # Orientation is scale invariant. Estimate it from the complete raw
        # board patch rather than a narrow strip created by metric-range clipping.
        orientation_good=np.isfinite(factory_z)&(factory_z>=.18)&(factory_z<=1.2)
        ov,ou,oz=v[orientation_good],u[orientation_good],factory_z[orientation_good]
        if len(oz)<300:raise ValueError('insufficient factory-depth board orientation support')
        orientation_cloud=np.c_[(ou-k['cx'])*oz/k['fx'],(ov-k['cy'])*oz/k['fy'],oz]
        from .support_normal import orientation
        n,orientation_quality=orientation(orientation_cloud,C[:3,:3].T@np.array([0.,0.,1.]),tolerance_deg=8.,minimum_points=300)
        good=np.isfinite(factory_z)&(factory_z>=lo)&(factory_z<=hi);v,u,z=v[good],u[good],factory_z[good]
        if len(z)<120:rows.append(dict(row,excluded='insufficient depth pixels in calibrated interval'));continue
        cloud=np.c_[(u-k['cx'])*z/k['fx'],(v-k['cy'])*z/k['fy'],z]*profile['depth_multiplier']
        raw_valid=cloud/profile['depth_multiplier']
        same_surface=abs(raw_valid@n+orientation_quality['factory_offset_m'])<=.003
        cloud=cloud[same_surface]
        if len(cloud)<120:raise ValueError('insufficient common raw/metric board support')
        # Only calibrated in-domain depths determine metric offset/positions.
        d=-float(np.median(cloud@n));inliers=abs(cloud@n+d)<=.003
        p95=float(np.percentile(abs(cloud[inliers]@n+d),95))
        if inliers.mean()<.8 or p95>.003:raise ValueError('board valid-domain depth plane is unreliable')
        rays=np.c_[(uv[:,0]-k['cx'])/k['fx'],(uv[:,1]-k['cy'])/k['fy'],np.ones(len(uv))]
        corners=intersect_rays_with_plane(np.zeros(3),rays,n,d)
        raw_z=corners[:,2]/profile['depth_multiplier'];valid=(raw_z>=lo)&(raw_z<=hi)
        world=corners@C[:3,:3].T+C[:3,3]
        rows.append(dict(row,accepted=True,depth_pixels=len(z),plane_p95_m=p95,valid_corner_count=int(valid.sum())))
        accepted.append(dict(world=world,valid=valid,n=C[:3,:3]@n,F=F))
    if len(accepted)<4:raise ValueError('four independent in-domain views required')
    common=np.logical_and.reduce([x['valid'] for x in accepted]);ids=np.flatnonzero(common)
    cols,lines,side=(board[k] for k in ('inner_columns','inner_rows','square_m'))
    if len(ids)<12 or np.ptp(ids%cols)<2 or np.ptp(ids//cols)<2:
        raise ValueError('insufficient shared two-dimensional in-domain board coverage')
    # Known metric corners validate scale without refitting it. All pairwise
    # distances include diagonal baselines, not only neighbouring pixels.
    xyz=np.c_[np.mgrid[0:cols,0:lines].T.reshape(-1,2)*side,np.zeros(cols*lines)][common]
    metric=np.linalg.norm(xyz[:,None]-xyz[None,:],axis=2)
    metric_error=max(float(abs(np.linalg.norm(x['world'][common,None]-x['world'][None,common],axis=2)-metric).max()) for x in accepted)
    first=accepted[0];error=max(float(np.linalg.norm(x['world'][common]-first['world'][common],axis=1).max()) for x in accepted)
    normal=max(float(np.degrees(np.arccos(np.clip(x['n']@first['n'],-1,1)))) for x in accepted)
    relative=np.array([Rotation.from_matrix(first['F'][:3,:3].T@x['F'][:3,:3]).as_rotvec() for x in accepted[1:]])
    singular=np.linalg.svd(relative,compute_uv=False);reasons=[]
    if error>.003:reasons.append('independent RGB-D world point variation exceeds 3mm')
    if normal>1:reasons.append('independent RGB-D support normal variation exceeds 1degree')
    if metric_error>.001:reasons.append('known board metric scale differs by more than 1mm')
    if len(singular)<2 or singular[1]<.15:reasons.append('insufficient independent multi-axis rotation')
    return dict(status='RGBD_POINT_CHAIN_CONSISTENCY_PASS' if not reasons else 'RGBD_POINT_CHAIN_VALIDATION_FAILED',
        reasons=reasons,max_corner_error_m=error,max_normal_error_deg=normal,max_board_metric_error_m=metric_error,
        rotation_singular_values=singular.tolist(),common_valid_corner_count=len(ids),sample_count=len(accepted),observations=rows,
        calibration_refitted=False,pnp_pose_used_for_3d=False,normal_estimator='factory_depth_orientation_calibrated_offset',out_of_domain_metric_depth_used=False,normal_uses_complete_factory_depth_patch=True,
        scope='RGB-D points and support normals only; measured class orientation remains checked at each fresh visual boundary',
        absolute_point_accuracy_verified=False,hardware_execution_permitted=False)


def evaluate(profile,path,root):
    from .sensor_geometry import sensor_signature
    root=Path(root).resolve();path=Path(path).resolve();path.relative_to(root)
    e=json.loads(path.read_text())
    if e.get('kind')!='PIPER_L_INDEPENDENT_RGBD_SENSOR_EVIDENCE' or e.get('sensor_signature')!=sensor_signature(profile):
        raise ValueError('RGB-D evidence/profile mismatch')
    required=[Path(__file__).resolve(),root/'piper_l_task/support_normal.py',root/'piper_l_task/tabletop.py',root/'piper_l_task/sensor_geometry.py',PiperLModel(flange_from_tcp=np.eye(4)).urdf]
    for name in e['samples']:
        f=(root/name).resolve();f.relative_to(root);required.extend([f,f.parent/'camera_metadata.json',f.parent/'camera_snapshot.npz'])
    for f in required:
        if e['source_sha256'].get(str(f.relative_to(root)))!=sha(f):raise ValueError('unbound RGB-D validation input: '+str(f))
    for name,digest in e['source_sha256'].items():
        f=(root/name).resolve();f.relative_to(root)
        if sha(f)!=digest:raise ValueError('changed RGB-D evidence input')
    result=audit(profile,e['samples'],root);result['source_sha256']=e['source_sha256'];return result
