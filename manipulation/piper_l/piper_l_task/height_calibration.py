"""Explicit near-field height calibration; does not grant actuator authority.

Preserves the original hand-eye rotation and refines only its flange-Z origin.
Depth outside the physically checked interval is excluded, never extrapolated.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from .geometry import transform
from .model import PiperLModel


def read_profile(path, root):
    root=Path(root).resolve();path=Path(path).resolve();path.relative_to(root)
    p=json.loads(path.read_text())
    if (p.get('kind')!='NEAR_FIELD_AXIAL_HEIGHT_CALIBRATION'
        or p.get('independent_height_pass') is not True
        or p.get('independent_depth_pass') is not True
        or p.get('original_numeric_held_out_pass') is not True
        or p.get('hardware_execution_permitted') is not False):
        raise ValueError('verified height/depth evidence with no actuator authority required')
    for name,digest in p['source_sha256'].items():
        source=(root/name).resolve();source.relative_to(root)
        if hashlib.sha256(source.read_bytes()).hexdigest()!=digest:
            raise ValueError('height calibration source changed: '+name)
    return p


def refine_hand_eye(hand_eye, profile):
    old=transform(hand_eye['flange_from_camera_optical']);new=transform(profile['flange_from_camera_optical'])
    original=transform(profile['original_flange_from_camera_optical'])
    if (not np.allclose(old,original,atol=1e-10)
        or not np.allclose(new[:3,:3],old[:3,:3],atol=1e-10)
        or not np.allclose(new[:2,3],old[:2,3],atol=1e-10)
        or abs(new[2,3]-old[2,3])>.015):
        raise ValueError('only bounded, source-matched axial refinement allowed')
    result=copy.deepcopy(hand_eye);result['flange_from_camera_optical']=new.tolist()
    result['physical_height_verified']=True
    result['physical_point_accuracy_verified']=False
    result['hardware_execution_permitted']=False
    result['height_verification_scope']='fixed-down near-field height only; not full task commissioning'
    return result


def apply_near_depth(raw, metadata, sample, profile):
    k=metadata['intrinsics']
    if metadata['camera']['serial_number']!=profile['camera_serial']:
        raise ValueError('height calibration camera changed')
    if any(abs(k[name]-profile['color_intrinsics'][name])>.01 for name in ('fx','fy','cx','cy','width','height')):
        raise ValueError('height calibration intrinsics changed')
    if abs(metadata['depth_scale_m']-profile['factory_depth_scale_m'])>1e-10:
        raise ValueError('factory depth units changed')
    F=PiperLModel(flange_from_tcp=np.eye(4)).fk(sample['joints_rad'])
    tilt=math.degrees(math.acos(float(np.clip(-F[2,2],-1,1))))
    if tilt>profile['maximum_tool_tilt_deg']:
        raise ValueError('outside independently checked fixed-down height domain')
    scale=profile['depth_multiplier'];lo,hi=profile['valid_raw_depth_m']
    if not 1<=scale<=1.05 or not .18<=lo<hi<=.35:
        raise ValueError('bounded verified depth factor/range required')
    depth=np.asarray(raw,dtype=np.float64)*metadata['depth_scale_m']
    valid=np.isfinite(depth)&(depth>=lo)&(depth<=hi)
    if np.count_nonzero(valid)<100:
        raise ValueError('insufficient near-field samples inside calibrated depth interval')
    return np.where(valid,depth*scale,np.nan).astype(np.float32)


def observation_depth(raw, metadata, sample, profile):
    """RGB-D perception may use factory depths outside the narrow LOCAL correction.

    Never extrapolates the measured depth multiplier. The return value carries
    an explicit qualification tag; the original strict apply_near_depth stays
    available for operations which require the near-field calibration domain.
    Missing/changed camera identity, intrinsics, units and unsupported pixels
    are still hard failures.
    """
    k=metadata['intrinsics']
    if metadata['camera']['serial_number'] != profile['camera_serial']:
        raise ValueError('height calibration camera changed')
    if any(abs(k[name]-profile['color_intrinsics'][name])>.01
           for name in ('fx','fy','cx','cy','width','height')):
        raise ValueError('height calibration intrinsics changed')
    if abs(metadata['depth_scale_m']-profile['factory_depth_scale_m'])>1e-10:
        raise ValueError('factory depth units changed')
    scale=profile['depth_multiplier'];lo,hi=profile['valid_raw_depth_m']
    if not 1<=scale<=1.05 or not .18<=lo<hi<=.35:
        raise ValueError('bounded verified depth factor/range required')
    F=PiperLModel(flange_from_tcp=np.eye(4)).fk(sample['joints_rad'])
    tilt=math.degrees(math.acos(float(np.clip(-F[2,2],-1,1))))
    depth=np.asarray(raw,dtype=np.float64)*metadata['depth_scale_m']
    inside=np.isfinite(depth)&(depth>=lo)&(depth<=hi)
    if tilt<=profile['maximum_tool_tilt_deg'] and np.count_nonzero(inside)>=100:
        return np.where(inside,depth*scale,np.nan).astype(np.float32),dict(
            mode='VERIFIED_LOCAL_DEPTH_CORRECTION',physical_height_verified=True,
            flange_tilt_deg=tilt,raw_depth_domain_m=[lo,hi])
    # Only use factory-native aligned depths, never the out-of-domain multiplier.
    # Intrinsics and the actually observed table/object geometry remain checked
    # by the existing perception and contact planning stages.
    factory=np.isfinite(depth)&(depth>=.15)&(depth<=1.25)
    if np.count_nonzero(factory)<100:
        raise ValueError('insufficient valid factory-depth pixels for observation')
    return np.where(factory,depth,np.nan).astype(np.float32),dict(
        mode='FACTORY_RAW_DEPTH_UNCALIBRATED_HEIGHT',physical_height_verified=False,
        flange_tilt_deg=tilt,raw_depth_domain_m=[lo,hi],
        warning='local depth multiplier not applied; task geometry must be corroborated by fresh support and multiple views')


def hand_eye_for_report(report, root):
    root=Path(root);base=root/'config/hand_eye_20261024.json'
    hand_eye=json.loads(base.read_text());sources=[base]
    if report.get('height_calibration_profile'):
        reference=report['height_calibration_profile'];path=(root/reference['file']).resolve()
        path.relative_to(root.resolve())
        if hashlib.sha256(path.read_bytes()).hexdigest()!=reference['sha256']:
            raise ValueError('scene height calibration profile changed')
        p=read_profile(path,root);hand_eye=refine_hand_eye(hand_eye,p)
        sources.append(path)
        sources.extend(root/name for name in p['source_sha256'])
        if p.get('support_plane_policy')=='LIVE_RGBD':
            from .sensor_geometry import qualification
            audit=qualification(p,root)
            sources.append(root/'piper_l_task/sensor_geometry.py')
            if p.get('rgbd_point_chain_validation'):
                sources.append(root/p['rgbd_point_chain_validation']['file'])
                sources.extend(root/name for name in audit['source_sha256'])
            if p.get('sensor_chain_validation'):
                sources.append(root/p['sensor_chain_validation']['file'])
                sources.extend(root/name for name in audit['source_sha256'])
        if p.get('workspace_geometry_evidence'):
            from .workspace_geometry import evaluate_file
            evidence=root/p['workspace_geometry_evidence']['file']
            if hashlib.sha256(evidence.read_bytes()).hexdigest()!=p['workspace_geometry_evidence']['sha256']:
                raise ValueError('workspace geometry evidence changed')
            audit,_=evaluate_file(evidence,root)
            if audit['status']!='VALIDATED_MEASURED_COVERAGE':
                raise ValueError('cross-pose geometry validation failed; do not descend')
            sources.append(evidence)
            sources.extend(root/name for name in audit['source_sha256'])
            sources.append(root/'piper_l_task/workspace_geometry.py')
    return hand_eye,list(dict.fromkeys(sources))


def checked_registered_table(points, registered):
    """Use a measured workcell plane only when live local depth agrees.

    Points must be visible table samples around the current object, with object
    masks excluded. This does not remove other scene obstacles.
    """
    n=np.asarray(registered['normal'],float);d=float(registered['offset_m'])
    pts=np.asarray(points,float)
    if (n.shape!=(3,) or not np.isfinite(n).all() or not math.isfinite(d)
        or abs(np.linalg.norm(n)-1)>1e-6 or n[2]<.99
        or registered.get('held_out_pass') is not True):
        raise ValueError('invalid independently checked registered table')
    return _checked_table_points(points,n,d,
        assumption='registered rigid-board table; fixed base/table/mount; checked against live local depth',
        source='registered_table_with_live_depth_check')


def checked_session_table(points,reference,sample,root):
    import time
    from .local_table_reference import check_domain
    tcp=json.loads((Path(root)/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    pose=PiperLModel(flange_from_tcp=tcp).fk(sample['joints_rad'])
    check_domain(reference,pose,now=time.time(),
        boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    n=np.asarray(reference['normal'],float);d=float(reference['offset_m'])
    if n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>1e-6 or n[2]<.99 or not math.isfinite(d):
        raise ValueError('invalid measured session table')
    return _checked_table_points(points,n,d,
        assumption='local reference checked by two stationary exposures and independent ruler height; bounded view only',
        source='measured_local_table_with_live_depth_check')


def _checked_table_points(points,n,d,*,assumption,source):
    pts=np.asarray(points,float)
    if pts.ndim!=2 or pts.shape[1]!=3 or len(pts)<150 or not np.isfinite(pts).all():
        raise ValueError('insufficient live local table support')
    residual=pts@n+d
    support=np.abs(residual)<=.006
    median=float(np.median(residual));p95=float(np.percentile(np.abs(residual),95))
    if abs(median)>.003 or p95>.006 or support.mean()<.95:
        raise ValueError('live table disagrees with registered plane; do not descend: '
            f'median={median*1000:+.2f}mm, p95={p95*1000:.2f}mm, '
            f'support={support.mean():.1%}, points={len(pts)}')
    return dict(normal=n.tolist(),offset_m=d,support_ratio=float(support.mean()),
        points=int(len(pts)),p95_residual_m=p95,median_signed_residual_m=median,
        assumption=assumption,source=source)
