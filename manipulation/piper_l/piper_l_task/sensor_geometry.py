"""Sensor/tool calibration qualification, independent of a fixed world plane.

No historical TCP centre, working radius, world-plane offset or pose hull is a
normal task condition. Calibration observations validate the frozen measurement
chain; the task still fits its support surface from every NEW RGB-D exposure.
All results remain evidence, never actuator permissions.
"""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import transform
from .height_calibration import read_profile
from .model import PiperLModel

FIXED_FIELDS=('registered_table','session_table_reference','workcell_table_reference','workspace_geometry_evidence')
SENSOR_FIELDS=('camera_serial','color_intrinsics','factory_depth_scale_m',
    'original_flange_from_camera_optical','flange_from_camera_optical',
    'depth_multiplier','valid_raw_depth_m','maximum_tool_tilt_deg')


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def sensor_signature(profile):
    return hashlib.sha256(json.dumps({k:profile[k] for k in SENSOR_FIELDS},sort_keys=True).encode()).hexdigest()


def require_live_profile(profile):
    if profile.get('support_plane_policy')!='LIVE_RGBD' or any(k in profile for k in FIXED_FIELDS):
        raise ValueError('normal task requires sensor-only LIVE_RGBD calibration; fixed-table profiles are diagnostic only')


def derive(source,root):
    root=Path(root).resolve();source=Path(source).resolve();source.relative_to(root)
    original=read_profile(source,root);p=copy.deepcopy(original)
    for key in FIXED_FIELDS+('sensor_chain_validation',):p.pop(key,None)
    p.update(support_plane_policy='LIVE_RGBD',
        scope='unchanged verified near-field sensor parameters; support plane refitted per exposure; cross-pose qualification separate',
        sensor_source_profile=str(source.relative_to(root)),sensor_source_sha256=sha(source))
    p['source_sha256'][str(source.relative_to(root))]=sha(source)
    # Do not copy or manufacture any new physical acceptance flag.
    return p


def audit_captures(profile,samples,model):
    """Freeze calibration, compare ALL board corners in an unmoved-board batch.

    These captures must be independent of the sensor parameter fit. A successful
    audit is consistency evidence, not a full absolute-position certificate.
    Independent depth/height reference checks are preserved from read_profile.
    """
    if len(samples)<4:raise ValueError('anchor plus at least three independent validation captures required')
    board=samples[0]['board'];cols,rows,side=(board[k] for k in ('inner_columns','inner_rows','square_m'))
    if (type(cols) is not int or type(rows) is not int or min(cols,rows)<3
            or not np.isfinite(side) or not .002<=side<=.1):raise ValueError('known metric board required')
    xyz=np.c_[np.mgrid[0:cols,0:rows].T.reshape(-1,2)*side,np.zeros(cols*rows)]
    hand=transform(profile['flange_from_camera_optical']);world=[];poses=[];stamps=[]
    for s in samples:
        if (s['board']!=board or s.get('units')!='m_rad'
                or not 0<=s['reprojection_rms_px']<=.8 or s['stationary_span_s']<.4
                or not 0<=s['joint_camera_max_delta_s']<=.03
                or not 0<=s['max_stationary_range_deg']<=.15):
            raise ValueError('invalid synchronized stationary board observation')
        stamps.append(s['camera_stamp_s']);F=model.fk(s['joints_rad'])
        if not np.allclose(F,transform(s['base_from_flange']),atol=1e-7,rtol=0):
            raise ValueError('captured flange/FK mismatch')
        camera=transform(s['camera_optical_from_board'])
        if np.min((xyz@camera[:3,:3].T+camera[:3,3])[:,2])<=.1:
            raise ValueError('board points must be in front of the camera')
        world.append(F@hand@camera);poses.append(F)
    if not np.isfinite(stamps).all() or len(set(stamps))!=len(stamps):raise ValueError('distinct finite exposures required')
    first=world[0];points=xyz@first[:3,:3].T+first[:3,3]
    errors=[float(np.linalg.norm(xyz@t[:3,:3].T+t[:3,3]-points,axis=1).max()) for t in world[1:]]
    angles=[float(np.degrees(Rotation.from_matrix(first[:3,:3].T@t[:3,:3]).magnitude())) for t in world[1:]]
    relative=np.array([Rotation.from_matrix(poses[0][:3,:3].T@t[:3,:3]).as_rotvec() for t in poses[1:]])
    reasons=[]
    if max(errors)>.003:reasons.append('stationary board corner variation exceeds 3mm')
    if max(angles)>1:reasons.append('stationary board orientation variation exceeds 1degree')
    singular=np.linalg.svd(relative,compute_uv=False)
    if len(singular)<2 or singular[1]<.15:reasons.append('insufficient multi-axis rotation for cross-pose validation')
    return dict(status='SENSOR_CHAIN_CONSISTENCY_PASS' if not reasons else 'SENSOR_CHAIN_VALIDATION_FAILED',
        reasons=reasons,max_corner_error_m=max(errors),max_rotation_error_deg=max(angles),
        translation_span_m=np.ptp(np.array([t[:3,3] for t in poses]),axis=0).tolist(),
        sample_count=len(samples),calibration_refitted=False,absolute_point_accuracy_verified=False,
        support_plane_used_for_validation=False,hardware_execution_permitted=False)


def evaluate(profile,evidence_path,root):
    root=Path(root).resolve();path=Path(evidence_path).resolve();path.relative_to(root)
    d=json.loads(path.read_text())
    if d.get('kind')!='PIPER_L_SENSOR_CHAIN_EVIDENCE' or d.get('sensor_signature')!=sensor_signature(profile):
        raise ValueError('sensor calibration does not match validation evidence')
    # Fit provenance and validation bindings are different sets. Validation
    # files are deliberately added to profile.source_sha256 for integrity;
    # that does not turn them into parameter-fitting observations.
    source=(root/profile['sensor_source_profile']).resolve();source.relative_to(root)
    if sha(source)!=profile['sensor_source_sha256']:raise ValueError('original sensor calibration changed')
    fitted=read_profile(source,root)
    if sensor_signature(fitted)!=sensor_signature(profile):raise ValueError('sensor parameters changed after fit')
    for name,digest in d['source_sha256'].items():
        f=(root/name).resolve();f.relative_to(root)
        if sha(f)!=digest:raise ValueError('sensor validation source changed: '+name)
    model=PiperLModel(flange_from_tcp=np.eye(4));required=[model.urdf,Path(__file__).resolve()]
    samples=[]
    for name in d['samples']:
        f=(root/name).resolve();f.relative_to(root);meta=f.parent/'camera_metadata.json'
        if name in fitted['source_sha256']:
            raise ValueError('sensor calibration fit captures cannot be reused as independent validation')
        required.extend((f,meta));m=json.loads(meta.read_text())
        if (m['serial']!=profile['camera_serial'] or any(abs(m['intrinsics'][k]-profile['color_intrinsics'][k])>.01
                for k in ('fx','fy','cx','cy','width','height'))):raise ValueError('validation camera/intrinsics changed')
        samples.append(json.loads(f.read_text()))
    if len(set(d['samples']))!=len(samples):raise ValueError('duplicate validation source')
    for f in required:
        if d['source_sha256'].get(str(f.relative_to(root)))!=sha(f):raise ValueError('unbound sensor validation source')
    result=audit_captures(profile,samples,model)
    result.update(evidence=str(path.relative_to(root)),source_sha256=d['source_sha256'])
    return result


def qualification(profile,root):
    require_live_profile(profile)
    if profile.get('rgbd_point_chain_validation'):
        reference=profile['rgbd_point_chain_validation'];path=(Path(root)/reference['file']).resolve()
        path.relative_to(Path(root).resolve())
        if sha(path)!=reference['sha256']:raise ValueError('RGB-D sensor evidence manifest changed')
        source=(Path(root)/profile['sensor_source_profile']).resolve();source.relative_to(Path(root).resolve())
        if sha(source)!=profile['sensor_source_sha256'] or sensor_signature(read_profile(source,root))!=sensor_signature(profile):
            raise ValueError('frozen sensor source changed')
        if profile.get('normal_estimator')!='factory_depth_orientation_calibrated_offset':
            raise ValueError('runtime orientation estimator differs from validation')
        from .rgbd_sensor_validation import evaluate as evaluate_rgbd
        return evaluate_rgbd(profile,path,root)
    reference=profile.get('sensor_chain_validation')
    if not reference:return dict(status='SENSOR_CHAIN_UNVERIFIED',reasons=['independent cross-pose sensor validation missing'])
    path=(Path(root)/reference['file']).resolve()
    if sha(path)!=reference['sha256']:raise ValueError('sensor validation evidence manifest changed')
    return evaluate(profile,path,root)


def require_qualified(profile,root):
    result=qualification(profile,root)
    if result['status'] not in ('SENSOR_CHAIN_CONSISTENCY_PASS','RGBD_POINT_CHAIN_CONSISTENCY_PASS'):
        raise ValueError('SENSOR_GEOMETRY_UNVERIFIED: '+'; '.join(result['reasons']))
    return result


def require_report_qualified(report,root):
    """Called before hardware use, never as a substitute for fresh path checks."""
    root=Path(root);reference=report.get('height_calibration_profile')
    if not reference:raise ValueError('normal grasp requires sensor calibration evidence')
    path=(root/reference['file']).resolve();path.relative_to(root.resolve())
    if sha(path)!=reference['sha256']:raise ValueError('scene sensor calibration changed')
    return require_qualified(read_profile(path,root),root)
