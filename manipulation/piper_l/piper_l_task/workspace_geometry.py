"""Frozen calibration validation across measured poses; no fitting or actuator I/O.

The old ruler-checked view is still usable in its original domain. Extending
it requires independent fixed-board observations, not a larger local radius.
Coverage is the convex hull of measured TCP XY and measured height interval;
camera identity, calibrated depth and absolute downward tilt remain separate
requirements in height_calibration. A table plane alone cannot verify XY.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation
from scipy.optimize import linprog

from .geometry import transform
from .height_calibration import read_profile
from .model import PiperLModel


class GeometryValidationRequired(ValueError):
    def __init__(self, detail):
        self.detail = detail
        super().__init__('GEOMETRY_VALIDATION_REQUIRED: '+detail['reason'])


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def audit(profile, samples, model, *, source_ids, physical_reference=None):
    """Check a frozen extrinsic on one unmoved board sequence, never refit it.

    Each item has role=anchor/validation and a synchronized board sample.
    All non-anchor observations are independent validation of this already
    frozen profile. Returns and duplicates do not increase spatial coverage.
    """
    if len(samples) < 4 or len(source_ids) != len(samples) or len(set(source_ids)) != len(samples):
        raise ValueError('one anchor and at least three distinct validation captures required')
    if samples[0]['role'] != 'anchor' or any(x['role'] != 'validation' for x in samples[1:]):
        raise ValueError('one explicit anchor followed by validation captures required')
    hand = transform(profile['flange_from_camera_optical'])
    world = []; tcp = []; tcp_poses = []; stamps = []; board = samples[0]['sample']['board']
    columns, rows, square = (board[k] for k in ('inner_columns', 'inner_rows', 'square_m'))
    if (type(columns) is not int or type(rows) is not int or min(columns, rows) < 3
            or not np.isfinite(square) or not .002 <= square <= .10):
        raise ValueError('metric checkerboard geometry required')
    xyz = np.c_[np.mgrid[0:columns, 0:rows].T.reshape(-1, 2)*square, np.zeros(columns*rows)]
    for item in samples:
        s = item['sample']
        if (s['board'] != board or not 0 <= s['reprojection_rms_px'] <= .8
                or not 0 <= s['joint_camera_max_delta_s'] <= .03
                or not 0 <= s['max_stationary_range_deg'] <= .15
                or s['stationary_span_s'] < .4
                or s.get('hardware_execution_permitted') is not False):
            raise ValueError('synchronized stationary metric-board capture failed quality checks')
        stamps.append(float(s['camera_stamp_s']))
        q = model.validate(s['joints_rad']); pose = model.fk(q)
        flange = pose @ np.linalg.inv(model.flange_from_tcp)
        if not np.allclose(flange, transform(s['base_from_flange']), atol=1e-7, rtol=0):
            raise ValueError('recorded flange differs from current robot model')
        predicted = flange @ hand @ transform(s['camera_optical_from_board'])
        world.append(predicted); tcp.append(pose[:3, 3]); tcp_poses.append(pose)
    if not np.isfinite(stamps).all() or len(set(stamps)) != len(stamps):
        raise ValueError('distinct finite camera exposures required')
    reference = world[0]; reference_points = xyz @ reference[:3, :3].T + reference[:3, 3]
    physical_points = None
    if physical_reference is not None:
        r = physical_reference
        if (r.get('kind') != 'INDEPENDENT_BASE_FROM_BOARD_MEASUREMENT'
                or r.get('frame') != 'piper_l_base' or r.get('units') != 'm_rad'
                or r.get('board') != board or r.get('derived_from_camera_or_fk') is not False
                or not 0 < r.get('max_point_uncertainty_m', 1.) <= .001):
            raise ValueError('independent metric base/board survey required; camera/FK is not ground truth')
        physical = transform(r['base_from_board'])
        physical_points = xyz @ physical[:3, :3].T + physical[:3, 3]
    metrics = []
    for name, prediction in zip(source_ids[1:], world[1:]):
        points = xyz @ prediction[:3, :3].T + prediction[:3, 3]
        metrics.append(dict(source=name,
            origin_error_m=float(np.linalg.norm(prediction[:3, 3]-reference[:3, 3])),
            max_corner_error_m=float(np.linalg.norm(points-reference_points, axis=1).max()),
            rotation_error_deg=float(np.degrees(Rotation.from_matrix(
                reference[:3, :3].T@prediction[:3, :3]).magnitude()))))
    tcp = np.asarray(tcp); failures = []
    absolute_error = None
    if physical_points is None:
        failures.append('no independent base-frame board measurement; numeric consistency alone cannot validate absolute TCP geometry')
    else:
        absolute_error = max(float(np.linalg.norm(
            xyz@t[:3, :3].T+t[:3, 3]-physical_points, axis=1).max()) for t in world)
        if absolute_error > .003: failures.append('independent base-frame corner error exceeds 3 mm')
        ref = profile['workcell_table_reference']
        height = physical_reference['board_surface_above_table_m']
        if not np.isfinite(height) or not 0 <= height <= .1:
            raise ValueError('measured board support height required')
        if np.max(np.abs(physical_points@np.asarray(ref['normal'])+ref['offset_m']-height)) > .003:
            failures.append('independent board survey disagrees with the measured support plane')
    if max(x['max_corner_error_m'] for x in metrics) > .003:
        failures.append('fixed board corners move more than 3 mm across robot poses')
    if max(x['rotation_error_deg'] for x in metrics) > 1.:
        failures.append('fixed board orientation changes more than 1 degree')
    try:
        hull = ConvexHull(tcp[:, :2]); polygon = tcp[hull.vertices, :2].tolist()
    except QhullError:
        polygon = []; failures.append('no two-dimensional measured XY coverage')
    return dict(kind='FROZEN_WORKSPACE_GEOMETRY_AUDIT', schema_version=1,
        status='VALIDATED_MEASURED_COVERAGE' if not failures else 'BLOCKED_CROSS_POSE_GEOMETRY',
        reasons=failures, metrics=metrics, tcp_xy_polygon_m=polygon,
        independent_absolute_corner_error_m=absolute_error,
        tcp_height_interval_m=[float(tcp[:, 2].min()), float(tcp[:, 2].max())],
        tcp_translation_span_m=np.ptp(tcp, axis=0).tolist(),
        coverage_reference_rotation=tcp_poses[0][:3,:3].tolist(),
        pose_features=[np.r_[t[:3,3],Rotation.from_matrix(tcp_poses[0][:3,:3].T@t[:3,:3]).as_rotvec()].tolist()
                       for t in tcp_poses],
        table_plane_alone_verifies_xy=False, calibration_refitted=False,
        physical_full_pose_verified=False, hardware_execution_permitted=False)


def covered_pose(result, pose):
    """Coupled translation/rotation interpolation, never an XYZ bounding box.

    Two equally positioned captures with different wrist orientations do not
    license every combination of position and orientation in the task.
    """
    t=transform(pose);reference=np.asarray(result['coverage_reference_rotation'])
    rows=np.asarray(result['pose_features'],float)
    feature=np.r_[t[:3,3],Rotation.from_matrix(reference.T@t[:3,:3]).as_rotvec()]
    if rows.ndim!=2 or rows.shape[1]!=6 or not np.isfinite(rows).all():
        raise ValueError('finite measured pose coverage required')
    a=np.vstack((rows.T,np.ones(len(rows))));b=np.r_[feature,1.]
    solution=linprog(np.zeros(len(rows)),A_eq=a,b_eq=b,bounds=(0,None),method='highs')
    return bool(solution.success and np.max(np.abs(a@solution.x-b))<=1e-9)


def evaluate_file(path, root):
    """Recompute evidence, including source hashes and sensor/model identity."""
    root = Path(root).resolve(); path = Path(path).resolve(); path.relative_to(root)
    manifest = json.loads(path.read_text())
    if manifest.get('kind') != 'FROZEN_WORKSPACE_GEOMETRY_EVIDENCE':
        raise ValueError('explicit frozen geometry evidence required')
    for name, expected in manifest['source_sha256'].items():
        f = (root/name).resolve(); f.relative_to(root)
        if digest(f) != expected: raise ValueError('workspace evidence source changed: '+name)
    profile_path = (root/manifest['base_profile']).resolve(); profile_path.relative_to(root)
    if manifest['source_sha256'].get(str(profile_path.relative_to(root))) != digest(profile_path):
        raise ValueError('base calibration not bound to evidence')
    profile = read_profile(profile_path, root)
    # The independently measured reference remains the metric table anchor.
    if not profile.get('workcell_table_reference'):
        raise ValueError('independently measured table reference required')
    tcp_path = root/'config/tcp_nominal_stock.json'
    model = PiperLModel(flange_from_tcp=json.loads(tcp_path.read_text())['flange_from_tcp'])
    required = [tcp_path, model.urdf, Path(__file__).resolve()]
    entries = []; ids = []
    for entry in manifest['samples']:
        f = (root/entry['file']).resolve(); f.relative_to(root)
        if entry['role']=='validation' and str(f.relative_to(root)) in profile['source_sha256']:
            raise ValueError('validation capture was used by the base calibration; independent data required')
        metadata_path = f.parent/'camera_metadata.json'
        required += [f, metadata_path]
        s = json.loads(f.read_text()); metadata = json.loads(metadata_path.read_text())
        if (metadata['serial'] != profile['camera_serial']
                or any(abs(metadata['intrinsics'][k]-profile['color_intrinsics'][k]) > .01
                       for k in ('fx', 'fy', 'cx', 'cy', 'width', 'height'))):
            raise ValueError('validation camera/intrinsics changed')
        entries.append(dict(role=entry['role'], sample=s)); ids.append(entry['file'])
    for f in required:
        if manifest['source_sha256'].get(str(f.relative_to(root))) != digest(f):
            raise ValueError('unbound workspace evidence: '+str(f))
    physical = None
    if manifest.get('physical_reference'):
        f = (root/manifest['physical_reference']).resolve(); f.relative_to(root)
        if manifest['source_sha256'].get(str(f.relative_to(root))) != digest(f):
            raise ValueError('unbound physical survey')
        physical = json.loads(f.read_text())
        for name, expected in physical['source_sha256'].items():
            source = (root/name).resolve(); source.relative_to(root)
            if digest(source) != expected or manifest['source_sha256'].get(name)!=expected:
                raise ValueError('independent measurement source changed or unbound')
        if not physical['source_sha256']: raise ValueError('independent physical measurement source document required')
    result = audit(profile, entries, model, source_ids=ids, physical_reference=physical)
    result.update(base_profile=manifest['base_profile'], evidence=str(path.relative_to(root)),
                  source_sha256=manifest['source_sha256'])
    return result, profile


def check_table(profile, pose, root):
    """Resolve calibration validity independently from target/task coordinates."""
    from .workcell_table import check
    ref = profile['workcell_table_reference']
    evidence = profile.get('workspace_geometry_evidence')
    if evidence:
        path = (Path(root)/evidence['file']).resolve()
        if digest(path) != evidence['sha256']: raise ValueError('workspace evidence manifest changed')
        result, original = evaluate_file(path, root)
        # Bind the exact depth, hand-eye and table used by this scene.
        for key in ('flange_from_camera_optical', 'depth_multiplier', 'valid_raw_depth_m',
                    'maximum_tool_tilt_deg', 'workcell_table_reference'):
            if profile[key] != original[key]: raise ValueError('workspace evidence calibration mismatch')
        if result['status'] != 'VALIDATED_MEASURED_COVERAGE':
            raise GeometryValidationRequired(dict(reason='; '.join(result['reasons']), audit=result))
        t = transform(pose); hull = ConvexHull(np.asarray(result['tcp_xy_polygon_m']))
        if (np.any(hull.equations[:, :2]@t[:2, 3]+hull.equations[:, 2] > 1e-9)
                or not covered_pose(result,t)):
            raise GeometryValidationRequired(dict(reason='current pose outside measured cross-pose coverage; no extrapolation', audit=result))
        # Validate immutable anchor integrity without using it as a task region.
        check(ref, ref['reference_tcp_pose'], root)
        return np.asarray(ref['normal'], float), float(ref['offset_m'])
    try:
        return check(ref, pose, root)
    except ValueError as exc:
        if str(exc) != 'outside calibrated local workcell; do not descend': raise
        raise GeometryValidationRequired(dict(
            reason='cross-pose calibration unverified; legacy ruler-checked view exceeded (not target out of reach)',
            legacy_horizontal_limit_m=ref['maximum_horizontal_shift_m'],
            legacy_orientation_limit_deg=ref['maximum_orientation_change_deg'],
            required_evidence='frozen extrinsic fixed-board corner consistency and measured pose coverage')) from exc
