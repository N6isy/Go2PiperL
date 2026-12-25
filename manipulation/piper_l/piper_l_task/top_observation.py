"""D1 MOVE_TOP_OBSERVE geometry, independent of CAN and grasp execution.

A clipped detection is a *viewpoint hint*, never grasp geometry. The full
object must be measured again after the camera reaches the planned top view.
"""
import math
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import transform, unit

OBSERVATION_JOINT_MARGIN_DEG=2.


def observation_joint_margin(model,joints):
    """Observation is discretionary: leave room for tracking and stop budgets."""
    q=model.validate(joints)
    margin=np.minimum(q-model.lower,model.upper-q)
    if np.min(margin)<math.radians(OBSERVATION_JOINT_MARGIN_DEG)-1e-8:
        axis=int(np.argmin(margin))
        raise ValueError(f'observation J{axis+1} target/path too close to joint boundary: {math.degrees(margin[axis]):.3f}deg')
    return float(math.degrees(np.min(margin)))


def refine_camera_endpoint(model,goal,expected_camera,flange_from_camera):
    """Compile a loose TCP planning endpoint to the strict camera endpoint.

    Returns a LOCAL kinematic correction only, never collision clearance.
    Caller must append/densify it, recheck clearance and collision-check the
    complete executable path. No threshold widening or distant IK branch.
    """
    from scipy.optimize import least_squares
    q=model.validate(goal);expected=transform(expected_camera);hand=transform(flange_from_camera)
    tcp_from_camera=np.linalg.inv(model.flange_from_tcp)@hand
    def camera(joints):return model.fk(joints)@tcp_from_camera
    def errors(actual):
        return (float(np.linalg.norm(actual[:3,3]-expected[:3,3])),
                float(Rotation.from_matrix(expected[:3,:3].T@actual[:3,:3]).magnitude()))
    before=errors(camera(q));corrected=q
    if before[0]>.003 or before[1]>math.radians(1.5):
        bound=math.radians(2.)  # existing compiler local correction budget
        def residual(joints):
            actual=camera(joints)
            return np.r_[actual[:3,3]-expected[:3,3],
                .2*Rotation.from_matrix(expected[:3,:3].T@actual[:3,:3]).as_rotvec()]
        fit=least_squares(residual,q,bounds=(np.maximum(model.lower,q-bound),np.minimum(model.upper,q+bound)),max_nfev=180)
        corrected=model.validate(fit.x)
    after=errors(camera(corrected))
    if after[0]>.003 or after[1]>math.radians(1.5):
        raise ValueError(f'camera endpoint cannot meet unchanged3mm/1.5deg geometry: {after}')
    return corrected,dict(applied=bool(np.max(np.abs(corrected-q))>1e-12),
        before_position_error_m=before[0],before_rotation_error_rad=before[1],
        after_position_error_m=after[0],after_rotation_error_rad=after[1],
        maximum_joint_correction_deg=float(np.degrees(np.max(np.abs(corrected-q)))),
        requires_complete_path_collision_check=True,hardware_execution=False)


def coarse_hint(sample, report, metadata=None, *, cube_size_m=.05):
    from .object_profiles import profiles,CLASSES
    target=report.get('target_class','yellow_cube')
    if target not in CLASSES:raise ValueError('unsupported coarse class')
    physical=profiles()[target];height=physical['height_m']
    if target!='yellow_cube':cube_size_m=max(height,2*physical.get('radius_m',0),physical.get('length_m',0))
    if target=='yellow_cube' and not .025 <= cube_size_m <= .08:
        raise ValueError('known cube size required')
    if (sample.get('kind') != 'STATIONARY_TABLETOP_RGBD'
            or sample.get('max_stationary_range_deg', math.inf) > .15):
        raise ValueError('stationary synchronized observation required')
    detections = [d for d in report.get('detections', [])
                  if d.get('class_name') == target
                  and d.get('accepted') is True and d.get('status') == 'depth_verified'
                  and d.get('confidence', 0) >= .6]
    if report.get('selected_target_instance_id') is not None:
        detections=[d for d in detections if d.get('instance_id')==report['selected_target_instance_id']]
    if len(detections) != 1:
        raise ValueError('one depth-verified coarse cube hint required')
    plane = report['table']; n = unit(plane['normal']); offset = float(plane['offset_m'])
    from .cube_grasp import GO2_NORMAL_TRIAL, GO2_NORMAL_TRIAL_CLASSES, GO2_NORMAL_TRIAL_DEG, trial_enabled
    min_nz = (math.cos(math.radians(GO2_NORMAL_TRIAL_DEG))
              if (trial_enabled() and target in GO2_NORMAL_TRIAL_CLASSES
                  and report.get('support_normal_trial') == GO2_NORMAL_TRIAL
                  and report.get('support_plane_policy') == 'LIVE_RGBD'
                  and not report.get('diagnostic_only'))
              else .99)
    if (n[2] < min_nz or not math.isfinite(offset)
            or plane.get('support_ratio', 0) < .4
            or plane.get('p95_residual_m', math.inf) > .006):
        raise ValueError('supported horizontal table required')
    t = transform(report['base_from_camera_optical'])
    pc = np.asarray(detections[0]['position_camera_m'], dtype=float)
    if pc.shape != (3,) or not np.isfinite(pc).all() or not .18 <= pc[2] <= 1.2:
        raise ValueError('finite coarse RGB-D position required')
    from .perception import intersect_rays_with_plane, undistorted_rays
    if metadata is not None:
        k=metadata['intrinsics']
        pixel=report.get('coarse_mask_center_pixel',detections[0].get('center_pixel'))
        if pixel is None:raise ValueError('measured mask centre pixel required')
        intrinsic=[k['fx'],0,k['cx'],0,k['fy'],k['cy'],0,0,1]
        ray=undistorted_rays([pixel],intrinsic,metadata['original_distortion_coefficients'])[0]
    else:
        # Recorded legacy reports contain a depth-derived centre ray.
        ray=pc/pc[2]
    # D1 COARSE: intersect the mask-centre ray with the cube MID-plane,
    # then convert its object centre to a top centre for PiPER's TCP contract.
    # Moving a raw depth point along gravity is not the same operation when
    # the coarse view is oblique and the visible depth lies on a side face.
    projection_height={'yellow_cube':height/2,'zucchini':.010,'bowl':0.}[target]
    middle=intersect_rays_with_plane(t[:3,3],[(t[:3,:3]@ray)],n,offset-projection_height)[0]
    p=middle+(height-projection_height)*n
    if not np.isfinite(p).all():raise ValueError('nonfinite coarse hint')
    return dict(kind='PIPER_L_COARSE_VIEW_HINT', status='VIEWPOINT_HINT_ONLY',
                target_class=target, actual_start_joints_rad=sample['joints_rad'],
                gripper_width_m=sample['gripper_width_m'], table=plane,
                object_geometry=dict(surface_center_m=p.tolist()),
                observation_target_base_m=middle.tolist(),d1_projection_height_m=projection_height,
                uncertainty_radius_m=cube_size_m, cube_size_m=height,
                localization_method='D1 mask-centre ray / cube mid-plane; top-centre frame conversion',
                camera_stamp_s=sample['camera_stamp_s'],
                support_normal_trial=report.get('support_normal_trial'),
                diagnostic_only=bool(report.get('diagnostic_only')),
                hardware_execution_permitted=False, grasp_geometry_valid=False)


def camera_candidates(hint, flange_from_camera, flange_from_tcp):
    """Same camera-Z-down / distance / image-roll search as D1's implementation."""
    if hint.get('kind') != 'PIPER_L_COARSE_VIEW_HINT' or hint.get('grasp_geometry_valid') is not False:
        raise ValueError('viewpoint-only hint required')
    top = np.asarray(hint['object_geometry']['surface_center_m'], dtype=float)
    n = unit(hint['table']['normal']); z = -n
    if 'd1_projection_height_m' in hint:
        top=top-(float(hint['cube_size_m'])-float(hint['d1_projection_height_m']))*n
    reference = np.array([1., 0, 0]); reference -= reference.dot(z) * z
    if np.linalg.norm(reference) < 1e-6:
        reference = np.array([0., 1, 0]); reference -= reference.dot(z) * z
    reference = unit(reference)
    camera_from_flange = np.linalg.inv(transform(flange_from_camera))
    tool = transform(flange_from_tcp)
    for distance in (.35, .40, .45, .50, .55, .60):
        for roll in (0, 90, -90, 180, 45, -45, 135, -135):
            image_up = Rotation.from_rotvec(math.radians(roll) * z).apply(reference)
            y = -image_up
            camera = np.eye(4)
            camera[:3, :3] = np.column_stack((unit(np.cross(y, z)), y, z))
            camera[:3, 3] = top + distance * n
            tcp = camera @ camera_from_flange @ tool
            if float((tcp[:3, 3] - top) @ n) < .10:
                continue
            yield dict(distance_m=distance, image_roll_deg=roll,
                       base_from_camera=camera.tolist(), target_matrix=tcp.tolist())


def verify_top_arrival(manifest_path, sample, root):
    """A planning result alone is never a measured arrival acknowledgement."""
    root=Path(root).resolve();path=Path(manifest_path).resolve();path.relative_to(root)
    m=json.loads(path.read_text())
    if (m.get('operation')!='D1_MOVE_TOP_OBSERVE' or m.get('must_reobserve_before_grasp') is not True
            or m.get('gripper_operation') is not False or m.get('grasp_geometry_valid') is not False):
        raise ValueError('checked camera top-view manifest required')
    for name,digest in m['source_hashes'].items():
        f=(root/name).resolve();f.relative_to(root)
        if hashlib.sha256(f.read_bytes()).hexdigest()!=digest:raise ValueError('changed top-view source')
    checked=Path(m['command_path_collision_check']).resolve();checked.relative_to(root)
    c=json.loads(checked.read_text())
    if (c.get('valid') is not True or c.get('purpose')!='TABLETOP_HOVER_COMMANDS'
            or c.get('manifest_sha256')!=hashlib.sha256(path.read_bytes()).hexdigest()):
        raise ValueError('top-view path collision proof missing or changed')
    if sample['camera_stamp_s']<=m['camera_stamp_s']:
        raise ValueError('new observation after the camera move required')
    q=np.asarray(sample['joints_rad'],dtype=float);goal=np.asarray(m['goal_joints_rad'],dtype=float)
    if q.shape!=(6,) or not np.isfinite(q).all() or np.max(np.abs(q-goal))>math.radians(1.0):
        raise ValueError('actual arm has not arrived at the checked top view')
    if abs(sample['gripper_width_m']-m['gripper_width_m'])>.002:
        raise ValueError('jaw opening changed since top-view collision check')
    return m


def verify_live_top_view(sample, metadata, hand_eye):
    """Resume a stationary top view without replaying a historical transition.

    This proves only camera direction from current joints/calibration. The
    caller still needs NEW full-object geometry and a checked path from these
    same actual joints before any next movement.
    """
    from .tabletop import camera_transform
    camera=camera_transform(sample,metadata,hand_eye)
    if float(camera[:3,2]@np.array([0.,0.,-1.])) < math.cos(math.radians(5)):
        raise ValueError('current wrist camera is not a measured top-down view')
    return camera
