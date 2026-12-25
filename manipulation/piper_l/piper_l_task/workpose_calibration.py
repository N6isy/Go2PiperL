"""Read-only wrist calibration paths around a measured tabletop hover.

Uses the existing no-contact executor, never enable/reset or a grasp executor.
Angles below are relative acquisition excitation, not stored grasp targets.
"""
import math
import numpy as np
from .model import PiperLModel
from .chessboard_geometry import geometry,object_points


POSES = (
    (4, 6, 'fit'), (4, 10, 'fit'),
    (5, 2, 'fit'), (5, 4, 'fit'), (5, 6, 'fit'),
    (6, 10, 'fit'), (6, 18, 'fit'), (6, 26, 'fit'),
    (4, 8, 'held_out'), (5, 5, 'held_out'), (6, 14, 'held_out'),
)


def validate_anchor(joints):
    q = PiperLModel(flange_from_tcp=np.eye(4)).validate(joints)
    # Only the reviewed, already-enabled desktop hover region; not recovery.
    bounds = ((83, 95), (110, 122), (-108, -95), (-3, 5), (74, 81), (.2, 8))
    if any(not lo <= math.degrees(v) <= hi for v, (lo, hi) in zip(q, bounds)):
        raise ValueError('outside reviewed tabletop calibration anchor')
    return q


def single_axis_path(start, axis, target_rad):
    q = PiperLModel(flange_from_tcp=np.eye(4)).validate(start)
    if axis not in (4, 5, 6) or not math.isfinite(target_rad):
        raise ValueError('wrist axis and finite target required')
    goal = q.copy(); goal[axis-1] = target_rad
    PiperLModel(flange_from_tcp=np.eye(4)).validate(goal)
    if abs(target_rad-q[axis-1]) > math.radians(26.3):
        raise ValueError('bounded calibration rotation exceeded')
    count = max(1, math.ceil(np.max(np.abs(goal-q))/math.radians(.5)))
    return goal.tolist(), np.linspace(q, goal, count+1)[1:].tolist()


def excitation_path(anchor):
    q = validate_anchor(anchor)
    goals = []
    for axis, degree, _ in POSES:
        goal, _ = single_axis_path(q, axis, q[axis-1]+math.radians(degree))
        goals.extend((goal, q.tolist()))
    return goals


def anchor_consistency(reference, current, metadata, hand_eye):
    """Compare returned images at the actual poses, not at assumed equal q.

    The same2px gate applies to the unexplained image displacement. Only a
    <=0.15degree measured pose difference may be accounted for; it cannot make
    a changed board, arbitrary pose or bad3D board measurement acceptable.
    """
    from scipy.spatial.transform import Rotation
    q0=np.asarray(reference['joints_rad']);q1=np.asarray(current['joints_rad'])
    if q0.shape!=(6,) or q1.shape!=(6,) or np.max(np.abs(q1-q0))>math.radians(.15):
        raise ValueError('returned joint anchor differs')
    H=np.asarray(hand_eye);A=np.asarray(reference['camera_optical_from_board']);B=np.asarray(current['camera_optical_from_board'])
    if (np.linalg.norm(A[:3,3]-B[:3,3])>.003
        or np.degrees(Rotation.from_matrix(A[:3,:3].T@B[:3,:3]).magnitude())>1):
        raise ValueError('fixed board3D anchor consistency lost')
    model=PiperLModel(flange_from_tcp=np.eye(4))
    C0=model.fk(q0)@H;C1=model.fk(q1)@H
    board=geometry(reference.get('board'))
    if geometry(current.get('board'))!=board:raise ValueError('returned chessboard geometry changed')
    points=object_points(board);obj=np.c_[points,np.ones(len(points))]
    k=metadata['intrinsics']
    def pixels(transform):
        xyz=(transform@obj.T).T
        if xyz[:,2].min()<.1:raise ValueError('invalid returned board projection')
        return np.c_[k['fx']*xyz[:,0]/xyz[:,2]+k['cx'],k['fy']*xyz[:,1]/xyz[:,2]+k['cy']]
    expected_shift=pixels(np.linalg.inv(C1)@C0@A)-pixels(A)
    c0=np.asarray(reference['image_corners']);c1=np.asarray(current['image_corners'])
    if c0.shape!=(len(points),2) or c1.shape!=(len(points),2) or not np.isfinite([c0,c1]).all():
        raise ValueError('finite complete board corner arrays required')
    raw=c1-c0
    residual=float(np.linalg.norm(raw-expected_shift,axis=1).max())
    if residual>2:raise ValueError('pose-corrected fixed board error exceeds2px')
    return dict(raw_corner_max_delta_px=float(np.linalg.norm(raw,axis=1).max()),
                pose_corrected_corner_max_delta_px=residual,limit_px=2.)


def predict_visibility(anchor_sample, metadata, hand_eye, path, gripper_width_m):
    import cv2
    from .board_depth_audit import require_unoccluded
    from .tool_geometry import stock_gripper_geometry
    from .tip_clearance import stl_vertices
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    model = PiperLModel(flange_from_tcp=np.eye(4))
    camera = np.asarray(hand_eye, float)
    world_board = (np.asarray(anchor_sample['base_from_flange']) @ camera
                   @ np.asarray(anchor_sample['camera_optical_from_board']))
    k = metadata['intrinsics']
    points=object_points(anchor_sample.get('board'));obj=np.c_[points,np.ones(len(points))]
    occluders = []
    for i, frame in enumerate(stock_gripper_geometry(gripper_width_m)['flange_from_fingers'], 1):
        v = stl_vertices(root/f'vendor/assets/agx_gripper/meshes/gripper_link{i}.stl')
        pose = np.linalg.inv(camera) @ frame
        c = v @ pose[:3, :3].T + pose[:3, 3]
        if c[:, 2].min() <= .02:
            raise ValueError('invalid projected finger geometry')
        uv = np.c_[k['fx']*c[:, 0]/c[:, 2]+k['cx'], k['fy']*c[:, 1]/c[:, 2]+k['cy']]
        occluders.append(cv2.convexHull(uv.astype(np.float32)))
    margin = math.inf
    for q in path:
        c = (np.linalg.inv(model.fk(q) @ camera) @ world_board @ obj.T).T
        if c[:, 2].min() < .18:
            raise ValueError('board would enter near-depth exclusion')
        uv = np.c_[k['fx']*c[:, 0]/c[:, 2]+k['cx'], k['fy']*c[:, 1]/c[:, 2]+k['cy']]
        this_margin = min(uv[:, 0].min(), uv[:, 1].min(), k['width']-uv[:, 0].max(), k['height']-uv[:, 1].max())
        if this_margin < 40:
            raise ValueError('board image margin below40px')
        require_unoccluded(uv, occluders, padding_px=40)
        margin = min(margin, this_margin)
    return float(margin)
