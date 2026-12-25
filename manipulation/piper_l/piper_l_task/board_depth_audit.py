"""Independent metric RGB-board/depth comparison. No calibration installation."""
import cv2
import numpy as np
from .chessboard_geometry import geometry,object_points


def require_unoccluded(corners, occluders, padding_px=15.):
    """Conservative projected-finger rejection, in addition to image borders."""
    points = np.asarray(corners, dtype=float).reshape(-1, 2)
    if not np.isfinite(points).all():
        raise ValueError('finite projected corners required')
    for polygon in occluders:
        hull = np.asarray(polygon, dtype=np.float32).reshape(-1, 1, 2)
        for point in points:
            if cv2.pointPolygonTest(hull, tuple(map(float, point)), True) >= -padding_px:
                raise ValueError('predicted chessboard corner occluded by stock finger; no motion')


def compare_plane(depth_m, mask, intrinsics, camera_from_board):
    depth = np.asarray(depth_m)
    if depth.shape != np.asarray(mask).shape:
        raise ValueError('mask/depth mismatch')
    v, u = np.nonzero(mask)
    k = intrinsics
    rays = np.column_stack(((u-k['cx'])/k['fx'], (v-k['cy'])/k['fy'], np.ones(len(u))))
    pose = np.asarray(camera_from_board, dtype=float)
    if pose.shape != (4, 4) or not np.isfinite(pose).all():
        raise ValueError('finite board pose required')
    n = pose[:3, 2]; d = -float(n @ pose[:3, 3])
    denom = rays @ n
    predicted = np.divide(-d, denom, out=np.full(len(u), np.nan), where=np.abs(denom) > .1)
    actual = depth[v, u]
    valid = np.isfinite(actual) & (actual >= .18) & (actual <= 1.) & (predicted >= .18) & (predicted <= 1.)
    if len(valid) < 100 or valid.mean() < .8:
        raise ValueError('insufficient reliable board depth')
    dz = actual[valid] - predicted[valid]
    return dict(depth_valid_fraction=float(valid.mean()), samples=int(valid.sum()),
        depth_z_median_m=float(np.median(actual[valid])),
        pnp_z_median_m=float(np.median(predicted[valid])),
        z_difference_median_m=float(np.median(dz)),
        z_difference_p05_p95_m=np.percentile(dz, [5, 95]).tolist(),
        normal_residual_median_m=float(np.median((rays[valid]*actual[valid, None])@n+d)),
        pnp_plane_normal_camera=n.tolist(), pnp_plane_offset_m=d)


def audit(color, raw_depth, metadata, *, square_m=.006, board=None):
    if board is None and (not np.isfinite(square_m) or not .005 <= square_m <= .007):
        raise ValueError('explicit measured GP100 square size required')
    board=geometry(dict(inner_columns=11,inner_rows=8,square_m=square_m) if board is None else board)
    square_m=board['square_m'];pattern=(board['inner_columns'],board['inner_rows'])
    if any(metadata['distortion_coefficients']):
        raise ValueError('nonzero distortion needs a matching rectification model')
    k = metadata['intrinsics']
    if raw_depth.shape != color.shape[:2] or raw_depth.shape != (k['height'], k['width']):
        raise ValueError('aligned RGB-D and intrinsics required')
    ok, corners = cv2.findChessboardCornersSB(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY),
                                            pattern, cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        raise ValueError(f'whole {pattern[0]}x{pattern[1]} inner-corner chessboard not detected')
    obj = object_points(board)
    K = np.array([[k['fx'], 0, k['cx']], [0, k['fy'], k['cy']], [0, 0, 1.]])
    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, corners, K, np.zeros(5), flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise ValueError('board pose unavailable')
    solutions = []
    for rv, tv in zip(rvecs, tvecs):
        r = cv2.Rodrigues(rv)[0]
        if np.min((obj@r.T+tv[:, 0])[:, 2]) <= .1:
            continue
        projected = cv2.projectPoints(obj, rv, tv, K, np.zeros(5))[0]
        rms = float(np.sqrt(np.mean(np.sum((projected-corners)**2, axis=2))))
        pose = np.eye(4); pose[:3, :3] = r; pose[:3, 3] = tv[:, 0]
        solutions.append((rms, pose))
    solutions.sort(key=lambda x: x[0])
    if not solutions or solutions[0][0] > .5:
        raise ValueError('RGB board reprojection error exceeds0.5px')
    mask = np.zeros(raw_depth.shape, np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(np.int32(np.round(corners))), 255)
    mask = cv2.erode(mask, np.ones((7, 7), np.uint8))
    rows = [compare_plane(raw_depth.astype(float)*metadata['depth_scale_m'], mask, k, p)
            for _, p in solutions]
    if len(solutions) > 1 and solutions[1][0]-solutions[0][0] < .05:
        if abs(rows[0]['pnp_z_median_m']-rows[1]['pnp_z_median_m']) > .002:
            raise ValueError('ambiguous planar pose changes metric distance >2mm')
    result = rows[0]
    result.update(reprojection_rms_px=solutions[0][0], square_m=square_m,board=board,
                  camera_from_board=solutions[0][1].tolist(), stamp=metadata['frame_stamp_s'],
                  hardware_execution_permitted=False, calibration_modified=False)
    overlay = color.copy()
    cv2.drawChessboardCorners(overlay, pattern, corners, True)
    return result, overlay
