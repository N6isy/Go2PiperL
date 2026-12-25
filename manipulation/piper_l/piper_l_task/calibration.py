"""Offline calibration mathematics. Results are candidates, never auto-installed.

A_from_B maps B coordinates to A; lengths m, rotations right-handed radians.
Hand-eye convention follows OpenCV calibrateHandEye (eye in hand).
"""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import transform


def poses(values, minimum=6):
    result = [transform(t) for t in values]
    if len(result) < minimum:
        raise ValueError(f"at least {minimum} observations required")
    return result


def quality(residuals, limit_m):
    if not np.isfinite(limit_m) or not 0 < limit_m <= .02:
        raise ValueError("residual limit must be positive and <= 20 mm")
    errors = np.linalg.norm(residuals, axis=1)
    maximum = float(errors.max())
    return {"rms_m": float(np.sqrt(np.mean(errors**2))), "max_m": maximum,
            "residual_pass": maximum <= limit_m,
            "hardware_verified": False, "auto_applied": False}


def pivot_tcp(base_from_flange, limit_m=.003):
    """Keep a single TCP point stationary while changing flange orientations.

    Fits translation only; TCP axes cannot be recovered by a pivot experiment.
    The arbitrary identity rotation is deliberately NOT emitted as calibration.
    """
    ts = poses(base_from_flange)
    a = np.vstack([np.c_[t[:3, :3], -np.eye(3)] for t in ts])
    b = np.concatenate([-t[:3, 3] for t in ts])
    if np.linalg.matrix_rank(a) < 6 or np.linalg.cond(a) > 1e3:
        raise ValueError("degenerate pivot motion; rotate about multiple axes")
    solution = np.linalg.lstsq(a, b, rcond=None)[0]
    residual = (a @ solution-b).reshape(-1, 3)
    return {"kind": "tcp_translation_only", "flange_to_tcp_translation_m": solution[:3].tolist(),
            "base_pivot_m": solution[3:].tolist(), "tcp_rotation_still_required": True,
            **quality(residual, limit_m)}


def register_mount(arm_points_m, go2_points_m, limit_m=.003):
    """Fit Go2_from_arm from corresponding, non-collinear measured landmarks."""
    source, target = np.asarray(arm_points_m, float), np.asarray(go2_points_m, float)
    if (source.ndim != 2 or source.shape[1:] != (3,) or target.shape != source.shape
            or len(source) < 4 or not np.isfinite(source).all() or not np.isfinite(target).all()):
        raise ValueError("at least four paired finite 3D landmarks required")
    s, t = source-source.mean(0), target-target.mean(0)
    if min(np.linalg.svd(s, compute_uv=False)[1], np.linalg.svd(t, compute_uv=False)[1]) < .01:
        raise ValueError("landmarks collinear or insufficiently spread (10 mm)")
    u, _, vt = np.linalg.svd(s.T @ t)
    r = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = r, target.mean(0)-r @ source.mean(0)
    residual = (r @ source.T).T+out[:3, 3]-target
    return {"kind": "mount_registration", "go2_from_arm": transform(out).tolist(),
            **quality(residual, limit_m)}


def hand_eye(base_from_flange, camera_optical_from_board, limit_m=.003,
             limit_rotation_deg=1.):
    """Fixed board, stationary base, synchronized eye-in-hand observations.

    Fits flange_from_camera_optical. Held-out observations are required for
    acceptance; training residual alone is not evidence of real calibration.
    """
    import cv2
    if not hasattr(cv2, "calibrateHandEye"):
        raise ValueError("OpenCV 4 hand-eye API required; use the preparation environment")
    robot, board = poses(base_from_flange, 8), poses(camera_optical_from_board, 8)
    if len(robot) != len(board):
        raise ValueError("robot/camera observation count differs")
    if not np.isfinite(limit_rotation_deg) or not 0 < limit_rotation_deg <= 5:
        raise ValueError("invalid rotation residual threshold")
    relative = np.array([Rotation.from_matrix(robot[0][:3, :3].T @ t[:3, :3]).as_rotvec()
                         for t in robot[1:]])
    if np.linalg.svd(relative, compute_uv=False)[1] < .15:
        raise ValueError("hand-eye needs diverse rotations about multiple axes")
    r, t = cv2.calibrateHandEye([x[:3, :3] for x in robot], [x[:3, 3] for x in robot],
                                [x[:3, :3] for x in board], [x[:3, 3] for x in board],
                                method=cv2.CALIB_HAND_EYE_PARK)
    estimate = np.eye(4)
    estimate[:3, :3], estimate[:3, 3] = r, t.reshape(3)
    estimate = transform(estimate)
    fixed = [a @ estimate @ b for a, b in zip(robot, board)]
    center = np.mean([x[:3, 3] for x in fixed], axis=0)
    rotations = Rotation.from_matrix(np.array([x[:3, :3] for x in fixed]))
    angle = np.degrees((rotations.mean().inv()*rotations).magnitude())
    fitted_board = np.eye(4)
    fitted_board[:3, :3], fitted_board[:3, 3] = rotations.mean().as_matrix(), center
    report = quality(np.array([x[:3, 3]-center for x in fixed]), limit_m)
    report["residual_pass"] = report["residual_pass"] and bool(angle.max() <= limit_rotation_deg)
    return {"kind": "eye_in_hand", "flange_from_camera_optical": estimate.tolist(),
            "base_from_board_fit": fitted_board.tolist(),
            "max_rotation_deg": float(angle.max()), "held_out_validation_required": True, **report}


def validate_hand_eye(base_from_flange, camera_optical_from_board,
                      flange_from_camera_optical, base_from_board_fit, limit_m=.003):
    """Validate NEW observations against the saved fit, without refitting."""
    robot, board = poses(base_from_flange, 3), poses(camera_optical_from_board, 3)
    if len(robot) != len(board):
        raise ValueError("held-out observation counts differ")
    extrinsic, reference = transform(flange_from_camera_optical), transform(base_from_board_fit)
    predictions = [a @ extrinsic @ b for a, b in zip(robot, board)]
    errors = np.array([p[:3,3]-reference[:3,3] for p in predictions])
    angles = [float(np.degrees(Rotation.from_matrix(reference[:3,:3].T @ p[:3,:3]).magnitude()))
              for p in predictions]
    report = quality(errors, limit_m)
    report['residual_pass'] = report['residual_pass'] and max(angles) <= 1.
    return {"kind":"hand_eye_validation", "max_rotation_deg":max(angles),
            "independent_samples_must_be_confirmed_by_operator":True, **report}


def solve_request(request):
    if request.get("schema_version") != 1 or request.get("units") != "m_rad":
        raise ValueError("schema_version=1 and units=m_rad required")
    kind = request.get("kind")
    if kind == "pivot_tcp":
        return pivot_tcp(request["base_from_flange"])
    if kind == "mount":
        return register_mount(request["arm_points_m"], request["go2_points_m"])
    if kind == "hand_eye":
        return hand_eye(request["base_from_flange"], request["camera_optical_from_board"])
    if kind == "hand_eye_validation":
        return validate_hand_eye(request["base_from_flange"], request["camera_optical_from_board"],
                                 request["flange_from_camera_optical"], request["base_from_board_fit"])
    raise ValueError("unknown calibration kind")
