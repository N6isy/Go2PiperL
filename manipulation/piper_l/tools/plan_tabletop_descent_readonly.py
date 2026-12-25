#!/usr/bin/env python3
"""OFFLINE ONLY: propose a single, 10 mm, no-contact PiPER-L descent.

Reads previously captured RGB-D / CAN observations. Writes a DESIGN candidate
which is NOT a collision certificate and MUST NOT be passed to a hardware runner.
No CAN/SDK transport is opened; no gripper or arm commands are issued.
"""
import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.hover_commands import canonical_path
from piper_l_task.height_calibration import hand_eye_for_report

DROP_M = 0.010
MAX_STEP_RAD = math.radians(1.0)
MAX_ORIENTATION_RAD = math.radians(1.0)
MIN_CLEARANCE_M = 0.075  # TCP geometry only, NOT full-body collision clearance


def plan(model, joints, cube_top, table_normal):
    q = np.asarray(model.validate(joints), dtype=float)
    top = np.asarray(cube_top, dtype=float)
    normal = np.asarray(table_normal, dtype=float)
    if not (np.all(np.isfinite(q)) and q.shape == (6,) and
            np.all(np.isfinite(top)) and top.shape == (3,) and
            np.all(np.isfinite(normal)) and normal.shape == (3,)):
        raise ValueError('invalid finite joints/cube/normal')
    norm = float(np.linalg.norm(normal))
    if not math.isfinite(norm) or norm < 0.9 or norm > 1.1:
        raise ValueError('table normal must be a valid near-unit vector')
    normal /= norm
    if normal[2] < 0.9:
        raise ValueError('table normal does not point upward in the expected base frame')
    start = model.fk(q)
    displacement_to_cube = top - start[:3, 3]
    lateral0 = float(np.linalg.norm(displacement_to_cube - (displacement_to_cube @ normal) * normal))
    if lateral0 > 0.004:
        raise ValueError(f'observation is not within 4mm lateral alignment threshold: {lateral0:.4f}m')
    clearance0 = float((start[:3, 3] - top) @ normal)
    if not 0.085 <= clearance0 <= 0.150:
        raise ValueError(f'current TCP clearance not suitable for first 10mm descent: {clearance0:.4f}m')
    if float(np.dot(start[:3, 2], -normal)) < math.cos(math.radians(10)):
        raise ValueError('TCP approach axis is not approximately down toward table')

    # Freeze any near-zero axis instead of provoking known controller quantization.
    free = np.flatnonzero(np.abs(q) > math.radians(1.1))
    if len(free) < 5:
        raise ValueError('unexpected wrist posture: fewer than five free joints')
    lower = np.maximum(np.asarray(model.lower)[free], q[free] - math.radians(8))
    upper = np.minimum(np.asarray(model.upper)[free], q[free] + math.radians(8))
    if np.any(lower >= upper):
        raise ValueError('IK bounds collapsed')

    commands = []
    previous = q.copy()
    for fraction in np.linspace(0, 1, 6)[1:]:
        desired = start.copy()
        desired[:3, 3] -= (DROP_M * fraction) * normal
        anchor = previous.copy()

        def residual(x):
            candidate = anchor.copy()
            candidate[free] = x
            actual = model.fk(candidate)
            rot = Rotation.from_matrix(desired[:3, :3].T @ actual[:3, :3]).as_rotvec()
            return np.r_[actual[:3, 3] - desired[:3, 3], 0.08 * rot]

        fit = least_squares(residual, anchor[free], bounds=(lower, upper), max_nfev=180)
        if not fit.success:
            raise ValueError(f'IK failed at fraction={fraction:.2f}: {fit.message}')
        target = anchor.copy()
        target[free] = fit.x
        actual = model.fk(target)
        if np.linalg.norm(actual[:3, 3] - desired[:3, 3]) > 0.0008:
            raise ValueError('IK waypoint exceeds 0.8mm position residual')
        if Rotation.from_matrix(start[:3, :3].T @ actual[:3, :3]).magnitude() > MAX_ORIENTATION_RAD:
            raise ValueError('IK waypoint changes tool orientation >1 degree')
        commands.extend(canonical_path(previous, [target]))
        if len(commands) > 100:
            raise ValueError('descent command count unexpectedly large')
        previous = np.asarray(commands[-1], dtype=float)

    # Validate the actual canonical joint commands, not just continuous IK targets.
    prior = q
    max_lateral = 0.0
    max_rotation = 0.0
    previous_depth = -0.0008
    min_clearance = clearance0
    for i, joint in enumerate([q] + [np.asarray(v, dtype=float) for v in commands]):
        model.validate(joint)
        if i and np.max(np.abs(joint - prior)) > MAX_STEP_RAD + 1e-8:
            raise ValueError('actual command exceeds 1 degree joint step')
        actual = model.fk(joint)
        delta = actual[:3, 3] - start[:3, 3]
        depth = -float(delta @ normal)
        lateral = float(np.linalg.norm(delta + depth * normal))
        rotation = float(Rotation.from_matrix(start[:3, :3].T @ actual[:3, :3]).magnitude())
        clearance = float((actual[:3, 3] - top) @ normal)
        if depth < -0.0008 or depth > DROP_M + 0.0008:
            raise ValueError('actual TCP path leaves bounded 10mm downward corridor')
        if depth + 0.0008 < previous_depth:
            raise ValueError('actual command path unexpectedly reverses descent')
        if lateral > 0.0015:
            raise ValueError('actual TCP horizontal drift exceeds 1.5mm')
        if rotation > MAX_ORIENTATION_RAD:
            raise ValueError('actual TCP orientation changes >1 degree')
        if clearance < MIN_CLEARANCE_M:
            raise ValueError('TCP-only clearance below 75mm; full collision STILL required')
        previous_depth = depth
        min_clearance = min(min_clearance, clearance)
        max_lateral = max(max_lateral, lateral)
        max_rotation = max(max_rotation, rotation)
        prior = joint

    end = model.fk(previous)
    actual_descent = -float((end[:3, 3] - start[:3, 3]) @ normal)
    if abs(actual_descent - DROP_M) > 0.0008:
        raise ValueError('terminal TCP descent differs from requested 10mm by >0.8mm')
    return {
        'start_joints_rad': q.tolist(),
        'goal_joints_rad': previous.tolist(),
        'command_joints_rad': [list(map(float, v)) for v in commands],
        'requested_descent_m': DROP_M,
        'actual_descent_m': actual_descent,
        'start_tcp_base_m': start[:3, 3].tolist(),
        'end_tcp_base_m': end[:3, 3].tolist(),
        'start_clearance_tcp_only_m': clearance0,
        'min_clearance_tcp_only_m': min_clearance,
        'max_lateral_drift_m': max_lateral,
        'max_orientation_change_deg': math.degrees(max_rotation),
        'command_count': len(commands),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--observation', type=Path, required=True,
                        help='fine4/current observation directory')
    parser.add_argument('--output', type=Path, required=True,
                        help='NEW output directory, never overwritten')
    args = parser.parse_args()
    observation = args.observation.resolve()
    sample_path = observation / 'sample.json'
    report_path = observation / 'analysis/report.json'
    tcp_path = ROOT / 'config/tcp_nominal_stock.json'
    sample = json.loads(sample_path.read_text())
    report = json.loads(report_path.read_text())
    tcp = json.loads(tcp_path.read_text())
    if report.get('status') != 'GEOMETRY_PROPOSAL_ONLY' or report.get('target_class') != 'yellow_cube':
        raise ValueError('requires the previously reviewed yellow_cube observation')
    if sample.get('kind') != 'STATIONARY_TABLETOP_RGBD':
        raise ValueError('requires a stationary RGB-D/CAN capture')
    if sample.get('gripper_width_m', -1) < .09:
        raise ValueError('unexpected gripper opening; stop and inspect')
    table = report.get('table', {})
    if (table.get('support_ratio', 0) < 0.95 or
            table.get('p95_residual_m', float('inf')) > .006):
        raise ValueError('table plane fit quality is below the required design threshold')
    model = PiperLModel(flange_from_tcp=tcp['flange_from_tcp'])
    result = plan(model, sample['joints_rad'], report['object_geometry']['surface_center_m'],
                  report['table']['normal'])
    source_files = [sample_path, report_path, tcp_path,
                    ROOT / 'config/hand_eye_20261024.json',
                    ROOT / 'vendor/camera_mount_registered/registration.json',
                    ROOT / 'vendor/camera_mount_registered/mount_collision_hull.stl']
    # A near-field correction is part of the observation's geometry. Bind its
    # evidence too, so changing the profile invalidates the descent manifest.
    _,calibration_sources=hand_eye_for_report(report,ROOT)
    source_files=list(dict.fromkeys(source_files+calibration_sources))
    age = time.time() - float(sample['camera_stamp_s'])
    payload = {
        'kind': 'TABLETOP_DESCENT_OFFLINE_CANDIDATE',
        'operation': 'FIRST_10MM_NO_CONTACT_DESCENT_DESIGN_ONLY',
        'units': 'm_rad',
        'source_observation': str(observation),
        'camera_stamp_s': sample['camera_stamp_s'],
        'observation_age_at_planning_s': age,
        'source_sha256': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in source_files},
        'gripper_width_m': sample['gripper_width_m'],
        'table_normal_base': report['table']['normal'],
        'cube_top_base_m': report['object_geometry']['surface_center_m'],
        **result,
        'collision_checked': False,
        'physical_tcp_accuracy_verified': False,
        'gripper_operation': False,
        'hardware_execution': False,
        'authorization': 'NONE; NOT ACCEPTED BY EXISTING HARDWARE RUNNER',
    }
    args.output.mkdir(parents=True, exist_ok=False)
    target = args.output / 'descent_candidate.json'
    with target.open('x', encoding='utf-8') as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)
        f.write('\n')
    print(json.dumps({
        'status': 'OFFLINE_DESIGN_ONLY_UNCHECKED_COLLISION',
        'output': str(target),
        'observation_age_s': round(age, 2),
        **{k: result[k] for k in ('command_count', 'actual_descent_m',
               'start_clearance_tcp_only_m', 'min_clearance_tcp_only_m',
               'max_lateral_drift_m', 'max_orientation_change_deg')},
        'hardware_control_sent': False,
    }, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
