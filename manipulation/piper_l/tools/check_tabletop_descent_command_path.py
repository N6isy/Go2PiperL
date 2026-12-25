#!/usr/bin/env python3
"""ROS/MoveIt-only validity check for one previously DESIGNED 10 mm descent.

This file has no CAN, SDK, controller, motion-command, gripper-command or
hardware-execution entry point. Run only in isolated offline MoveIt domain 51.
A passing report is NOT a permission to move a real robot.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.geometry import rotation_from_up
from piper_l_task.model import PiperLModel

MAX_JOINT_STEP_RAD = math.radians(1.0)
SAMPLE_STEP_RAD = math.radians(0.25)
MAX_TCP_LATERAL_M = 0.0015
MAX_TCP_ROTATION_RAD = math.radians(1.0)
MAX_DESIGN_DEPTH_M = 0.010
MIN_TCP_ONLY_CLEARANCE_M = 0.075


def load_verified_candidate(path):
    data = json.loads(path.read_text(encoding='utf-8'))
    expected = {
        'kind': 'TABLETOP_DESCENT_OFFLINE_CANDIDATE',
        'operation': 'FIRST_10MM_NO_CONTACT_DESCENT_DESIGN_ONLY',
        'units': 'm_rad',
        'gripper_operation': False,
        'hardware_execution': False,
        'collision_checked': False,
    }
    if any(data.get(k) != v for k, v in expected.items()):
        raise ValueError('not the original no-contact, offline-only descent candidate')
    if data.get('authorization') != 'NONE; NOT ACCEPTED BY EXISTING HARDWARE RUNNER':
        raise ValueError('unexpected authorization; stop')
    try:
        obs = Path(data['source_observation']).resolve(strict=True)
        obs.relative_to((ROOT / 'output').resolve(strict=True))
    except (KeyError, ValueError, OSError) as exc:
        raise ValueError('observation must be inside the original project output directory') from exc
    sample_path = obs / 'sample.json'
    report_path = obs / 'analysis' / 'report.json'
    mandatory = [
        sample_path,
        report_path,
        ROOT / 'config/tcp_nominal_stock.json',
        ROOT / 'config/hand_eye_20261024.json',
        ROOT / 'vendor/camera_mount_registered/registration.json',
        ROOT / 'vendor/camera_mount_registered/mount_collision_hull.stl',
    ]
    hashes = data.get('source_sha256')
    if not isinstance(hashes, dict):
        raise ValueError('missing immutable source hash mapping')
    for item in mandatory:
        rel = str(item.relative_to(ROOT))
        if hashes.get(rel) != hashlib.sha256(item.read_bytes()).hexdigest():
            raise ValueError('changed or missing source file: ' + rel)
    for name, digest in hashes.items():
        path = (ROOT / name).resolve(strict=True)
        try:
            path.relative_to(ROOT.resolve(strict=True))
        except ValueError as exc:
            raise ValueError('source hash path escapes project root') from exc
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('source hash mismatch: ' + name)
    sample = json.loads(sample_path.read_text(encoding='utf-8'))
    report = json.loads(report_path.read_text(encoding='utf-8'))
    tcp = json.loads((ROOT / 'config/tcp_nominal_stock.json').read_text(encoding='utf-8'))
    if (sample.get('kind') != 'STATIONARY_TABLETOP_RGBD'
        or report.get('target_class') != 'yellow_cube'
        or report.get('status') != 'GEOMETRY_PROPOSAL_ONLY'):
        raise ValueError('unexpected RGB-D/CAN observation or vision report')
    if report['table']['support_ratio'] < .95 or report['table']['p95_residual_m'] > .006:
        raise ValueError('unreliable table plane')
    if not math.isclose(sample['camera_stamp_s'], data['camera_stamp_s'], abs_tol=1e-5):
        raise ValueError('camera stamp changed')
    if abs(sample['gripper_width_m'] - data['gripper_width_m']) > .0001:
        raise ValueError('gripper width changed')
    return data, sample, report, tcp


def verify_kinematics(data, sample, report, tcp):
    model = PiperLModel(flange_from_tcp=tcp['flange_from_tcp'])
    q0 = np.array(model.validate(data['start_joints_rad']), dtype=float)
    sample_q = np.array(model.validate(sample['joints_rad']), dtype=float)
    if max(abs(q0-sample_q)) > math.radians(.02):
        raise ValueError('candidate start does not match immutable observation')
    commands = data.get('command_joints_rad')
    if not isinstance(commands, list) or not 1 <= len(commands) <= 60:
        raise ValueError('unbounded or empty command path')
    commands = [np.array(model.validate(q), dtype=float) for q in commands]
    if max(abs(commands[-1] - np.array(model.validate(data['goal_joints_rad'])))) > 1e-8:
        raise ValueError('goal differs from last actual command')

    top = np.asarray(report['object_geometry']['surface_center_m'], dtype=float)
    n = np.asarray(report['table']['normal'], dtype=float)
    if (top.shape != (3,) or n.shape != (3,) or not np.isfinite(top).all()
        or not np.isfinite(n).all() or not .9 <= np.linalg.norm(n) <= 1.1):
        raise ValueError('invalid tabletop geometry')
    n = n / np.linalg.norm(n)
    if n[2] < .9:
        raise ValueError('table normal is not upward')
    if (np.linalg.norm(top - np.asarray(data['cube_top_base_m'])) > 1e-7
        or np.linalg.norm(n - np.asarray(data['table_normal_base'])) > 1e-5):
        raise ValueError('candidate and observed cube/table geometry differ')

    start_pose = model.fk(q0)
    clearance0 = float(np.dot(start_pose[:3, 3] - top, n))
    if not .085 <= clearance0 <= .150:
        raise ValueError('candidate start outside reviewed first-descent corridor')
    if float(np.dot(start_pose[:3, 2], -n)) < math.cos(math.radians(10)):
        raise ValueError('approach axis not downward')
    lateral_to_cube = top-start_pose[:3, 3]
    lateral_to_cube -= np.dot(lateral_to_cube,n)*n
    if np.linalg.norm(lateral_to_cube) > .004:
        raise ValueError('start not aligned to 4mm threshold')

    # Check every *actual commanded* segment and every sub-sample between
    # commanded points. IK or endpoint-only validation is not sufficient.
    dense = [q0]
    previous = q0
    for cmd in commands:
        if np.max(abs(cmd-previous)) > MAX_JOINT_STEP_RAD + 1e-8:
            raise ValueError('commanded joint step exceeds one degree')
        count = max(1, math.ceil(float(max(abs(cmd-previous))) / SAMPLE_STEP_RAD))
        dense.extend(previous + (cmd-previous)*(i/count) for i in range(1, count+1))
        previous = cmd

    prior_depth = -0.0008
    max_lateral, max_rotation, lowest = 0., 0., clearance0
    for q in dense:
        pose = model.fk(q)
        delta = pose[:3, 3] - start_pose[:3, 3]
        depth = -float(np.dot(delta, n))
        lateral = float(np.linalg.norm(delta + depth*n))
        rotation = float(Rotation.from_matrix(start_pose[:3, :3].T @ pose[:3, :3]).magnitude())
        clearance = float(np.dot(pose[:3, 3]-top, n))
        if depth < -.0008 or depth > MAX_DESIGN_DEPTH_M + .0008:
            raise ValueError('interpolated trajectory leaves 10mm descent corridor')
        if depth + .0008 < prior_depth:
            raise ValueError('interpolated trajectory reverses descent')
        if lateral > MAX_TCP_LATERAL_M or rotation > MAX_TCP_ROTATION_RAD:
            raise ValueError('interpolated trajectory drifts laterally or rotates')
        if clearance < MIN_TCP_ONLY_CLEARANCE_M:
            raise ValueError('TCP-only clearance below 75mm')
        prior_depth = depth
        max_lateral = max(max_lateral, lateral)
        max_rotation = max(max_rotation, rotation)
        lowest = min(lowest, clearance)
    final_depth = -float(np.dot((model.fk(commands[-1])[:3,3] - start_pose[:3,3]),n))
    if abs(final_depth - MAX_DESIGN_DEPTH_M) > .0008:
        raise ValueError('final descent is not 10mm')
    if abs(float(data['actual_descent_m'])-final_depth) > .00005:
        raise ValueError('candidate depth summary differs from recomputed path')
    return dense, n, top, dict(min_tcp_only_clearance_m=lowest,
        max_lateral_drift_m=max_lateral,
        max_orientation_change_deg=math.degrees(max_rotation),
        actual_descent_m=final_depth)


def check_moveit(dense, normal, cube_top, report, gripper_width, camera_path):
    if os.environ.get('ROS_DOMAIN_ID') != '51' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('offline MoveIt must be isolated on local ROS domain 51')
    camera = json.loads(camera_path.read_text(encoding='utf-8'))
    if not camera.get('boxes') or not camera.get('meshes'):
        raise ValueError('camera profile must include camera housing AND registered mount')
    for entry in camera['meshes']:
        if not Path(entry['mesh_file']).is_file():
            raise ValueError('registered camera mount mesh not available')

    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import GetStateValidity, ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive

    rclpy.init()
    node = rclpy.create_node('piper_l_descent_10mm_offline_collision_check')
    check = node.create_client(GetStateValidity, '/piper_l/check_state_validity')
    apply = node.create_client(ApplyPlanningScene, '/piper_l/apply_planning_scene')

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not future.done() or future.result() is None:
            raise TimeoutError('offline MoveIt request timed out')
        return future.result()

    try:
        if not check.wait_for_service(timeout_sec=8.) or not apply.wait_for_service(timeout_sec=3.):
            raise RuntimeError('offline MoveIt collision services unavailable')
        offset = float(report['table']['offset_m'])
        height = float(np.dot(normal,cube_top) + offset)
        if not .040 <= height <= .070:
            raise ValueError('measured cube height inconsistent with 50mm tabletop object')
        width = float(report['object_geometry']['width_m'])
        sides = report.get('geometry_quality', {}).get('top_sides_m', [])
        if len(sides) != 4 or any(not math.isfinite(v) or not .040 <= v <= .060 for v in sides):
            raise ValueError('four validated cube top sides required')
        width = max(width, *sides)
        if not .045 <= width <= .060:
            raise ValueError('unexpected cube width')

        qrot = Rotation.from_matrix(rotation_from_up(normal)).as_quat()
        def pose_at(point):
            p = Pose()
            p.position.x, p.position.y, p.position.z = map(float, point)
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, qrot)
            return p
        def obj(name, shape, dims, center):
            body=CollisionObject(id=name, operation=CollisionObject.ADD)
            body.header.frame_id='base_link'
            body.primitives=[SolidPrimitive(type=shape, dimensions=list(map(float,dims)))]
            body.primitive_poses=[pose_at(center)]
            return body

        # Existing hover check placed the slab TOP 5mm BELOW fitted table.
        # Here it is 5mm ABOVE, a conservative no-contact uncertainty pad.
        table_top_pad_m = .005
        table_center = -(offset + .25 - table_top_pad_m) * normal
        table = obj('descent_conservative_table', SolidPrimitive.BOX,
                    [2.,2.,.5],table_center)

        # A cylinder of radius 18mm does NOT surround a 50x50mm square.
        # Use the square circumradius + 6mm outward pad, and surround the
        # whole cube (observed height) plus upper/lower safety margin.
        radial_pad_m, cube_top_pad_m, cube_bottom_pad_m = .006, .010, .005
        cube_radius_m = width / math.sqrt(2.0) + radial_pad_m
        cube_h_m = height + cube_top_pad_m + cube_bottom_pad_m
        cube_center = cube_top + (cube_top_pad_m - cube_h_m/2.) * normal
        cube = obj('descent_conservative_cube', SolidPrimitive.CYLINDER,
                   [cube_h_m,cube_radius_m],cube_center)
        scene=ApplyPlanningScene.Request()
        scene.scene.is_diff=True
        scene.scene.world.collision_objects=[table,cube]
        if not wait(apply.call_async(scene)).success:
            raise RuntimeError('offline tabletop/cube scene not applied')

        count=0
        for q in dense:
            req=GetStateValidity.Request()
            req.robot_state.joint_state.name=[f'joint{i}' for i in range(1,7)] + ['gripper']
            req.robot_state.joint_state.position=[float(v) for v in q] + [float(gripper_width)]
            res=wait(check.call_async(req))
            count+=1
            if not res.valid:
                contacts=[(c.contact_body_1,c.contact_body_2) for c in res.contacts]
                raise RuntimeError(f'offline collision at state {count} '
                    f'q_deg={np.degrees(q).round(4).tolist()} contacts={contacts}')
        return dict(checked_states=count,table_top_pad_m=table_top_pad_m,
                    cube_radius_m=cube_radius_m,cube_height_with_pad_m=cube_h_m,
                    cube_height_observed_m=height, cube_width_model_m=width,
                    model_scope='official arm/gripper + padded D435i + registered camera mount + conservative tabletop + full cube envelope; cable unmodelled')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--candidate', type=Path, required=True)
    p.add_argument('--camera-profile', type=Path, required=True)
    args=p.parse_args()
    candidate_path=args.candidate.resolve(strict=True)
    camera_path=args.camera_profile.resolve(strict=True)
    data,sample,report,tcp=load_verified_candidate(candidate_path)
    dense,n,top,kin=verify_kinematics(data,sample,report,tcp)
    result=check_moveit(dense,n,top,report,float(data['gripper_width_m']),camera_path)
    print(json.dumps(dict(valid=True,purpose='TABLETOP_FIRST_DESCENT_10MM_OFFLINE_ONLY',
        candidate_sha256=hashlib.sha256(candidate_path.read_bytes()).hexdigest(),
        camera_profile_sha256=hashlib.sha256(camera_path.read_bytes()).hexdigest(),
        source_camera_stamp_s=data['camera_stamp_s'],
        observation_age_at_check_s=time.time()-float(data['camera_stamp_s']),
        **kin, **result,
        collision_checked=True,hardware_execution=False,
        physical_tcp_accuracy_verified=False,
        authorization='NONE; collision validity is not hardware execution permission'),
        ensure_ascii=False),flush=True)


if __name__=='__main__':
    main()
