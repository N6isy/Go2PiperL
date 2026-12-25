#!/usr/bin/env python3
"""Compile only the planned no-contact pregrasp into bounded bench waypoints."""
import argparse,hashlib,json,math
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.model import PiperLModel
from piper_l_task.lifecycle import bounded
from piper_l_task.hover_commands import canonical_path,collinear_segments,sampled_path,stationary_endpoint_seed


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--continuous-segments',action='store_true')
    p.add_argument('--timed-stream',action='store_true')
    p.add_argument('--fine-calibration-profile',type=Path,
        help='bind sensor qualification independently of target coordinates; required before hardware approach')
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args(argv)
    if a.timed_stream and a.continuous_segments:p.error('stream interpolation and PTP consolidation are different backends')
    if a.output.exists():raise FileExistsError(a.output)
    report=json.loads(a.plan.read_text());geometry_path=Path(report['source_proposal'])
    geometry=json.loads(geometry_path.read_text());metadata=json.loads((geometry_path.parents[1]/'metadata.json').read_text())
    chosen=next(x for x in report['attempts'] if x['success'])
    result=chosen['result']
    if (report['status']!='PLAN_ONLY_READY' or result['execution_sent'] is not False
        or not chosen['request'].get('require_camera_mount') or result.get('full_state_collision_points',0)<1):
        raise ValueError('complete arm/camera/mount/table plan-only evidence required')
    stage=result['plans'][0]
    if stage['phase']!='pregrasp' or stage['joint_names']!=[f'joint{i}' for i in range(1,7)]:
        raise ValueError('first planned phase must be canonical six-axis pregrasp')
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    model=PiperLModel(flange_from_tcp=tcp)
    path_builder=sampled_path if a.timed_stream else canonical_path
    start=bounded(geometry['actual_start_joints_rad']);waypoints=path_builder(start,stage['positions_rad'])
    expected=np.array(chosen['request']['waypoints'][0]['target_matrix'])
    # Keep canonical small-angle axes fixed. Correct only large-angle axes
    # within2degrees to recover the Cartesian hover point after conversion.
    # The entire resulting path still requires its new collision report.
    original_seed=np.array(waypoints[-1])
    seed=np.array(stationary_endpoint_seed(original_seed)) if a.timed_stream else original_seed.copy()
    endpoint_seed_changed=not np.array_equal(seed,original_seed)
    free=np.flatnonzero(np.abs(seed)>math.radians(1)+1e-7)
    seed_fk = model.fk(seed)

    position_error = np.linalg.norm(
        seed_fk[:3, 3] - expected[:3, 3]
    )

    orientation_error = Rotation.from_matrix(
        expected[:3, :3].T @ seed_fk[:3, :3]
    ).magnitude()

    if (
        position_error > .001
        or orientation_error > math.radians(1.5)
    ):
        def residual(x):
            q=seed.copy();q[free]=x
            actual=model.fk(q)
            return np.r_[actual[:3,3]-expected[:3,3],
                .05*Rotation.from_matrix(expected[:3,:3].T@actual[:3,:3]).as_rotvec(),.0001*(x-seed[free])]
        lower=np.maximum(model.lower[free],seed[free]-math.radians(2))
        upper=np.minimum(model.upper[free],seed[free]+math.radians(2))
        fitted=least_squares(residual,seed[free],bounds=(lower,upper),max_nfev=120)
        corrected=seed.copy();corrected[free]=fitted.x
        waypoints=path_builder(start,list(stage['positions_rad'])+[corrected.tolist()])
    elif endpoint_seed_changed:
        waypoints=path_builder(start,list(stage['positions_rad'])+[seed.tolist()])
    if not 1<=len(waypoints)<=250:raise ValueError('bounded hover command budget exceeded')
    target=np.asarray(geometry['object_geometry']['surface_center_m'])
    normal=np.asarray(geometry['table']['normal'])
    clearances=[float((model.fk(q)[:3,3]-target)@normal) for q in [start]+waypoints]
    if min(clearances)<.055:raise ValueError('hover path must keep fingertip TCP at least55mm above cube top')
    actual=model.fk(waypoints[-1])
    if a.fine_calibration_profile:
        from piper_l_task.height_calibration import read_profile
        from piper_l_task.sensor_geometry import require_live_profile,qualification
        fine_profile=read_profile(a.fine_calibration_profile,ROOT)
        # Calibration qualification is independent of the target's base XYZ.
        # Fresh local support and depth are measured after arrival, not inferred
        # from a historical TCP anchor or from the prospective endpoint alone.
        require_live_profile(fine_profile)
        fine_validation=qualification(fine_profile,ROOT)
        if geometry.get('target_class')=='yellow_cube':
            from piper_l_task.fine_observation_depth import verify
            fine_depth=verify(geometry,actual,tcp,fine_profile)
    if np.linalg.norm(actual[:3,3]-expected[:3,3])>.002:raise ValueError('planned hover endpoint/FK mismatch')
    if Rotation.from_matrix(expected[:3,:3].T@actual[:3,:3]).magnitude()>math.radians(1.5):
        raise ValueError('planned hover orientation/FK mismatch')
    source_hashes={str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest() for path in
        [ROOT/'config/hand_eye_20261024.json',ROOT/'config/tcp_nominal_stock.json',ROOT/'vendor/camera_mount_registered/registration.json',
         ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl',a.plan.resolve().with_suffix('.camera.json'),
         ROOT/'piper_l_task/hover_commands.py',Path(__file__).resolve()]}
    for relative in ('piper_l_task/table_support.py','piper_l_task/ros_plan_only.py','tools/check_tabletop_observe.py',
                     'piper_l_task/support_region.py','tools/analyze_tabletop.py'):
        source_hashes[relative]=hashlib.sha256((ROOT/relative).read_bytes()).hexdigest()
    from piper_l_task.height_calibration import hand_eye_for_report
    _,calibration_sources=hand_eye_for_report(geometry,ROOT)
    source_hashes.update({str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest() for path in calibration_sources})
    if a.fine_calibration_profile:
        files=[a.fine_calibration_profile.resolve(),ROOT/'piper_l_task/sensor_geometry.py']
        if geometry.get('target_class')=='yellow_cube':files.append(ROOT/'piper_l_task/fine_observation_depth.py')
        files += [ROOT/name for name in fine_profile['source_sha256']]
        source_hashes.update({str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    dense_commands=waypoints
    if a.continuous_segments:waypoints=collinear_segments(start,waypoints)
    output=dict(kind='TABLETOP_NO_CONTACT_HOVER',units='m_rad',source_plan=str(a.plan.resolve()),
        execution_mode='timed_stream' if a.timed_stream else 'continuous_segments' if a.continuous_segments else 'incremental_1deg',
        uncompressed_command_joints_rad=dense_commands,
        source_plan_sha256=hashlib.sha256(a.plan.read_bytes()).hexdigest(),source_hashes=source_hashes,
        command_path_modified_from_moveit=True,command_path_collision_check=str(a.output.resolve().with_suffix('.collision.json')),
        canonical_small_targets=('planner precision preserved;1degree geometry sampling,20Hz execution'
            if a.timed_stream else 'nonzero magnitudes below1degree use signed1degree; new full collision check required'),
        stationary_endpoint_zero_seed=bool(a.timed_stream and endpoint_seed_changed),
        camera_stamp_s=metadata['color_stamp_s'],start_joints_rad=list(start),goal_joints_rad=list(waypoints[-1]),
        command_joints_rad=waypoints,gripper_width_m=geometry['gripper_width_m'],
        minimum_tcp_above_cube_m=min(clearances),cube_top_base_m=target.tolist(),table=geometry['table'],
        end_tcp_base_m=actual[:3,3].tolist(),speed_percent=a.speed_percent,gripper_operation=False,
        physical_tcp_accuracy_verified=False,hardware_execution=False)
    if a.fine_calibration_profile:
        output['normal_task_sensor_profile']=dict(file=str(a.fine_calibration_profile.resolve().relative_to(ROOT)),
            sha256=hashlib.sha256(a.fine_calibration_profile.read_bytes()).hexdigest())
        output['sensor_validation_status']=fine_validation['status']
        if geometry.get('target_class')=='yellow_cube':output['fine_observation_depth']=fine_depth
    output['diagnostic_only']=bool(geometry.get('diagnostic_only'))
    from piper_l_task.object_grasp import body_from_report
    output['target_body']=body_from_report(geometry)
    a.output.write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(commands=len(waypoints),minimum_tcp_above_cube_m=min(clearances),
        goal_joints_deg=np.degrees(waypoints[-1]).tolist(),hardware_execution=False)),flush=True)


if __name__=='__main__':main()
