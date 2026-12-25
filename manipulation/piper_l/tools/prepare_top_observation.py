#!/usr/bin/env python3
"""Compile only MOVE_TOP_OBSERVE into the existing checked stream format."""
import argparse,hashlib,json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.hover_commands import sampled_path
from piper_l_task.model import PiperLModel
from piper_l_task.top_observation import refine_camera_endpoint,observation_joint_margin,OBSERVATION_JOINT_MARGIN_DEG

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args();report=json.loads(a.plan.read_text())
    if report['status']!='TOP_OBSERVATION_PLAN_ONLY_READY':raise ValueError('completed top-view plan required')
    hint_path=Path(report['source_proposal']);hint=json.loads(hint_path.read_text())
    from piper_l_task.observation_envelope import coarse_obstacle
    obstacle=coarse_obstacle(hint)
    chosen=next(x for x in report['attempts'] if x['success']);result=chosen['result']
    if (result['execution_sent'] is not False or result['full_state_collision_points']<1
            or not chosen['request']['require_camera_mount']):raise ValueError('full model plan evidence required')
    stage=result['plans'][0]
    if stage['phase']!='top_observe' or stage['joint_names']!=[f'joint{i}' for i in range(1,7)]:
        raise ValueError('camera observation only')
    start=hint['actual_start_joints_rad'];path=sampled_path(start,stage['positions_rad'])
    if not 1<=len(path)<=250:raise ValueError('observation command budget exceeded')
    tcp_path=ROOT/'config/tcp_nominal_stock.json';hand_path=ROOT/'config/hand_eye_20261024.json'
    tool=json.loads(tcp_path.read_text())['flange_from_tcp'];hand=json.loads(hand_path.read_text())
    model=PiperLModel(flange_from_tcp=tool);flange=PiperLModel(flange_from_tcp=np.eye(4))
    expected=np.array(chosen['candidate']['base_from_camera'])
    expected_tcp=expected@np.linalg.inv(np.array(hand['flange_from_camera_optical']))@np.array(tool)
    if not np.allclose(expected_tcp,chosen['candidate']['target_matrix'],rtol=0,atol=1e-9):
        raise ValueError('camera/TCP target transform chain inconsistent')
    corrected,refinement=refine_camera_endpoint(model,path[-1],expected,hand['flange_from_camera_optical'])
    if refinement['applied']:
        path+=sampled_path(path[-1],[corrected])
    for point in [start]+path:observation_joint_margin(model,point)
    if not 1<=len(path)<=250:raise ValueError('refined observation command budget exceeded')
    top=np.array(hint['object_geometry']['surface_center_m']);n=np.array(hint['table']['normal'])
    clear=min(float((model.fk(q)[:3,3]-top)@n) for q in [start]+path)
    if clear<.10:raise ValueError('observation must remain100mm above the coarse cube top')
    actual=flange.fk(path[-1])@np.array(hand['flange_from_camera_optical'])
    if (np.linalg.norm(actual[:3,3]-expected[:3,3])>.003
            or Rotation.from_matrix(expected[:3,:3].T@actual[:3,:3]).magnitude()>math.radians(1.5)):
        raise ValueError('planned camera endpoint differs from top-view geometry')
    obs=Path(hint['source_observation'])
    sources=[hint_path,a.plan.resolve(),a.plan.resolve().with_suffix('.camera.json'),
        obs/'sample.json',obs/'metadata.json',obs/'rgbd.npz',obs/'analysis/report.json',
        tcp_path,hand_path,model.urdf,ROOT/'piper_l_task/top_observation.py',
        ROOT/'piper_l_task/table_support.py',ROOT/'piper_l_task/ros_plan_only.py',
        ROOT/'tools/check_tabletop_observe.py',
        ROOT/'piper_l_task/observation_envelope.py',ROOT/'config/d1_object_profiles.json',
        ROOT/'piper_l_task/hover_commands.py',Path(__file__).resolve(),
        ROOT/'vendor/camera_mount_registered/registration.json',ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl']
    manifest=dict(kind='TABLETOP_NO_CONTACT_HOVER',operation='D1_MOVE_TOP_OBSERVE',units='m_rad',
        execution_mode='timed_stream',source_plan=str(a.plan.resolve()),
        source_plan_sha256=hashlib.sha256(a.plan.read_bytes()).hexdigest(),
        source_hashes={str(f.resolve().relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources},
        command_path_collision_check=str(a.output.resolve().with_suffix('.collision.json')),
        camera_stamp_s=hint['camera_stamp_s'],start_joints_rad=start,goal_joints_rad=list(path[-1]),
        command_joints_rad=path,gripper_width_m=hint['gripper_width_m'],
        minimum_tcp_above_cube_m=clear,cube_top_base_m=top.tolist(),table=hint['table'],
        cube_envelope_height_m=obstacle['height_m'],
        cube_envelope_radius_m=obstacle['radius_m'],
        end_tcp_base_m=model.fk(path[-1])[:3,3].tolist(),
        expected_base_from_camera=expected.tolist(),
        endpoint_refinement=refinement,
        joint_interior_margin_deg=OBSERVATION_JOINT_MARGIN_DEG,
        must_reobserve_before_grasp=True,grasp_geometry_valid=False,
        speed_percent=a.speed_percent,gripper_operation=False,hardware_execution=False)
    manifest['diagnostic_only']=bool(hint.get('diagnostic_only'))
    with a.output.open('x') as f:json.dump(manifest,f,indent=2)
    print(json.dumps(dict(commands=len(path),minimum_clearance_m=clear,
        goal_joints_deg=np.degrees(path[-1]).tolist(),camera_down_cosine=float(actual[:3,2]@(-n)))),flush=True)

if __name__=='__main__':main()
