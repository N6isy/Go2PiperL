#!/usr/bin/env python3
"""Isolated MoveIt plan to forward zero; no driver or CAN."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.ros_plan_only import plan_request
from piper_l_task.return_ready import joint_goals,OPERATION,empty_obstacle
from piper_l_task.hover_commands import sampled_path
from piper_l_task.model import PiperLModel


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('scene','output'):p.add_argument('--'+n,type=Path,required=True)
    p.add_argument('--speed-percent',type=int,choices=(1,5),default=1)
    a=p.parse_args();d=json.loads(a.scene.read_text());goals=joint_goals(d['start_joints_rad'])
    table=dict(d['table']);table['offset_m']-=.01  # Same conservative table raise used on CARRY legs.
    obstacle=empty_obstacle(d['cube_top_base_m'],d['table']['normal'],d['cube_envelope_radius_m'],d['cube_envelope_height_m'])
    request=dict(frame='base_link',tcp_link='tcp_link',synthetic=False,start_joints_rad=d['start_joints_rad'],
        gripper_opening_m=d['gripper_width_m'],require_camera_housing=True,require_camera_mount=True,
        table_plane=table,no_contact_cube={k:obstacle[k] for k in ('top','normal','radius_m','height_m')},
        include_trajectories=True,return_to_start=False,
        waypoints=[dict(phase=name,joint_target=q) for name,q in zip(('compact_before_ready','ready'),goals)])
    result=plan_request(request);path=[];q=d['start_joints_rad']
    for phase in result['plans']:
        path+=sampled_path(q,phase['positions_rad']);q=path[-1]
    path+=sampled_path(q,[goals[-1]])
    model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    n=np.array(d['table']['normal']);top=np.array(d['cube_top_base_m'])
    clearance=min(float((model.fk(q)[:3,3]-top)@n) for q in [d['start_joints_rad']]+path)
    if not 1<=len(path)<=250 or clearance<.055:raise ValueError('return path exceeds command/clearance envelope')
    # The source plan itself is immutable; the manifest binds it and its camera copy.
    source=a.output.with_suffix('.source.json');cam=source.with_suffix('.camera.json')
    cam.write_bytes(Path(d['camera_profile']).read_bytes())
    source.write_text(json.dumps(dict(request=request,result=result,scene=d),indent=2)+'\n')
    hashes=dict(d['source_hashes'])
    for f in (a.scene.resolve(),cam.resolve(),ROOT/'piper_l_task/ros_plan_only.py',ROOT/'tools/check_tabletop_observe.py',Path(__file__).resolve()):
        hashes[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    manifest=dict(kind='TABLETOP_NO_CONTACT_HOVER',operation=OPERATION,units='m_rad',execution_mode='timed_stream',
        source_plan=str(source.resolve()),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),source_hashes=hashes,
        start_joints_rad=d['start_joints_rad'],goal_joints_rad=goals[-1],command_joints_rad=path,
        gripper_width_m=d['gripper_width_m'],camera_stamp_s=d['camera_stamp_s'],table=table,
        cube_top_base_m=d['cube_top_base_m'],cube_envelope_height_m=obstacle['height_m'],
        cube_envelope_radius_m=obstacle['radius_m'],minimum_tcp_above_cube_m=clearance,
        command_path_collision_check=str(a.output.resolve().with_suffix('.collision.json')),
        recorded_replay=d['recorded_replay'],hardware_execution=False,gripper_operation=False,speed_percent=a.speed_percent)
    if d.get('normal_task_sensor_profile'):
        manifest['normal_task_sensor_profile']=d['normal_task_sensor_profile']
    with a.output.open('x') as f:json.dump(manifest,f,indent=2)
    from piper_l_task.return_ready import READY_DEG
    print(json.dumps(dict(commands=len(path),minimum_clearance_m=clearance,goal_deg=list(READY_DEG))))


if __name__=='__main__':main()
