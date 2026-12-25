#!/usr/bin/env python3
"""Isolated loaded CARRY and reverse route planning; never sends CAN."""
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.carry_return import assemble,assemble_held,pick_place_stages
from piper_l_task.hover_commands import sampled_path
from piper_l_task.ros_plan_only import plan_request

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--design',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();d=json.loads(a.design.read_text())
    support_report=None
    from piper_l_task.cube_grasp import GO2_NORMAL_TRIAL_CLASSES, trial_enabled, minimum_normal_z
    if trial_enabled() and d.get('target_class') in GO2_NORMAL_TRIAL_CLASSES:
        source=Path(d['source_object_report']).resolve(strict=True)
        if hashlib.sha256(source.read_bytes()).hexdigest()!=d['source_files_sha256'].get(str(source.relative_to(ROOT))):
            raise ValueError('loaded support source changed')
        live=json.loads(source.read_text())
        if minimum_normal_z(live)<.99:
            if live['target_class'] != d['target_class'] or d['cube'].get('class_name','yellow_cube') != d['target_class']:
                raise ValueError('loaded trial support belongs to a different object class')
            if not np.allclose(live['table']['normal'],d['cube']['normal'],atol=1e-8,rtol=0):
                raise ValueError('loaded support normal differs from trial report')
            support_report=live
    m=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    attached=dict(body=d['cube'],dimensions_m=d['cube']['dimensions_m'],
        tcp_from_cube=(np.linalg.inv(m.fk(d['start_joints_rad']))@np.array(d['cube']['pose_base'])).tolist())
    attempts=[];stages=None
    if d.get('task_mode')=='pick-place':
        stages=pick_place_stages(d['start_joints_rad'],d['lift_joints_rad'],d['opening_m'])
        attempts=[dict(success=True,operation='NO_TRANSPORT_POSTURE',collision_screening_still_required=True)]
    else:
        from piper_l_task.fixed_carry import goal
        if d['carry_candidates']!=[goal(ROOT)]:
            raise ValueError('only the single configured fixed carry target is permitted; no fallback poses')
    for candidate in ([] if stages is not None else d['carry_candidates']):
        request=dict(frame='base_link',tcp_link='tcp_link',synthetic=False,
            start_joints_rad=d['lift_joints_rad'][-1],gripper_opening_m=d['initial_gripper_width_m'],
            require_camera_housing=True,require_camera_mount=True,require_go2_body=True,attached_cube=attached,
            table_plane=dict(normal=d['cube']['normal'],offset_m=d['cube']['table_offset_m']-.01),
            include_trajectories=True,return_to_start=d.get('task_mode')!='carry-held',
            waypoints=[dict(phase='carry',joint_target=candidate)])
        try:
            result=plan_request(request,support_report=support_report)
            carry=sampled_path(d['lift_joints_rad'][-1],result['plans'][0]['positions_rad'])
            if max(abs(a-b) for a,b in zip(carry[-1],candidate))>1e-8:
                carry+=sampled_path(carry[-1],[candidate])
            if d.get('task_mode')=='carry-held':
                stages=assemble_held(d['start_joints_rad'],d['lift_joints_rad'],carry)
            else:
                back=sampled_path(carry[-1],result['plans'][1]['positions_rad'])
                # Use the exact lift goal at the final return and screen the segment.
                back+=sampled_path(back[-1],[d['lift_joints_rad'][-1]])
                stages=assemble(d['start_joints_rad'],d['lift_joints_rad'],carry,back,d['opening_m'])
            stages[1]['hold_seconds']=json.loads((ROOT/'config/fixed_carry.json').read_text())['hold_seconds']
            attempts.append(dict(success=True,request=request,result=result));break
        except Exception as exc:attempts.append(dict(success=False,candidate=candidate,reason=str(exc)))
    if stages is None:raise ValueError('no loaded CARRY route: '+str(attempts))
    d.update(kind='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL',stage_count=len(stages),stages=stages,
        command_count=sum(len(s.get('command_joints_rad',[])) for s in stages),carry_attempts=attempts,
        carry_pose_qualification='single requested fold; loaded planning/screening only, walking unverified',
        scope=('live pick -> lift/verify/hold -> replace -> release -> retreat' if d.get('task_mode')=='pick-place' else 'held object -> lift -> carry -> remain clamped' if d.get('task_mode')=='carry-held' else 'held object -> lift -> carry -> replace -> release -> retreat'))
    for f in (a.design.resolve(),ROOT/'piper_l_task/ros_plan_only.py',ROOT/'piper_l_task/cube_contact.py',
              ROOT/'piper_l_task/cube_grasp.py',
              ROOT/'piper_l_task/table_support.py',ROOT/'piper_l_task/carry_return.py',Path(__file__).resolve(),
              ROOT/'piper_l_task/finger_contact_geometry.py',ROOT/'piper_l_task/tool_geometry.py',
              ROOT/'vendor/piper_l_with_gripper_description.xacro',
              *sorted((ROOT/'vendor/assets/agx_gripper/meshes').glob('gripper_link*.stl'))):
        d['source_files_sha256'][str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
    with a.output.open('x') as f:json.dump(d,f,indent=2)
    print(json.dumps(dict(status='CARRY_RETURN_PLAN_ONLY',commands=d['command_count'],carry_goal_deg=np.degrees(stages[1]['goal_joints_rad']).tolist())))

if __name__=='__main__':main()
