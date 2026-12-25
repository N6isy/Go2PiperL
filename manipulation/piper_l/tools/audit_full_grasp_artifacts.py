#!/usr/bin/env python3
"""Read-only independent audit for PiPER-L 9-phase offline grasp proposal.

Never imports pyAgxArm, python-can, ROS or accesses CAN/USB. This is NOT a
collision check and never authorizes hardware movement.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
from pathlib import Path

PHASES = (
    ('set_pregrasp_width', 'GRIPPER_PROPOSAL'),
    ('approach_45mm', 'ARM_JOINT_PROPOSAL'),
    ('approach_18mm', 'ARM_JOINT_PROPOSAL'),
    ('insert_to_side_grasp', 'ARM_JOINT_PROPOSAL'),
    ('close_on_cube', 'GRIPPER_PROPOSAL'),
    ('lift_30mm_above_top', 'ARM_JOINT_PROPOSAL'),
    ('replace_to_grasp_height', 'ARM_JOINT_PROPOSAL'),
    ('open_release', 'GRIPPER_PROPOSAL'),
    ('retreat_55mm', 'ARM_JOINT_PROPOSAL'),
)
EXPECTED_CLEARANCES = {
    'approach_45mm': .045, 'approach_18mm': .018,
    'insert_to_side_grasp': -.012, 'lift_30mm_above_top': .030,
    'replace_to_grasp_height': -.012, 'retreat_55mm': .055,
}
EXPECTED_GRIPPER = {'set_pregrasp_width': .060,
                    'close_on_cube': .048, 'open_release': .060}


def vec6(v):
    if not isinstance(v, (tuple, list)) or len(v) != 6 or any(
        not isinstance(x, (float, int)) or isinstance(x, bool) or not math.isfinite(x)
        for x in v
    ):
        raise ValueError('expected six finite numerical joint coordinates')
    return [float(x) for x in v]


def sha_bytes(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_source_hashes(proposal, project_root):
    """Bind review to the unchanged historic log, model and observation files."""
    root=Path(project_root).resolve(strict=True)
    entries=proposal.get('source_files_sha256')
    if not isinstance(entries,dict) or len(entries)<4:
        raise ValueError('missing source hashes')
    for name,checksum in entries.items():
        file=(root / name).resolve(strict=True)
        try:
            file.relative_to(root)
        except ValueError as exc:
            raise ValueError('source path escapes project root') from exc
        if sha_bytes(file)!=checksum:
            raise ValueError('source sha256 mismatch: '+name)
    return len(entries)


def check_proposal(d):
    if (d.get('kind') != 'PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL'
        or d.get('units') != 'm_rad' or d.get('hardware_execution_permitted') is not False):
        raise ValueError('wrong/unsafe offline proposal header')
    if not isinstance(d.get('stages'), list) or len(d['stages']) != 9 or d.get('stage_count') != 9:
        raise ValueError('nine fixed phases required')
    prev=vec6(d['start_joints_rad']); count=0; max_step=0.; stages=[]
    opening=float(d['initial_gripper_width_m'])
    if not .03 <= opening <= .1:
        raise ValueError('unexpected initial jaw opening')
    dynamic=d.get('schema_version')==2
    approach_opening=None
    if dynamic:
        minimum=d['grasp_parameters']['opening_m']
        approach_opening=minimum if d.get('target_class')=='zucchini' else max(opening,minimum)
    phases=(tuple(zip(('set_pregrasp_width','approach_clearance','approach_gate','insert_to_side_grasp','close_on_cube','lift','replace','open_release','retreat'),[v[1] for v in PHASES])) if dynamic else PHASES)
    for row,(phase,typ) in zip(d['stages'],phases):
        if row.get('phase') != phase or row.get('type') != typ:
            raise ValueError('phase sequence/type mismatch at ' + phase)
        if typ == 'GRIPPER_PROPOSAL':
            w=row.get('target_width_m')
            expected=(d['grasp_parameters']['close_target_m'] if phase=='close_on_cube' else approach_opening) if dynamic else EXPECTED_GRIPPER[phase]
            if not isinstance(w,(int,float)) or not (0. if d.get('target_class')=='bowl' else .006 if d.get('target_class')=='zucchini' else .025)<=w<=.1 or abs(w-expected) > 1e-9:
                raise ValueError('unexpected gripper width '+phase)
            if row.get('force_n') is not None:
                raise ValueError('uncommissioned force is not allowed in proposal')
            opening=float(w)
            stages.append(dict(phase=phase,kind='gripper',opening_m=opening,
                               hardware_gripper_force_verified=False))
            continue
        start=vec6(row.get('from_joints_rad'))
        if max(abs(x-y) for x,y in zip(prev,start))>1e-8:
            raise ValueError('discontinuous arm phase start '+phase)
        waypoints=row.get('command_joints_rad')
        if not isinstance(waypoints,list) or not waypoints:
            raise ValueError('missing arm waypoints at '+phase)
        local_max=0.
        for cmd in waypoints:
            target=vec6(cmd)
            step=max(abs(x-y) for x,y in zip(prev,target))
            if step>math.radians(1)+1e-8:
                raise ValueError('joint step larger than 1 degree at '+phase)
            max_step=max(max_step,step); local_max=max(local_max,step)
            prev=target;count+=1
        goal=vec6(row.get('goal_joints_rad'))
        if max(abs(x-y) for x,y in zip(prev,goal))>1e-8:
            raise ValueError('arm goal differs from last command '+phase)
        height=row.get('target_tcp_clearance_m')
        achieved=row.get('achieved_tcp_clearance_m')
        if any(not isinstance(v,(int,float)) or not math.isfinite(v) for v in (height,achieved)):
            raise ValueError('nonfinite TCP clearance at '+phase)
        expected_height=height if dynamic else EXPECTED_CLEARANCES[phase]
        if abs(height-expected_height)>1e-8 or abs(height-achieved)>.001:
            raise ValueError('TCP reported height error at '+phase)
        if row.get('collision_checked') is not False:
            raise ValueError('unverified collision flag unexpectedly asserted')
        stages.append(dict(phase=phase,kind='arm',command_count=len(waypoints),
                           nominal_tcp_clearance_mm=round(1000*achieved,3),
                           jaw_width_m=opening,contact_phase=bool(row.get('contact_permitted')),
                           moveit_collision_checked=False,
                           max_joint_step_deg=math.degrees(local_max)))
    if count != d.get('command_count') or count<1:
        raise ValueError('proposal command count disagrees with actual reviewed trajectory')
    if d.get('full_trajectory_collision_checked') is not False:
        raise ValueError('full path cannot be claimed collision checked')
    if d.get('force_calibrated') is not False:
        raise ValueError('gripper force cannot be claimed verified')
    if d.get('held_object_collision_checked') is not False:
        raise ValueError('attached object cannot be claimed checked')
    if d.get('permitted_contacts_implemented') is not False:
        raise ValueError('contact rules cannot be claimed implemented')
    return dict(arm_command_count=count,maximum_command_joint_step_deg=math.degrees(max_step),
                stages=stages)


def latest_health(path):
    latest=None
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        if not line.strip():continue
        row=json.loads(line)
        if row.get('kind')=='health' and row.get('gripper') is not None:
            latest=row
    if latest is None:raise ValueError('no complete passive health record')
    return latest


def audit_feedback(h, proposal):
    blockers=[]
    if h.get('fault') or h.get('missing') or h.get('stale'):
        blockers.append('CAN_FAULT_OR_INCOMPLETE_FEEDBACK')
    raw=h.get('controller_raw')
    if not isinstance(raw,list) or raw[:3] != [1,0,1]:
        blockers.append('CAN_J_CONTROLLER_NOT_HEALTHY')
    flags=h.get('driver_flags',{})
    if not isinstance(flags,dict) or any(flags.get(str(i))!=64 for i in range(1,7)):
        blockers.append('ARM_SIX_AXES_NOT_CONFIRMED_ENABLED')
    current=[]
    try:
        pairs=h['joint_pairs_deg']
        for key in ('2A5','2A6','2A7'):current+=pairs[key]
        if len(current)!=6:raise ValueError('bad angles')
        difference=max(abs(a-math.degrees(b)) for a,b in zip(current,proposal['start_joints_rad']))
        if difference>.15:blockers.append('ARM_START_POSE_DIFFERS_FROM_REVIEWED_PROPOSAL')
    except (KeyError,TypeError,ValueError):
        difference=None
        blockers.append('JOINT_POSITION_FEEDBACK_MISSING')
    gripper=h.get('gripper')
    if not isinstance(gripper,list) or len(gripper)!=4 or gripper[0]!='width':
        blockers.append('GRIPPER_WIDTH_FEEDBACK_MISSING')
    else:
        if abs(gripper[1]-proposal['initial_gripper_width_m'])>.001:
            blockers.append('GRIPPER_WIDTH_DIFFERS_FROM_PROPOSAL')
        if not isinstance(gripper[3],int) or not gripper[3]&0x40:
            blockers.append('GRIPPER_NOT_ENABLED')
        if isinstance(gripper[3],int) and gripper[3]&0xBF:
            blockers.append('GRIPPER_FAULT_OR_HOMING_STATUS')
    # The lifecycle state 'observing' from a short passive session is not
    # equivalent to arm disabled if the actual status and six flags are good.
    return dict(arm_position_max_error_deg=difference,
                controller_raw=raw,driver_flags=flags,
                lifecycle_label=h.get('lifecycle',{}).get('state'),
                gripper_feedback=gripper,blockers=blockers)


def perform(proposal_file,feedback_file,project_root):
    proposal_path=Path(proposal_file)
    d=json.loads(proposal_path.read_text(encoding='utf-8'))
    structural=check_proposal(d)
    structural['source_files_verified']=validate_source_hashes(d,project_root)
    h=latest_health(feedback_file)
    state=audit_feedback(h,d)
    blockers=list(state['blockers'])
    blockers += ['GRIPPER_FORCE_NOT_COMMISSIONED',
                 'GRIPPER_CONTACT_NOT_VALIDATED',
                 'MOVEIT_FULL_PATH_NOT_CHECKED',
                 'HELD_OBJECT_NOT_IN_COLLISION_SCENE',
                 'PHYSICAL_TCP_ACCURACY_NOT_VERIFIED',
                 'LIVE_CAMERA_AND_CABLE_CLEARANCE_NOT_RECHECKED']
    return dict(status='BLOCKED_NOT_EXECUTABLE',
                proposal_sha256=sha_bytes(proposal_path),
                hardware_control_sent=False,hardware_execution_permitted=False,
                source='offline proposal + passive CAN log',
                structural_check='PASS',structural=structural,
                passive_feedback=state,
                blockers=blockers,
                note='No hardware writes, no MoveIt services, no contact commissioning.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--proposal',type=Path,required=True)
    p.add_argument('--feedback-log',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--project-root',type=Path,default=Path.cwd())
    a=p.parse_args()
    report=perform(a.proposal,a.feedback_log,a.project_root)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.open('x',encoding='utf-8') as f:
        json.dump(report,f,indent=2,ensure_ascii=False)
        f.write('\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('structural','passive_feedback')},
                     ensure_ascii=False,indent=2))

if __name__=='__main__': main()
