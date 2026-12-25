#!/usr/bin/env python3
"""Passive full-grasp audit. Never opens CAN or issues any motion/enable command.

It deliberately does NOT issue a hardware execution permit. A one-command
hardware sequence cannot be certified by an offline text-based audit.
"""
import argparse,json,sys
from pathlib import Path


def latest_health(path):
    health=None
    for line in path.read_text(encoding='utf-8').splitlines():
        if not line.strip(): continue
        row=json.loads(line)
        if row.get('kind')=='health' and row.get('gripper') is not None:
            health=row
    if health is None:raise ValueError('no complete passive CAN health sample')
    return health


def audit(health,proposal):
    blockers=[]
    if health.get('fault') or health.get('missing') or health.get('stale'):
        blockers.append('LIVE_CAN_FEEDBACK_MISSING_STALE_OR_FAULT')
    state=health.get('lifecycle',{}).get('state')
    if state!='ready_enabled':
        blockers.append('ARM_NOT_READY_ENABLED')
    raw=health.get('controller_raw')
    if not isinstance(raw,list) or len(raw)<3 or raw[:3]!=[1,0,1]:
        blockers.append('ARM_CONTROLLER_NOT_HEALTHY_CAN_J')
    flags=health.get('driver_flags',{})
    if len(flags)!=6 or any(flags.get(str(i))!=64 for i in range(1,7)):
        blockers.append('JOINT_DRIVERS_NOT_ALL_ENABLED')
    g=health.get('gripper')
    if not isinstance(g,list) or len(g)!=4 or g[0]!='width' or not 0<=g[1]<=.1:
        blockers.append('GRIPPER_FEEDBACK_INVALID')
    else:
        flag=g[3]
        if not isinstance(flag,int) or flag & 0x3F or flag & 0x80:
            blockers.append('GRIPPER_ERROR_OR_HOMING')
        if not isinstance(flag,int) or not flag & 0x40:
            blockers.append('GRIPPER_NOT_ENABLED')
    for key,code in (
        ('force_calibrated','GRIPPER_FORCE_UNCOMMISSIONED'),
        ('permitted_contacts_implemented','CONTACT_AWARE_COLLISION_MISSING'),
        ('held_object_collision_checked','HELD_OBJECT_COLLISION_MISSING'),
        ('full_trajectory_collision_checked','FULL_TRAJECTORY_COLLISION_MISSING'),
        ('physical_tcp_accuracy_verified','PHYSICAL_TCP_NOT_VERIFIED'),
    ):
        if proposal.get(key) is not True:blockers.append(code)
    if proposal.get('hardware_execution_permitted') is not False:
        blockers.append('PROPOSAL_EXECUTION_FLAG_TAMPERED')
    return dict(status='BLOCKED_FOR_HARDWARE',blockers=blockers,
       latest_arm_state=state,gripper_feedback=g,stage_count=proposal.get('stage_count'),
       hardware_control_sent=False,hardware_execution_permitted=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-log',type=Path,required=True)
    p.add_argument('--proposal',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    proposal=json.loads(a.proposal.read_text())
    if proposal.get('kind')!='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL':raise ValueError('wrong proposal kind')
    report=audit(latest_health(a.feedback_log),proposal)
    with a.output.open('x',encoding='utf-8') as f:json.dump(report,f,indent=2,ensure_ascii=False);f.write('\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
