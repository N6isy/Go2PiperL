#!/usr/bin/env python3
"""Offline incident evidence from saved JSONL only. No SDK, CAN or control I/O."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct


def audit(path):
    rows=[]
    with Path(path).open() as stream:
        for line in stream:
            try:row=json.loads(line)
            except ValueError:continue
            if isinstance(row,dict):rows.append(row)
    events=[r for r in rows if 'phase' in r and 'monotonic' in r]
    commands=[r for r in events if r['phase']=='command' and r.get('data',{}).get('api')=='move_j']
    if not commands:raise ValueError('no logged trajectory targets; no endpoint inference available')
    last=commands[-1];at=last['monotonic']
    stops=[r for r in events if r['phase'] in ('VELOCITY_MONITOR_STOP','FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED')]
    end=min((r['monotonic'] for r in stops if r['monotonic']>=at),default=events[-1]['monotonic'])
    raw=[r for r in rows if r.get('kind')=='can_rx' and not any(r.get(k,False) for k in ('error','remote','extended'))
         and at<r.get('received_mono',-math.inf)<end]
    joints=[]
    for joint in range(6):
        selected=[r for r in raw if r.get('id')==format(0x251+joint,'X') and len(r.get('data',''))==16]
        values=[struct.unpack('>hhi',bytes.fromhex(r['data'])) for r in selected]
        if len(values)<2:continue
        velocity=[math.degrees(v[0]*.001) for v in values]
        position=[math.degrees(v[2]*.001) for v in values]
        current=[v[1]*.001 for v in values]
        joints.append(dict(joint=joint+1,samples=len(values),span_s=selected[-1]['received_mono']-selected[0]['received_mono'],
            position_range_deg=max(position)-min(position),peak_reported_speed_deg_s=max(map(abs,velocity)),
            current_min_A=min(current),current_max_A=max(current),
            velocity_sign_reversals=sum(a*b<0 for a,b in zip(velocity,velocity[1:])),
            signed_displacement_deg=position[-1]-position[0]))
    snapshots=[r for r in events if at<=r['monotonic']<end and isinstance(r.get('data'),dict) and 'joints'in r['data']]
    target=last['data']['args'][0]
    failures=[r for r in events if r['phase']=='FAILED_NO_AUTOMATIC_RETRY']
    return dict(source=str(Path(path).resolve()),source_sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest(),
        hardware_control_sent=False,physical_root_cause_verified=False,
        last_trajectory_target_at=at,last_trajectory_target_deg=list(map(math.degrees,target)),
        no_new_logged_trajectory_target_duration_s=end-at,post_target_motor_evidence=joints,
        endpoint_controller_error_deg=(list(math.degrees(a-b) for a,b in zip(snapshots[-1]['data']['joints'],target)) if snapshots else None),
        failure=failures[-1]['data'] if failures else None,
        damping_stop_call_returned=any(r['phase']=='FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED' for r in events),
        interpretation='Post-target position/current/speed variation is evidence for investigation, not permission to ignore speed or certify holding. Audio and mechanical cause cannot be established from CAN alone.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--log',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args();result=audit(args.log)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
