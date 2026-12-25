#!/usr/bin/env python3
"""Replay a recorded motion prefix through the candidate monitor. No hardware I/O.

Stops at the original task's first alarm, so feedback after a braking command
cannot be misrepresented as what would have happened without that stop.
"""
import argparse,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.feedback import SOURCE_IDS,decode
from piper_l_task.lifecycle import Snapshot
from piper_l_task.velocity_monitor import VelocityMonitor,VERSION


def replay(path):
    rows=[json.loads(l) for l in Path(path).open()]
    start=next(r['monotonic'] for r in rows if r.get('phase')=='TRAJECTORY_SPEED_PROFILE')
    end=next(r['monotonic'] for r in rows if r.get('phase')=='REPORTED_SPEED_LIMIT_EXCEEDED')
    profile=next(r['data'] for r in rows if r.get('phase')=='TRAJECTORY_SPEED_PROFILE')
    monitor=VelocityMonitor();samples={};events=[];count=0;result=None
    for r in rows:
        if r.get('kind')!='can_rx' or r.get('received') is not True:continue
        now=r['received_mono']
        if now>end:break
        can_id=int(r['id'],16)
        if r.get('error'):raise ValueError('CAN error in replay; not a speed-only case')
        if can_id not in SOURCE_IDS:continue
        if any(r.get(k) for k in ('extended','remote','fd')):raise ValueError('unexpected CAN frame')
        stamp=now-(r['received_wall']-r['kernel_wall'])
        samples[can_id]=(stamp,decode(can_id,bytes.fromhex(r['data'])))
        if now<start or any(i not in samples for i in SOURCE_IDS):continue
        status=samples[0x2A1][1]
        q=sum((samples[i][1] for i in (0x2A5,0x2A6,0x2A7)),())
        motors=[samples[i][1] for i in range(0x251,0x257)]
        flags=[samples[i][1][3] for i in range(0x261,0x267)]
        if ((status[0],status[1],status[2],status[3])!=(1,0,1,0)
            or status[6] or any(f!=64 for f in flags)):
            raise ValueError('nonhealthy replay state; cannot qualify a speed policy')
        s=Snapshot(tuple(samples[i][0] for i in SOURCE_IDS),q,
                   tuple(m[0] for m in motors),tuple(m[1] for m in motors),(True,)*6,
                   ctrl_mode=1,motion_mode=1)
        result=monitor.observe(s,now,reference_rate_deg_s=profile['rate_deg_s']);count+=1
        events.extend(dict(e,time_since_start_s=now-start) for e in result.get('events',[]))
        if result['verdict']=='stop':break
    return dict(status='RECORDED_PREFIX_REPLAY_ONLY',monitor_version=VERSION,source=str(Path(path).resolve()),
        observed_prefix_s=now-start,snapshots=count,final_verdict=result,
        events=events,hardware_execution=False,full_task_verified=False,
        note='Prefix ends no later than original alarm. Pending at its end is inconclusive; '
             'there is no recorded unbraked continuation and no claim of full-grasp success.')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--log',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=replay(a.log)
    with a.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps({k:v for k,v in result.items() if k!='events'}))


if __name__=='__main__':main()
