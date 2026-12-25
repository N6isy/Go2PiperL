#!/usr/bin/env python3
"""Normal pre-descent feedback check; passive only, no target or stop injection."""
import argparse,json,sys,time
from dataclasses import asdict
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.feedback import SOURCE_IDS,GRIPPER_ID
from piper_l_task.hold_evidence import HoldEvidence


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    import can
    with a.output.open('x') as log:
        bus,store=open_feedback_capture(can.Bus,interface='socketcan',channel='can0',receive_own_messages=False,
            can_filters=[dict(can_id=i,can_mask=0x7ff,extended=False) for i in SOURCE_IDS+(GRIPPER_ID,)])
        start=time.monotonic();hold=None;at=last=None;count=0
        try:
            while time.monotonic()-start<4:
                m=bus.recv(.02);now=time.monotonic()
                if m is not None:
                    store.ingest(m.arbitration_id,m.data,kernel_wall=m.timestamp,now_mono=now,now_wall=time.time(),
                        error=m.is_error_frame,extended=m.is_extended_id,remote=m.is_remote_frame,fd=m.is_fd,received=m.is_rx)
                if last is not None and now-last<.02:continue
                samples,health=store.view(now)
                if health['fault']:raise RuntimeError(health['fault'])
                if health['missing']:
                    if now-start>1:raise RuntimeError('missing readiness feedback')
                    continue
                s=store.snapshot(now)
                if hold is None:hold=HoldEvidence(s,goal=s.joints,adaptive_velocity=True);at=now
                speed_ready=hold.check(s,now)
                g=samples[GRIPPER_ID].values
                if g[0]!='width' or g[3]!=64 or not .09<=g[1]<=.1 or abs(g[2])>1.5:
                    raise RuntimeError('healthy empty near-open jaws required')
                count+=1;last=now
                log.write(json.dumps(dict(phase='normal_readiness_sample',monotonic=now,data=asdict(s),
                    gripper=list(g),gripper_stamp=samples[GRIPPER_ID].timestamp))+'\n')
                if speed_ready and now-at>=.5 and count>=20:
                    proof=dict(snapshot=asdict(s),samples=count,duration_s=now-at,CAN_transmit=False,
                        wall_s=time.time(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
                    log.write(json.dumps(dict(phase='NORMAL_PASSIVE_GRASP_READINESS_VERIFIED',data=proof))+'\n')
                    print('NORMAL_PASSIVE_GRASP_READINESS_VERIFIED');return 0
            raise TimeoutError('normal readiness not established; no motion sent')
        except Exception as e:
            log.write(json.dumps(dict(phase='READINESS_FAILED_NO_CONTROL',data=str(e)))+'\n');raise
        finally:bus.shutdown()


if __name__=='__main__':raise SystemExit(main())
