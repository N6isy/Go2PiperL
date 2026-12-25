#!/usr/bin/env python3
"""Passive current contact revalidation. NO CAN transmit, enable, jaw or motion."""
import argparse,json,sys,time
from dataclasses import asdict
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.feedback import SOURCE_IDS,GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.hold_evidence import HoldEvidence
from piper_l_task.held_revalidation import source,check_sample


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--task',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    src=source(a.task,ROOT,time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    import can
    bus,store=open_feedback_capture(can.Bus,interface='socketcan',channel='can0',receive_own_messages=False,
        can_filters=[dict(can_id=i,can_mask=0x7ff,extended=False) for i in SOURCE_IDS+(GRIPPER_ID,)])
    start=time.monotonic();hold=None;since=last=None;count=0;width=None
    try:
        with a.output.open('x') as log:
            try:
                while time.monotonic()-start<4.:
                    m=bus.recv(.01);now=time.monotonic()
                    if m is not None:
                        store.ingest(m.arbitration_id,m.data,kernel_wall=m.timestamp,now_mono=now,now_wall=time.time(),
                            error=m.is_error_frame,extended=m.is_extended_id,remote=m.is_remote_frame,fd=m.is_fd,received=m.is_rx)
                    if last is not None and now-last<.02:continue
                    samples,health=store.view(now)
                    if health['fault']:raise RuntimeError(health['fault'])
                    if health['missing']:
                        if now-start>1.:raise RuntimeError('missing passive held feedback')
                        continue
                    s=store.snapshot(now);g=samples[GRIPPER_ID]
                    if hold is None:
                        hold=HoldEvidence(s,goal=s.joints,adaptive_velocity=True);since=now;width=g.values[1]
                    ready=check_sample(s,g.values,g.timestamp,now,src['pose'],hold,target_class=src['target_class'])
                    if abs(g.values[1]-width)>.0005:raise RuntimeError('held jaw width changed')
                    count+=1;last=now
                    log.write(json.dumps(dict(phase='held_contact_sample',monotonic=now,data=asdict(s),
                        gripper=list(g.values),gripper_stamp=g.timestamp))+'\n')
                    if ready and now-since>=.5 and count>=20:
                        proof=dict(source_task=str(src['task'].relative_to(ROOT)),source_sha256=src['bindings'],
                            snapshot=asdict(s),created_wall_s=time.time(),hardware_control_sent=False,
                            old_failure_unchanged=True,physical_lift_verified=False)
                        log.write(json.dumps(dict(phase='CURRENT_HELD_CONTACT_REVALIDATED_NO_CONTROL',data=proof))+'\n')
                        print(json.dumps(dict(status='CURRENT_HELD_CONTACT_REVALIDATED_NO_CONTROL',width_m=g.values[1],force_n=g.values[2],samples=count)))
                        return 0
                raise TimeoutError('passive held-contact validation deadline')
            except Exception as e:
                log.write(json.dumps(dict(phase='HELD_REVALIDATION_FAILED_NO_CONTROL',data=str(e)))+'\n');raise
    finally:bus.shutdown()


if __name__=='__main__':raise SystemExit(main())
