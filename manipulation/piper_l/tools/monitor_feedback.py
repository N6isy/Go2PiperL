#!/usr/bin/env python3
"""Passive SocketCAN feedback monitor. No SDK arm, queries or CAN sends.

For the previously verified PiPER-L v189 profile only. Does not discover firmware.
Uses separate receive and monitor threads; never enables or stops the arm.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_l_task.feedback import FeedbackStore, FeedbackMonitor, SOURCE_IDS, GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.lifecycle import Lifecycle
from piper_l_task.watchdog import DeadlineWatchdog


def receive_loop(bus, store, stopped, records, record_lock):
    try:
        while not stopped.is_set():
            msg = bus.recv(timeout=.05)
            if msg is None:
                continue
            from piper_l_task.feedback_capture import clock_pair
            now_wall,now_mono,uncertainty=clock_pair()
            store.ingest(msg.arbitration_id, msg.data, kernel_wall=msg.timestamp,
                         now_mono=now_mono, now_wall=now_wall,
                         extended=msg.is_extended_id, remote=msg.is_remote_frame,
                         error=msg.is_error_frame, fd=msg.is_fd,
                         received=msg.is_rx,receive_clock_uncertainty_s=uncertainty)
            with record_lock:
                if len(records) >= records.maxlen:
                    store.fail('raw evidence buffer overflow')
                else:
                    records.append(dict(kind='can_rx', id=f'{msg.arbitration_id:03X}',
                                        data=bytes(msg.data).hex(), kernel_wall=msg.timestamp,
                                        extended=msg.is_extended_id, remote=msg.is_remote_frame,
                                        error=msg.is_error_frame, fd=msg.is_fd, received=msg.is_rx,
                                        received_mono=now_mono, received_wall=now_wall,
                                        receive_clock_uncertainty_s=uncertainty))
    except Exception as exc:
        store.fail('CAN receiver failed: '+repr(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', required=True)
    parser.add_argument('--profile', required=True, choices=('v189',))
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--output', type=Path, required=True,
                        help='new JSONL file; existing files are never overwritten')
    args = parser.parse_args()
    if not args.channel.strip() or not math.isfinite(args.seconds) or not 3 <= args.seconds <= 60:
        parser.error('channel required; duration must be finite in [3,60] seconds')
    import can
    # All socket filters are feedback IDs; no send method is ever called.
    filters = [dict(can_id=i, can_mask=0x7FF, extended=False)
               for i in SOURCE_IDS+(GRIPPER_ID,)]
    stopped = threading.Event()
    record_lock = threading.Lock()
    records = deque(maxlen=20000)
    reader = watcher = bus = None
    # Opening output first prevents connecting if the evidence path is invalid.
    with args.output.open('x', encoding='utf-8') as log:
        try:
            bus,store = open_feedback_capture(can.Bus,interface='socketcan', channel=args.channel,
                          can_filters=filters, receive_own_messages=False)
            started_wall,started=store.wall_anchor,store.started
            log.write(json.dumps(dict(kind='capture_start', channel=args.channel,
                                      model='PiPER-L', profile=args.profile,
                                      started_mono=started, started_wall=started_wall,
                                      freshness_s=.3, startup_timeout_s=3.,
                                      profile_verified_by_this_capture=False,
                                      can_transmit_enabled=False))+'\n')
            monitor = FeedbackMonitor(store)
            watchdog = DeadlineWatchdog(started=started, heartbeat_timeout=.5)
            life = Lifecycle()

            def watch():
                # Independent of CAN recv, SDK calls, and console/file writes.
                while not stopped.wait(.02):
                    now = time.monotonic()
                    monitor.poll(now)
                    fault = watchdog.poll()
                    if fault:
                        store.fail(fault)

            reader = threading.Thread(target=receive_loop,
                                      args=(bus, store, stopped, records, record_lock),
                                      name='piper-passive-rx', daemon=True)
            watcher = threading.Thread(target=watch, name='piper-feedback-watchdog', daemon=True)
            reader.start()
            watcher.start()
            print('PASSIVE ONLY: no CAN transmit, enable, reset, motion or stop', flush=True)
            next_report = started
            while time.monotonic()-started < args.seconds:
                now = time.monotonic()
                watchdog.heartbeat()
                health = store.view()[1]
                if not health['fault'] and not health['missing'] and not health['stale']:
                    try:
                        snap = store.snapshot()
                        life.observe(snap, time.monotonic())
                    except ValueError as exc:
                        store.fail(str(exc))
                if now >= next_report or health['fault']:
                    samples, health = store.view()
                    report = dict(kind='health', monotonic=now, **health,
                                  lifecycle=life.report(),
                                  controller_raw=samples[0x2A1].values if 0x2A1 in samples else None,
                                  joint_pairs_deg={f'{i:03X}': [math.degrees(v) for v in samples[i].values]
                                                   for i in (0x2A5, 0x2A6, 0x2A7) if i in samples},
                                  driver_flags={str(i-0x260): samples[i].values[3]
                                                for i in range(0x261, 0x267) if i in samples},
                                  gripper=samples[GRIPPER_ID].values if GRIPPER_ID in samples else None,
                                  passive_receiver_attached=True,
                                  stop_sent=False)
                    print(json.dumps(report, ensure_ascii=False), flush=True)
                    log.write(json.dumps(report, ensure_ascii=False)+'\n')
                    next_report = now+1.
                with record_lock:
                    batch = list(records)
                    records.clear()
                for row in batch:
                    log.write(json.dumps(row)+'\n')
                if health['fault']:
                    return 2
                time.sleep(.02)
            health = store.view()[1]
            return 2 if health['fault'] or health['missing'] or health['stale'] else 0
        finally:
            stopped.set()
            for thread in (reader, watcher):
                if thread is not None:
                    thread.join(timeout=.2)
            blocked = reader is not None and reader.is_alive()
            # Avoid an unbounded shutdown call on a wedged receive worker.
            if bus is not None and not blocked:
                bus.shutdown()
            with record_lock:
                tail = list(records)
                records.clear()
            for row in tail:
                log.write(json.dumps(row)+'\n')
            log.write(json.dumps(dict(kind='exit', receiver_still_blocked=blocked,
                                      stop_sent=False))+'\n')
            if blocked:
                print('Receiver did not exit within 0.2s; physical state unverified', file=sys.stderr)


if __name__ == '__main__':
    raise SystemExit(main())
