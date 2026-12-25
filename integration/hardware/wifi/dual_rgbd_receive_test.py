#!/usr/bin/env python3
"""Laptop paired RGB-D decode/throughput measurement, no motion or reconnect."""
import argparse
import json
from pathlib import Path
import sys
import threading
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from network_rgbd_source import TcpRgbdSource


def receive(host,port,seconds,results):
    report={'port':port,'frames':0,'bytes':0,'repeated_ids':0,'source_backwards':0,
            'max_arrival_gap_s':0.,'max_source_gap_s':0.,'errors':[]}
    source=TcpRgbdSource(host=host,port=port,timeout_s=3.,allow_relay=False,retain_packet=True)
    begin=time.monotonic();last_arrival=None;last_stamp=None;last_id=None
    try:
        source.start();report['peer']=source._socket.getpeername()
        deadline=begin+seconds
        while time.monotonic()<deadline:
            frame=source.read();now=time.monotonic()
            if last_arrival is not None:
                report['max_arrival_gap_s']=max(report['max_arrival_gap_s'],now-last_arrival)
                report['max_source_gap_s']=max(report['max_source_gap_s'],(frame.timestamp_ms-last_stamp)/1000)
                if frame.frame_id<=last_id:report['repeated_ids']+=1
                if frame.timestamp_ms<=last_stamp:report['source_backwards']+=1
            report['frames']+=1;report['bytes']+=len(source.last_packet)
            last_arrival,last_stamp,last_id=now,frame.timestamp_ms,frame.frame_id
    except Exception as exc:report['errors'].append(str(exc))
    finally:
        source.stop();elapsed=time.monotonic()-begin
        report['elapsed_s']=elapsed;report['fps']=report['frames']/elapsed
        report['mbps']=report['bytes']*8/elapsed/1e6
        report['pass']=(not report['errors'] and report['fps']>=3.5
                        and report['max_arrival_gap_s']<2. and report['max_source_gap_s']<2.
                        and report['repeated_ids']==0 and report['source_backwards']==0)
        results.append(report)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',required=True)
    parser.add_argument('--seconds',type=int,default=300)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--camera',choices=('front','wrist','both'),default='both')
    args=parser.parse_args()
    if not 10<=args.seconds<=600:raise ValueError('duration 10..600 required')
    if args.output.exists():raise ValueError('refusing to overwrite report')
    results=[]
    ports=(15601,15602) if args.camera=='both' else ((15601,) if args.camera=='front' else (15602,))
    threads=[threading.Thread(target=receive,args=(args.host,p,args.seconds,results)) for p in ports]
    for t in threads:t.start()
    for t in threads:t.join(timeout=args.seconds+10)
    report={'camera_results':sorted(results,key=lambda r:r['port']),
            'pass':len(results)==len(ports) and all(r['pass'] for r in results),
            'robot_control_started':False,
            'note':'Wireless route and interface counters must be verified separately; IP alone is not interface proof.'}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x') as stream:json.dump(report,stream,indent=2)
    print(json.dumps(report,indent=2),flush=True)
    return 0 if report['pass'] else 1


if __name__=='__main__':raise SystemExit(main())
