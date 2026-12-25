#!/usr/bin/env python3
"""Bounded camera-only wireless test supervisor; never starts D1/robot control.

Uses two EXISTING RGB-D sender binaries on dedicated test ports. Logs only
metrics, not images. Stops exactly the children it started on exit or timeout.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

SENDER=Path('/home/lzq/go2_rgbd_bridge/orin/go2_orin_rgbd_streamer')
SERIALS=('243222071711','233622079350')
PORTS=(15601,15602)


def iface_stats(name):
    root=Path('/sys/class/net')/name/'statistics'
    return {key:int((root/key).read_text()) for key in
            ('rx_bytes','tx_bytes','rx_errors','tx_errors','rx_dropped','tx_dropped')}


def listeners():
    return {int(row.split()[1].split(':')[1],16)
            for row in Path('/proc/net/tcp').read_text().splitlines()[1:]
            if row.split()[3]=='0A'}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=int,default=330)
    parser.add_argument('--camera',choices=('front','wrist','both'),default='both')
    args=parser.parse_args()
    if not 15 <= args.seconds <= 600:raise ValueError('bounded test duration 15..600 seconds')
    ready=json.loads(Path('/tmp/go2_wifi_attended_latest.json').read_text())
    if ready.get('ready') is not True:raise RuntimeError('attended Wi-Fi setup not ready')
    if ready.get('expires_monotonic',0)-time.monotonic()<args.seconds+40:
        raise RuntimeError('attended Wi-Fi lease too short for this camera test; renew before starting')
    if ready.get('boot_id') and ready['boot_id']!=Path('/proc/sys/kernel/random/boot_id').read_text().strip():
        raise RuntimeError('attended Wi-Fi boot mismatch')
    selected=(0,1) if args.camera=='both' else ((0,) if args.camera=='front' else (1,))
    ports=tuple(PORTS[i] for i in selected)
    serials=tuple(SERIALS[i] for i in selected)
    route=subprocess.run(['ip','route','get',ready['laptop'],'from',ready['wireless_ip']],
                         capture_output=True,text=True,check=True).stdout
    if 'dev wlan0' not in route:raise RuntimeError('wireless source route missing')
    if set(ports)&listeners():raise RuntimeError('test port occupied; no process replaced')
    if not SENDER.is_file():raise RuntimeError('existing sender missing; no install attempted')
    processes=[];logs=[]
    state=Path(ready['state_dir'])
    if state.parent!=Path('/tmp') or not state.name.startswith('go2_wifi_attended_'):
        raise RuntimeError('invalid attended state directory')
    report={'wireless_ip':ready['wireless_ip'],'source_route':route.strip(),
            'started':time.time(),'before':{i:iface_stats(i) for i in ('eth0','wlan0')},
            'ports':ports,'serials':serials,'robot_control_started':False}
    def interrupt(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt);signal.signal(signal.SIGINT,interrupt)
    signal.signal(signal.SIGHUP,interrupt)
    try:
        for i in selected:
            serial,exclude,port=SERIALS[i],SERIALS[1-i],PORTS[i]
            log=(state/f'camera_{serial}.log').open('w');logs.append(log)
            env=os.environ.copy()
            env['LD_LIBRARY_PATH']='/opt/ros/noetic/lib:/opt/ros/noetic/lib/aarch64-linux-gnu'
            proc=subprocess.Popen([str(SENDER),'--port',str(port),'--width','640','--height','480',
                                   '--fps','15','--send-every','3','--color-format','jpeg',
                                   '--jpeg-quality','90','--exclude-serial',exclude],
                                  stdout=log,stderr=subprocess.STDOUT,env=env)
            processes.append(proc)
        deadline=time.monotonic()+25
        while time.monotonic()<deadline:
            if any(p.poll() is not None for p in processes):raise RuntimeError('camera sender failed during startup')
            if set(ports)<=listeners():break
            time.sleep(.2)
        else:raise RuntimeError('both camera test listeners not ready')
        (state/'camera_test_ready.json').write_text(json.dumps({'ready':True,'ports':ports})+'\n')
        print('CAMERA_WIRELESS_TEST_READY '+str(state),flush=True)
        deadline=time.monotonic()+args.seconds
        next_route_check=time.monotonic()
        while time.monotonic()<deadline and not (state/'camera_test_done').exists():
            if any(p.poll() is not None for p in processes):raise RuntimeError('camera sender exited')
            if time.monotonic()>=ready['expires_monotonic']:
                raise RuntimeError('attended Wi-Fi lease expired')
            if time.monotonic()>=next_route_check:
                route_now=subprocess.run(['ip','route','get',ready['laptop'],'from',ready['wireless_ip']],
                                         capture_output=True,text=True,check=True).stdout
                if 'dev wlan0' not in route_now:raise RuntimeError('wireless source route lost')
                next_route_check=time.monotonic()+5
            time.sleep(1)
        report['status']='finished'
    except BaseException as exc:
        report['status']='stopped';report['error']=str(exc)
        raise
    finally:
        for proc in processes:
            if proc.poll() is None:proc.send_signal(signal.SIGINT)
        for proc in processes:
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:proc.wait(timeout=2)
                except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=2)
        for log in logs:log.close()
        report['after']={i:iface_stats(i) for i in ('eth0','wlan0')}
        report['finished']=time.time();report['all_owned_camera_senders_stopped']=True
        (state/'board_camera_test_report.json').write_text(json.dumps(report,indent=2)+'\n')
        (state/'camera_test_ready.json').write_text(json.dumps({'ready':False,'ports':ports})+'\n')
        print(json.dumps(report),flush=True)


if __name__=='__main__':main()
