#!/usr/bin/env python3
"""Own the plan-only process lifetime and persist the fixed path collision report."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--restart-snapshot',type=Path)
    p.add_argument('--observe-snapshot',type=Path)
    p.add_argument('--hover-manifest',type=Path)
    p.add_argument('--restart-observe-snapshot',type=Path)
    p.add_argument('--continuous-segments',action='store_true')
    a=p.parse_args()
    if a.restart_observe_snapshot:
        snapshot=json.loads(a.restart_observe_snapshot.read_text())
        if not snapshot.get('camera_profile'):
            p.error('observation-fold snapshot requires camera_profile (registered camera/mount); regenerate the recovery snapshot')
        if not Path(snapshot['camera_profile']).is_file():
            p.error('recovery camera_profile file missing: '+str(snapshot['camera_profile']))
    if a.output.exists(): raise FileExistsError(a.output)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with a.output.with_suffix('.planner.log').open('w') as log:
        launch=['bash',str(ROOT/'run_moveit_offline.sh')]
        if a.hover_manifest:
            manifest=json.loads(a.hover_manifest.read_text())
            launch+=['tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),
                'camera_profile:='+str(Path(manifest['source_plan']).with_suffix('.camera.json'))]
        if a.restart_observe_snapshot:
            snapshot=json.loads(a.restart_observe_snapshot.read_text())
            launch+=['tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),'camera_profile:='+snapshot['camera_profile']]
        if a.restart_snapshot:
            snapshot=json.loads(a.restart_snapshot.read_text())
            if snapshot.get('camera_profile'):
                launch+=['tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),'camera_profile:='+snapshot['camera_profile']]
        if a.observe_snapshot:
            snapshot=json.loads(a.observe_snapshot.read_text())
            if snapshot.get('camera_profile'):
                launch+=['tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),'camera_profile:='+snapshot['camera_profile']]
        proc=subprocess.Popen(launch,
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            check_args=(['tools/check_restart_sweep.py','--snapshot',str(a.restart_observe_snapshot.resolve()),'--observation-fold']
                if a.restart_observe_snapshot else ['tools/check_tabletop_observe.py','--hover-manifest',str(a.hover_manifest.resolve())]
                if a.hover_manifest else ['tools/check_tabletop_observe.py','--snapshot',str(a.observe_snapshot.resolve())]
                if a.observe_snapshot else ['tools/check_restart_sweep.py','--snapshot',str(a.restart_snapshot.resolve())]
                if a.restart_snapshot else ['tools/check_calibration_sweep.py'])
            if a.continuous_segments:
                if not (a.restart_snapshot or a.restart_observe_snapshot):raise ValueError('continuous segments only for checked restart path')
                check_args+=['--continuous-segments']
            result=subprocess.run(['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; exec /usr/bin/python3 "$@"',
                'offline-check',*check_args],
                cwd=ROOT,capture_output=True,text=True,timeout=40.)
            if result.returncode:
                raise RuntimeError(result.stdout+result.stderr)
            report=json.loads(result.stdout.strip().splitlines()[-1])
            a.output.write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(report),flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try: proc.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM); proc.wait(timeout=3.)


if __name__=='__main__': main()
