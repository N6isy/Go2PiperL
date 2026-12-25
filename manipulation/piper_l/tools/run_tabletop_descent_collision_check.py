#!/usr/bin/env python3
"""Offline-only first-descent collision check with owned isolated MoveIt process.

No CAN/SDK/robot transport. Produces a review report, not an executable manifest.
Does not modify existing hardware runner or authorize descent.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--candidate',required=True,type=Path)
    p.add_argument('--camera-profile',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    candidate=a.candidate.resolve(strict=True)
    camera=a.camera_profile.resolve(strict=True)
    output=a.output.resolve()
    if output.exists():
        raise FileExistsError(output)
    if output.parent.is_dir() is False:
        raise FileNotFoundError('Create a new review directory before running')
    logpath=output.with_suffix('.planner.log')
    if logpath.exists():
        raise FileExistsError(logpath)
    # Fail before spawning a ROS process if the camera collision model is missing.
    profile=json.loads(camera.read_text(encoding='utf-8'))
    if not profile.get('boxes') or not profile.get('meshes'):
        raise ValueError('camera housing and registered mounting hull required')
    launch=[
        'bash',str(ROOT/'run_moveit_offline.sh'),
        'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),
        'camera_profile:='+str(camera),
    ]
    env=dict(os.environ)
    env['ROS_DOMAIN_ID']='51'
    env['ROS_LOCALHOST_ONLY']='1'
    proc=None
    with logpath.open('x',encoding='utf-8') as logfile:
        try:
            proc=subprocess.Popen(launch,cwd=ROOT,env=env,stdout=logfile,
                                  stderr=subprocess.STDOUT,start_new_session=True)
            command=['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; exec /usr/bin/python3 "$@"',
                'offline-descent-collision',
                str(ROOT/'tools/check_tabletop_descent_command_path.py'),
                '--candidate',str(candidate),'--camera-profile',str(camera)]
            finished=subprocess.run(command,cwd=ROOT,env=env,
                                    capture_output=True,text=True,timeout=60,check=False)
            if finished.returncode != 0:
                raise RuntimeError('offline collision check FAILED:\n'+finished.stdout+'\n'+finished.stderr)
            lines=[line.strip() for line in finished.stdout.splitlines() if line.strip()]
            if not lines:
                raise RuntimeError('offline collision checker produced no report')
            report=json.loads(lines[-1])
            if (report.get('valid') is not True or report.get('collision_checked') is not True
                or report.get('purpose')!='TABLETOP_FIRST_DESCENT_10MM_OFFLINE_ONLY'
                or report.get('hardware_execution') is not False):
                raise RuntimeError('unexpected checker output, no report was accepted')
            with output.open('x',encoding='utf-8') as f:
                json.dump(report,f,indent=2,ensure_ascii=False)
                f.write('\n')
            print(json.dumps({'status':'OFFLINE_COLLISION_PASSED_NOT_AUTHORIZED',
                              'report':str(output),'details':report},ensure_ascii=False,indent=2),flush=True)
        finally:
            if proc is not None and proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL)
                        proc.wait(timeout=3)


if __name__=='__main__':
    main()
