#!/usr/bin/env python3
"""Bounded camera + feedback-only observer + paired recording, with owned cleanup."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def stop_owned(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid,signal.SIGINT)
    try:
        process.wait(timeout=5.)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGTERM)
        process.wait(timeout=3.)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    a = p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    camera = observer = None
    with (a.output/'camera.log').open('w') as camera_log, (a.output/'observer.log').open('w') as arm_log:
        try:
            camera = subprocess.Popen(['bash',str(ROOT/'run_ros_camera.sh')],
                stdout=camera_log,stderr=subprocess.STDOUT,start_new_session=True)
            observer = subprocess.Popen([sys.executable,str(ROOT/'tools/run_ros_observer.py'),
                '--seconds','20','--output',str(a.output/'arm_observer.jsonl')],
                stdout=arm_log,stderr=subprocess.STDOUT,start_new_session=True)
            until = time.monotonic()+12.
            while time.monotonic()<until:
                if camera.poll() is not None or observer.poll() is not None:
                    raise RuntimeError('camera/observer exited before ready; inspect owned logs')
                if 'RealSense Node Is Up!' in (a.output/'camera.log').read_text():
                    break
                time.sleep(.1)
            else:
                raise TimeoutError('bounded camera startup timeout')
            subprocess.run([sys.executable,str(ROOT/'tools/record_ros_rgbd.py'),
                '--seconds','8','--output',str(a.output/'observation')],check=True,timeout=20.)
            if observer.wait(timeout=25.) != 0:
                raise RuntimeError('feedback observer failed; inspect observer.log')
            states = json.loads((a.output/'observation/synchronized_arm.json').read_text())
            if set(states) != {'joint','flange'}:
                raise RuntimeError('camera was recorded without a fresh synchronized arm state')
            print('SYNCHRONIZED_INPUTS_CAPTURED',str(a.output),flush=True)
        finally:
            stop_owned(camera)
            stop_owned(observer)


if __name__=='__main__':
    main()
