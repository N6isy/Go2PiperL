#!/usr/bin/env python3
"""Isolated top-down side-view planning before any target detection; no driver."""
import argparse,os,signal,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera-profile',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a,_=p.parse_known_args()
    if a.output.exists():raise FileExistsError(a.output)
    with a.output.with_suffix('.planner.log').open('x') as log:
        proc=subprocess.Popen(['bash',str(ROOT/'run_moveit_offline.sh'),
            'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),'camera_profile:='+str(a.camera_profile.resolve())],
            cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            result=subprocess.run(['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; exec /usr/bin/python3 "$@"',
                'initial-top-side',str(ROOT/'tools/prepare_side_observation.py'),*sys.argv[1:]],
                cwd=ROOT,capture_output=True,text=True,timeout=150)
            a.output.with_suffix('.client.log').write_text(result.stdout+result.stderr)
            if result.returncode:raise RuntimeError('initial top-down side planning failed: '+result.stdout+result.stderr)
            print(result.stdout[-2000:],flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)


if __name__=='__main__':main()
