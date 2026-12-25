#!/usr/bin/env python3
"""Own isolated MoveIt lifetime for an empty ready return; no CAN/driver."""
import argparse,json,os,signal,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--scene',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--speed-percent',type=int,choices=(1,5),default=1);a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    d=json.loads(a.scene.read_text());camera=Path(d['camera_profile'])
    with a.output.with_suffix('.planner.log').open('x') as log:
        proc=subprocess.Popen(['bash',str(ROOT/'run_moveit_offline.sh'),
            'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),'camera_profile:='+str(camera)],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            r=subprocess.run(['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; exec /usr/bin/python3 "$@"',
                'empty-return-plan',str(ROOT/'tools/plan_return_ready.py'),'--scene',str(a.scene.resolve()),
                '--output',str(a.output.resolve()),'--speed-percent',str(a.speed_percent)],cwd=ROOT,capture_output=True,text=True,timeout=150)
            a.output.with_suffix('.client.log').write_text(r.stdout+r.stderr)
            if r.returncode:raise RuntimeError('empty return planning failed: '+r.stdout+r.stderr)
            print(r.stdout[-2000:],flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)


if __name__=='__main__':main()
