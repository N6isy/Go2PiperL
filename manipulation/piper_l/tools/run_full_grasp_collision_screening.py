#!/usr/bin/env python3
"""Launch isolated ROS/MoveIt full-grasp collision diagnostic. No CAN/SDK."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--proposal',required=True,type=Path)
    ap.add_argument('--object-report',required=True,type=Path)
    ap.add_argument('--camera-profile',required=True,type=Path)
    ap.add_argument('--output',required=True,type=Path)
    a=ap.parse_args()
    prop, obj, cam = [p.resolve(strict=True) for p in (a.proposal,a.object_report,a.camera_profile)]
    out = a.output.resolve()
    if out.exists(): raise FileExistsError(out)
    if not out.parent.is_dir(): raise FileNotFoundError('output parent directory missing')
    logpath=out.with_suffix('.planner.log')
    if logpath.exists(): raise FileExistsError(logpath)
    profile=json.loads(cam.read_text(encoding='utf-8'))
    if not profile.get('boxes') or not profile.get('meshes'):
        raise ValueError('both padded camera housing and mount mesh required')
    for mesh in profile['meshes']:
        if not Path(mesh['mesh_file']).is_file():raise FileNotFoundError(mesh['mesh_file'])
    env=dict(os.environ, ROS_DOMAIN_ID='51', ROS_LOCALHOST_ONLY='1')
    launch=['bash',str(ROOT/'run_moveit_offline.sh'),
            'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),
            'camera_profile:='+str(cam)]
    proc=None
    with logpath.open('x',encoding='utf-8') as log:
        try:
            proc=subprocess.Popen(launch,cwd=ROOT,env=env,
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            cmd=['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; exec /usr/bin/python3 "$@"',
                'offline-grasp-screening',str(ROOT/'tools/check_full_grasp_moveit.py'),
                '--proposal',str(prop),'--object-report',str(obj),'--camera-profile',str(cam)]
            result=subprocess.run(cmd,cwd=ROOT,env=env,capture_output=True,text=True,
                                  timeout=180,check=False)
            if result.returncode:
                raise RuntimeError('MoveIt full-grasp screening failed: '+result.stdout+'\n'+result.stderr)
            lines=[x for x in result.stdout.splitlines() if x.strip()]
            if not lines:raise RuntimeError('no checker output')
            report=json.loads(lines[-1])
            if (report.get('status')!='BLOCKED_FOR_HARDWARE'
                or report.get('purpose')!='FULL_GRASP_PHASE_AWARE_OFFLINE_SCREENING'
                or report.get('hardware_execution_permitted') is not False):
                raise RuntimeError('unexpected report authority')
            with out.open('x',encoding='utf-8') as f:
                json.dump(report,f,ensure_ascii=False,indent=2);f.write('\n')
            summary=dict(status=report['status'],output=str(out),
                         stages=[dict(phase=s['phase'],points=s['points'],invalid=s['invalid_states'],
                                      geometry=s['geometry_check']) for s in report['stages']],
                         blockers=report['blockers'], hardware_control_sent=False)
            print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)
        finally:
            if proc is not None and proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try:proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=3)

if __name__=='__main__':main()
