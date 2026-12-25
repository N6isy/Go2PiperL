#!/usr/bin/env python3
"""Portable Python3.8+ deployment probe. No SDK/device construction or setters."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import platform
import socket
import subprocess
import sys
import time


def run(args):
    try:
        r=subprocess.run(args,capture_output=True,text=True,timeout=10)
        return dict(code=r.returncode,stdout=r.stdout[:16000],stderr=r.stderr[:1000])
    except (OSError,subprocess.SubprocessError) as e:return dict(code=2,error=str(e))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--repo',required=True)
    p.add_argument('--sdk-python');p.add_argument('--vision-python')
    p.add_argument('--camera-serial')
    p.add_argument('--stream-profile')
    a=p.parse_args();repo=Path(a.repo);arm=repo/'manipulation/piper_l'
    routing=Path('/opt/go2-wireless/routing.json')
    names=['config/tcp_nominal_stock.json','config/grasp_sensor_calibration.json',
           'config/hand_eye_20261024.json','config/side_observation.json','config/fixed_carry.json',
           'config/d1_model_profiles.json','config/piper_l_finetune_overrides.json']
    report=dict(hostname=socket.gethostname(),machine=platform.machine(),python=sys.version,
        wall_s=time.time(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
        arm_root=str(arm),arm_deployed=arm.is_dir(),preserved_sha256={
            n:hashlib.sha256((arm/n).read_bytes()).hexdigest()for n in names if (arm/n).is_file()},
        routing=json.loads(routing.read_text())if routing.is_file()else None,
        interfaces=run(['ip','-j','-details','link','show']),addresses=run(['ip','-j','address','show']),
        services=run(['systemctl','show','go2-wireless-ccm.service','go2-wireless-link.service',
            'go2-wireless-board-routing.service','go2-wireless-discovery.service','--property=Id,ActiveState,SubState']),
        time_sync=run(['timedatectl','show','--property=NTPSynchronized']),
        listeners=run(['ss','-lntp']),modules={m:importlib.util.find_spec(m)is not None for m in
            ['can','pyAgxArm','numpy','scipy','cv2','pyrealsense2','torch','ultralytics']},
        ros_setups={n:Path(n).is_file()for n in ['/opt/ros/humble/setup.bash','/opt/ros/foxy/setup.bash']},
        motion_commands_sent=False,configuration_changed=False)
    report['role_modules']={}
    for role,python,names in [('sdk',a.sdk_python,['can','pyAgxArm']),('vision',a.vision_python,['numpy','scipy','cv2','pyrealsense2','torch','ultralytics'])]:
        if python:
            r=run([python,'-c','import importlib.util,json; print(json.dumps({n:importlib.util.find_spec(n)is not None for n in '+repr(names)+'}))'])
            report['role_modules'][role]=json.loads(r['stdout'])if r['code']==0 else dict(environment_available=False)
    if a.camera_serial and a.vision_python:
        r=run([a.vision_python,str(arm/'tools/probe_wrist_camera.py'),'--serial',a.camera_serial]+(['--stream-profile',str(arm/a.stream_profile)]if a.stream_profile else []))
        report['wrist_capability']=json.loads(r['stdout'])if r['code']==0 else dict(ready=False,error=r.get('stderr')or r.get('error'))
    print(json.dumps(report,ensure_ascii=False))


if __name__=='__main__':main()
