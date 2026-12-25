#!/usr/bin/env python3
"""On-board PiPER runtime owner. Preparation never enables or moves the arm.

Existing PiPER task runs locally with its original feedback/watchdogs. SSH
supplies a low-rate task lease, never CAN commands. No D1 launcher or poses.
"""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.go2_runtime import load
from piper_l_task.stationary_installation import require_stationary_scene as require_mount


def identity(pid):
    try:
        fields=Path('/proc',str(pid),'stat').read_text().rsplit(')',1)[1].split()
        if fields[0]=='Z':return None
        return dict(pid=pid,group=int(fields[2]),start=fields[19])
    except (OSError,ValueError,IndexError):return None


def alive(record):
    return bool(record and identity(record['pid'])==record and record['group']==record['pid'])


class Owner:
    def __init__(self,c):
        self.c=c;self.state=Path(c['board_state']);self.state.mkdir(parents=True,exist_ok=True)
        self.children={}

    def get(self,name):
        p=self.state/(name+'.json')
        return json.loads(p.read_text())if p.is_file()else None

    def start(self,name,argv,env=None,*,reuse=True):
        lock=(self.state/'spawn.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX)
        previous=self.get(name)
        command_hash=hashlib.sha256(json.dumps(argv).encode()).hexdigest()
        command_file=self.state/(name+'.command.json')
        if alive(previous):
            if not reuse:raise RuntimeError(name+'已有实例，不重复启动')
            if not command_file.is_file()or json.loads(command_file.read_text()).get('sha256')!=command_hash:
                raise RuntimeError(name+'已有实例参数不同，先检查/停止本项目旧实例；不自动接管')
            return previous
        with (self.state/(name+'.log')).open('ab') as log:
            p=subprocess.Popen(argv,cwd=ROOT,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                start_new_session=True,env=env)
        record=identity(p.pid)
        if not record or record['group']!=p.pid:raise RuntimeError('cannot bind owned process identity')
        self.children[name]=p
        command_file.write_text(json.dumps(dict(sha256=command_hash))+'\n')
        (self.state/(name+'.json')).write_text(json.dumps(record)+'\n');return record

    def stop(self,name):
        record=self.get(name)
        if not alive(record):return
        os.killpg(record['pid'],signal.SIGINT)
        if name=='front_camera':
            # The reused C++ sender can be blocked in accept() with SA_RESTART.
            # Wake that camera-only listener after SIGINT so its loop observes
            # the stop flag; never send another signal to a robot executor.
            try:
                with socket.create_connection(('127.0.0.1',self.c['front_port']),timeout=.5):pass
            except OSError:pass
        until=time.monotonic()+15
        while alive(record)and time.monotonic()<until:time.sleep(.1)
        if alive(record):raise RuntimeError(name+'未退出：保留进程，不强杀控制器')


def board_env(c):
    env=dict(os.environ)
    for k in ('CYCLONEDDS_URI','FASTRTPS_DEFAULT_PROFILES_FILE'):env.pop(k,None)
    env.update(ROS_DOMAIN_ID=str(c['planner_domain']),ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    env.update(OMP_NUM_THREADS='2',MKL_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1')
    return env


def sdk_site(c):
    code='import importlib.util; s=importlib.util.find_spec("pyAgxArm"); assert s is not None,"pyAgxArm缺失，不自动安装"; from pathlib import Path; print(Path(s.origin).parent.parent)'
    r=subprocess.run([c['board_sdk_python'],'-c',code],capture_output=True,text=True,timeout=10)
    if r.returncode:raise RuntimeError(r.stderr.strip())
    return r.stdout.strip()


def desktop(c,command,args=()):
    return [c['board_system_python'],str(ROOT/'tools/run_desktop_task.py'),
        '--sdk-python',c['board_sdk_python'],'--sdk-site',sdk_site(c),
        '--vision-python',c['board_vision_python'],'--camera-profile',str(ROOT/c['camera_profile']),command,*args]


def wrist_status(c):
    try:
        with urllib.request.urlopen('http://127.0.0.1:'+str(c['wrist_port'])+'/api/status',timeout=.5)as f:return json.load(f)
    except (OSError,ValueError):return None


def prepare(c,owner):
    site=sdk_site(c)  # Verify an existing SDK; no installation or device setters.
    status=wrist_status(c)
    if status is not None and not alive(owner.get('camera')):
        raise RuntimeError('8766已有未托管服务：须核实相机身份，不自动接管或强杀')
    # Host-side readiness() has already checked the wrist serial and profiles.
    # Do not enumerate all RealSense devices a second time with the front stream open.
    # The actual wrist stream and fresh frame are the runtime acceptance test.
    if status is None:
        owner.start('camera',[c['board_vision_python'],str(ROOT/'tools/run_calibration_viewer.py'),
            '--serial',c['wrist_serial'],'--stream-profile',str(ROOT/c['wrist_stream_profile']),'--mode','tabletop','--port',str(c['wrist_port'])],board_env(c))
    until=time.monotonic()+15
    while time.monotonic()<until:
        status=wrist_status(c)
        if status and status.get('error')is None and status.get('frame_age_s',99)is not None and status['frame_age_s']<.5:break
        time.sleep(.2)
    else:raise RuntimeError('腕相机未就绪：'+str((status or {}).get('error')or '未收到新鲜帧')+'；不启动机械臂任务')
    # Bring up the head stream only after the wrist stream is producing fresh frames.
    # Existing head process must be stopped by the operator before validating a
    # reordered cold start; never take over/kill a running camera implicitly.
    owner.start('front_camera',['bash',c['front_streamer']],board_env(c))
    time.sleep(.3)
    if not alive(owner.get('front_camera')):raise RuntimeError('前相机启动失败；检查front_camera.log')
    owner.start('monitor',[c['board_vision_python'],str(ROOT/'tools/run_grasp_monitor.py'),'--sdk-site',site,'--raw-preview'],board_env(c))
    # A successful spawn is insufficient: both cameras can fail after startup.
    # Require a short continuous read-only observation after all children exist.
    stable_since=None;last_error='等待相机和监视输出'
    deadline=time.monotonic()+12
    while time.monotonic()<deadline:
        camera=wrist_status(c)
        try:
            with urllib.request.urlopen('http://127.0.0.1:'+str(c['monitor_port'])+'/api/state',timeout=1)as response:monitor=json.load(response)
            good=(camera and camera.get('error')is None and camera.get('frame_age_s')is not None
                and camera['frame_age_s']<.5 and monitor.get('actuator_control')is False
                and monitor['can']['connected']and monitor['vision'].get('error')is None)
            last_error=str((camera or {}).get('error')or monitor['can'].get('fault')or monitor['vision'].get('error')or '相机或CAN数据不新鲜')
        except (OSError,ValueError,KeyError)as exc:good=False;last_error=str(exc)
        now=time.monotonic()
        if good:
            if stable_since is None:stable_since=now
            if now-stable_since>=3:break
        else:stable_since=None
        time.sleep(.25)
    else:raise RuntimeError('启动后持续采集/被动反馈未通过：'+last_error+'；未发送运动')
    print(json.dumps(dict(prepared=True,motion_commands_sent=False,arm_enabled_by_prepare=False)))


def run_task(c,owner,kind,object_name,side,confirmation,*,sdk_checked_waypoints=False,grasp_backend='legacy',hover_only=False,grasp_mode='legacy_class',vision_backend='local_trt',vision_url=None,target_prompt=None):
    if confirmation!='ATTENDED_GO2_PIPER':raise ValueError('explicit attended Go2/PiPER confirmation required')
    require_mount(c)
    if alive(owner.get('task')):raise RuntimeError('板端已有PiPER任务，不重复启动')
    args=['--execute','--confirm','ATTENDED_PIPER_L_DESKTOP']
    if kind=='run':args+=['--object',object_name,'--side',side,'--carry-only']
    if sdk_checked_waypoints and kind=='run':
        args+=['--motion-backend','sdk-checked-waypoints']
    if kind=='run' and grasp_backend!='legacy':
        args+=['--grasp-backend',grasp_backend]
    if kind=='run' and hover_only:
        args+=['--hover-only']
    if kind=='run' and grasp_mode!='legacy_class':
        args+=['--grasp-mode',grasp_mode]
    if kind=='run' and vision_backend!='local_trt':
        args+=['--vision-backend',vision_backend]
    if kind=='run' and vision_url:
        args+=['--vision-url',vision_url]
    if kind=='run' and target_prompt:
        args+=['--target-prompt',target_prompt]
    command=desktop(c,kind,args);env=board_env(c)
    from piper_l_task.cube_grasp import GO2_NORMAL_TRIAL_ENV, GO2_NORMAL_TRIAL, GO2_NORMAL_TRIAL_CLASSES
    env.pop(GO2_NORMAL_TRIAL_ENV, None)
    if kind=='run' and object_name in GO2_NORMAL_TRIAL_CLASSES and sdk_checked_waypoints:
        env[GO2_NORMAL_TRIAL_ENV]=GO2_NORMAL_TRIAL
    if kind in ('recover','park'):
        return subprocess.call(command,cwd=ROOT,env=env)
    # All task-level watchdogs stay on this board. The additional lease only
    # requests their existing graceful abort on loss of the remote operator.
    last=[time.monotonic()];closed=threading.Event()
    def receive():
        try:
            for line in sys.stdin:
                if line.strip()=='PIPER_TASK_LEASE_V1':last[0]=time.monotonic()
        finally:closed.set()
    threading.Thread(target=receive,daemon=True).start()
    from piper_l_task.task_progress import AppendedLines, progress_line
    progress = AppendedLines(owner.state/'task.log', skip_existing=True)
    record=owner.start('task',command,env,reuse=False);child=owner.children['task']
    interrupted=False
    def cancel(*_):
        nonlocal interrupted
        interrupted=True
    for sig in (signal.SIGHUP,signal.SIGINT,signal.SIGTERM):signal.signal(sig,cancel)
    while child.poll()is None:
        for line in progress.drain():
            if progress_line(line):print(line,flush=True)
        if interrupted or closed.is_set()or time.monotonic()-last[0]>c['lease_timeout_s']:
            print('操作通道中断：请求板端原执行器停止；不复位、不重试，保持力不能保证。',flush=True)
            owner.stop('task');return 2
        time.sleep(.1)
    for line in progress.drain():
        if progress_line(line):print(line,flush=True)
    # merely because the process vanished. The parent retrieves task logs.
    print(json.dumps(dict(task_exited=True,exit_code=child.returncode,physical_success_verified=False,
        log=str(owner.state/'task.log'))));return child.returncode


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,default=ROOT/'config/go2_runtime.json')
    p.add_argument('command',choices=('prepare','status','stop','run','recover','park'))
    p.add_argument('--object',type=str,default='yellow_cube')
    p.add_argument('--side',choices=('left','right','front'),default='left');p.add_argument('--confirm',default='')
    p.add_argument('--sdk-checked-waypoints',action='store_true',
                   help='experimental explicit SDK waypoint pilot; no automatic activation')
    p.add_argument('--grasp-backend',choices=('legacy','grasp6dof'),default='legacy')
    p.add_argument('--grasp-mode',choices=('legacy_class','auto_geometry'),default='legacy_class')
    p.add_argument('--vision-backend',choices=('local_trt','dev_yoloe'),default='local_trt')
    p.add_argument('--vision-url',type=str,default=None)
    p.add_argument('--target-prompt',type=str,default=None)
    p.add_argument('--hover-only',action='store_true')
    a=p.parse_args();c=load(a.config);owner=Owner(c)
    if a.grasp_backend=='legacy' and a.object not in ('yellow_cube','zucchini','bowl'):
        p.error(f"argument --object: invalid choice: {a.object!r} (choose from 'yellow_cube', 'zucchini', 'bowl')")
    if a.command=='status':
        print(json.dumps(dict(processes={n:dict(record=owner.get(n),alive=alive(owner.get(n)))for n in ('camera','front_camera','monitor','task')},
            wrist=wrist_status(c),motion_commands_sent=False)));return 0
    if a.command=='prepare':prepare(c,owner);return 0
    if a.command=='stop':
        owner.stop('task')  # Never kill camera/feedback underneath a live arm task.
        for name in ('monitor','camera','front_camera'):owner.stop(name)
        return 0
    return run_task(c,owner,a.command,a.object,a.side,a.confirm,
                    sdk_checked_waypoints=a.sdk_checked_waypoints,
                    grasp_backend=a.grasp_backend,
                    hover_only=a.hover_only,
                    grasp_mode=a.grasp_mode,
                    vision_backend=a.vision_backend,
                    vision_url=a.vision_url,
                    target_prompt=a.target_prompt)


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,RuntimeError,OSError,subprocess.SubprocessError)as e:
        print('板端PiPER未启动/已停止：'+str(e),file=sys.stderr);raise SystemExit(2)
