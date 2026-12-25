#!/usr/bin/env python3
"""PiPER-L Go2 project entry. No motion by default; no old D1 task launcher."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import threading
import time

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.go2_runtime import load,endpoint,ssh,remote_command,worker_argv,cyclone_xml,child_command,preserved_hashes,algorithm_hashes,require_mount,require_diagnostic_route,clock_alignment
from piper_l_task.stationary_installation import require_stationary_scene


def call(argv,*,timeout=30):
    r=subprocess.run(argv,capture_output=True,text=True,timeout=timeout)
    return dict(code=r.returncode,stdout=r.stdout,stderr=r.stderr)


def require_ok(result,label):
    if result['code']:raise RuntimeError(label+'失败：'+result.get('stderr','')+result.get('stdout',''))
    return result


def probe(c,link,*,recovery=False):
    # Bootstrap source is sent on the command line, not installed. It remains
    # usable before the PiPER directory exists on the board.
    source=(ROOT/'tools/go2_readonly_probe.py').read_text()
    wall_before=time.time();mono_before=time.monotonic()
    result=call(remote_command(c,link,[c['board_system_python'],'-c',source,'--repo',c['board_repo']]))
    wall_after=time.time();elapsed=time.monotonic()-mono_before
    if result['code']:return dict(reachable=False,error=result['stderr'],motion_commands_sent=False)
    record=json.loads(result['stdout']);record['reachable']=True
    record['clock_alignment']=clock_alignment(record['wall_s'],wall_before,wall_after,elapsed)
    if c.get('board_runtime',{}).get('kind')=='docker':
        args=[c['board_system_python'],'-c',source,'--repo',c['board_repo'],'--sdk-python',c['board_sdk_python']]
        if not recovery:args+=['--vision-python',c['board_vision_python'],'--camera-serial',c['wrist_serial'],'--stream-profile',c['wrist_stream_profile']]
        worker=call(remote_command(c,link,worker_argv(c,args)))
        record['worker']=json.loads(worker['stdout'])if worker['code']==0 else dict(available=False,error=worker['stderr'])
        if worker['code']==0:
            # Docker shares the host clock; a worker has no systemd D-Bus.
            record['worker']['time_sync']={**record.get('time_sync',{}),'source':'board_host_shared_clock'}
            record['worker']['clock_alignment']=record['clock_alignment']
    return record


def local_network(c):
    r=c['routing'];addresses=call(['ip','-j','address','show','dev',r['laptop_interface']])
    ips=[a['local']for i in json.loads(addresses['stdout']or '[]')for a in i.get('addr_info',[])if a.get('family')=='inet']
    installed=Path(c['laptop_installed_routing'])
    return dict(actual_ipv4=ips,configured_ipv4=r['laptop_ip'],
        address_matches=ips==[r['laptop_ip']],installed_routing=json.loads(installed.read_text())if installed.is_file()else None)


def board_entry(c,link,command,*args,tty=False):
    arm=Path(c['board_repo'])/'manipulation/piper_l'
    argv=[c['board_system_python'],arm/'tools/run_go2_board.py','--config',arm/'config/go2_runtime.json',command,*args]
    return remote_command(c,link,worker_argv(c,argv,stdin=command in ('run','recover'),tty=tty),tty=tty)


def requirements(c,record,*,recovery=False):
    issues=[]
    if not record.get('reachable'):return ['板端不可达，尚未核实部署']
    if c.get('board_runtime',{}).get('hardware_access_ready') is False:
        issues.append('PiPER容器仍为离线隔离部署；主机网络/USB访问尚未配置，不启动硬件准备')
    if 'worker'in record:
        worker=record['worker']
        if worker.get('available')is False:return ['指定PiPER运行容器不可用，不自动创建/拉取或启动D1']
        record=worker
    if not record.get('arm_deployed'):issues.append('板端尚未部署PiPER-L模块；不覆盖旧D1仓库')
    if not recovery and record.get('wrist_capability',{}).get('ready')is False:
        issues.append(record['wrist_capability'].get('error')or '腕相机能力检查未通过')
    selected=dict(record.get('modules',{}))
    if record.get('role_modules'):
        roles=record['role_modules']
        selected={name:found for role,values in roles.items()if not recovery or role=='sdk'for name,found in values.items()}
        selected.update({n:record['modules'].get(n,False)for n in (('numpy','scipy')if recovery else ('numpy','scipy','cv2'))})
    elif recovery:
        selected={n:record.get('modules',{}).get(n,False)for n in ('can','pyAgxArm','numpy','scipy')}
    for name,found in selected.items():
        if not found:issues.append('当前板端Python缺少 '+name+'（不自动安装）')
    if not record.get('ros_setups',{}).get('/opt/ros/humble/setup.bash'):issues.append('当前板端执行环境缺少Humble；Foxy不能替代现有规划环境')
    if record.get('time_sync',{}).get('stdout','').strip()!='NTPSynchronized=yes'and not record.get('clock_alignment',{}).get('verified'):
        issues.append('板端系统时钟未同步，SSH往返测得的时钟差也未通过；请运行 bash run_go2_host_prepare.sh')
    expected=preserved_hashes()
    if record.get('arm_deployed'):
        for name,digest in expected.items():
            if record.get('preserved_sha256',{}).get(name)!=digest:issues.append('板端PiPER配置缺失或与本工作区不一致：'+name)
    return issues


def readiness(c,link,*,recovery=False):
    board=probe(c,link,recovery=recovery);local=local_network(c)
    issues=requirements(c,board,recovery=recovery)
    if link=='wireless'and(not local['address_matches']or local['installed_routing']!=c['routing']or board.get('routing')!=c['routing']):
        issues.append('两端已安装路由配置/实际IPv4未对齐；不能只改SSH地址')
    return dict(board=board,local=local,issues=issues,motion_commands_sent=False)


def start_tunnel(c,link,out):
    from run_go2_board import Owner
    owner=Owner({**c,'board_state':str(ROOT/'output/go2_runtime/processes')})
    args=ssh(c,link)
    host=args.pop()
    args+=['-N','-o','ExitOnForwardFailure=yes',
        '-L',f"127.0.0.1:{c['laptop_wrist_port']}:127.0.0.1:{c['wrist_port']}",
        '-L',f"127.0.0.1:{c['laptop_monitor_port']}:127.0.0.1:{c['monitor_port']}",host]
    try:
        owner.start('camera_tunnel',args)
    except RuntimeError as exc:
        if '已有实例参数不同' in str(exc):
            owner.stop('camera_tunnel')
            owner.start('camera_tunnel',args)
        else:
            raise
    time.sleep(.25)
    if not __import__('run_go2_board').alive(owner.get('camera_tunnel')):raise RuntimeError('相机SSH隧道未就绪；不接管已有端口')
    return owner


def _fast_prepare_healthy(c):
    """Verify existing camera SSH tunnel and live wrist/monitor endpoints before reusing."""
    import urllib.request
    from run_go2_board import Owner, alive
    owner=Owner({**c,'board_state':str(ROOT/'output/go2_runtime/processes')})
    if not alive(owner.get('camera_tunnel')):
        return False
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{c['laptop_wrist_port']}/api/status",timeout=.8) as rw:
            wrist=json.load(rw)
        with urllib.request.urlopen(f"http://127.0.0.1:{c['laptop_monitor_port']}/api/state",timeout=.8) as rm:
            mon=json.load(rm)
        return bool(
            wrist and wrist.get('error') is None
            and wrist.get('frame_age_s') is not None and 0<=wrist['frame_age_s']<.5
            and mon and mon.get('actuator_control') is False
            and mon.get('can',{}).get('connected') is True
            and mon.get('vision',{}).get('error') is None
        )
    except Exception:
        return False


def _fast_readiness_cache_path():
    return ROOT / 'output/go2_runtime/.fast_readiness_cache.json'


def _load_fast_readiness_cache(c, link, *, max_age_s=1800.0):
    """在 --fast-prepare 模式下，若本地 7 个哈希锁未变、网络接口匹配且 30 分钟内刚过完整 readiness，返回热缓存省去 2 次串行 SSH 探针。"""
    p = _fast_readiness_cache_path()
    if not p.is_file():
        return None
    try:
        doc = json.loads(p.read_text(encoding='utf-8'))
        age = time.time() - float(doc.get('wall_s', 0.0))
        if not (0.0 <= age <= max_age_s):
            return None
        if doc.get('link') != link or doc.get('endpoint') != endpoint(c, link):
            return None
        if doc.get('preserved_sha256') != preserved_hashes():
            return None
        local = local_network(c)
        if link == 'wireless' and (not local['address_matches'] or local['installed_routing'] != c['routing']):
            return None
        return dict(cached=True, age_s=round(age, 1), issues=[], local=local, motion_commands_sent=False)
    except Exception:
        return None


def _save_fast_readiness_cache(c, link):
    try:
        p = _fast_readiness_cache_path()
        p.parent.mkdir(parents=True, exist_ok=True)
        payload = dict(
            wall_s=time.time(),
            link=link,
            endpoint=endpoint(c, link),
            preserved_sha256=preserved_hashes(),
        )
        tmp = p.with_name(f'.{p.name}.{os.getpid()}.tmp')
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        os.replace(tmp, p)
    except Exception:
        pass


def prepare(c,link,out,*,recovery=False,fast_prepare=False):
    reused_hot=bool(fast_prepare and not recovery and _fast_prepare_healthy(c))
    cached_ready=_load_fast_readiness_cache(c,link) if reused_hot else None
    if cached_ready is not None:
        before=cached_ready
        (out/'readiness.json').write_text(json.dumps(before,ensure_ascii=False,indent=2)+'\n')
    else:
        before=readiness(c,link,recovery=recovery);(out/'readiness.json').write_text(json.dumps(before,ensure_ascii=False,indent=2)+'\n')
        if before['issues']:raise RuntimeError('；'.join(before['issues']))
        if not recovery:
            _save_fast_readiness_cache(c,link)
    if not reused_hot:
        if link=='wireless':
            require_ok(call(['bash',str(ROOT.parents[1]/'integration/run_wireless_ready.sh'),'prepare',
                '--board-host',endpoint(c,link),'--host-key-alias',c['host_key_alias']],timeout=45),'无线准备')
        if not recovery:
            require_ok(call(board_entry(c,link,'prepare'),timeout=60),'板端只读运行环境准备')
            start_tunnel(c,link,out)
    uri=out/'cyclonedds.xml'
    _mb_env=__import__('os').environ.get('GO2_MOTION_BACKEND','').strip().lower()
    _rl_sf_probe=Path(__import__('os').environ.get('GO2_RL_BRIDGE_STATE_FILE','/tmp/go2_rl_bridge_state.json'))
    _rl_auto=False
    if _mb_env=='' and _rl_sf_probe.is_file():
        try:
            _rst=json.loads(_rl_sf_probe.read_text(encoding='utf-8'))
            _rl_auto=bool(_rst.get('tel_fresh')) and (0.0<=time.time()-float(_rst.get('wall_ts',0.0))<=1.5)
        except Exception:
            _rl_auto=False
    _rl_backend=(_mb_env=='rl') or _rl_auto
    obs_args=['/usr/bin/python3',str(ROOT/'tools/go2_runtime_observer.py'),
        '--output',str(out/'base_status.json')]
    if _rl_backend:
        _rl_env=['/usr/bin/env','GO2_MOTION_BACKEND=rl']
        _rl_sf=__import__('os').environ.get('GO2_RL_BRIDGE_STATE_FILE')
        if _rl_sf:
            _rl_env.append(f'GO2_RL_BRIDGE_STATE_FILE={_rl_sf}')
        obs_args=_rl_env+obs_args
    if fast_prepare and not recovery:
        obs_args+=['--seconds','5.0' if _rl_backend else '2.0','--min-steady','0.85']
    else:
        obs_args+=['--seconds','7.5' if _rl_backend else '3']
    if _rl_backend:
        _local_xml=ROOT.parents[1]/'integration/config/cyclonedds_local_lo.xml'
        if _local_xml.is_file():
            _rl_dom=__import__('os').environ.get('GO2_RL_LOCAL_DOMAIN_ID','10').strip() or '10'
            _rl_c={**c,'ros_domain':int(_rl_dom),'routing':{**c['routing'],'laptop_interface':'lo'},'wired_laptop_interface':'lo'}
            observer=child_command(_rl_c,link,_local_xml.as_uri(),obs_args)
        else:
            observer=child_command(c,link,uri.as_uri(),obs_args)
    else:
        observer=child_command(c,link,uri.as_uri(),obs_args)
    require_ok(call(observer,timeout=18 if _rl_backend else 10),'Go2状态/定位只读观察')
    state=json.loads((out/'base_status.json').read_text())
    if recovery:
        print('恢复通信准备完成：已检查部署、时钟及Go2状态；不启动或要求实时相机，尚未发送机械臂控制。')
        return
    print('Go2状态新鲜：'+str(state['sport_fresh'])+'；定位话题新鲜：'+str(state['localization_fresh'])+'（不等于定位精度验收）')
    if state['sport_fresh']:
        print('项目准备完成：相机/监视及Go2状态已连接；机械臂未使能、未归位，Go2未运动。')
    else:
        print('[运动阻断] 相机/监视已连接，但未收到新鲜Go2状态；请检查无线转发，暂不能启动抓取。')
    print(f"腕相机：http://127.0.0.1:{c['laptop_wrist_port']}  监视：http://127.0.0.1:{c['laptop_monitor_port']}")


def execute(c,link,out,a):
    if not a.execute or a.confirm!='ATTENDED_GO2_PIPER':raise ValueError('执行须明确 --execute --confirm ATTENDED_GO2_PIPER')
    mount=require_stationary_scene(c)
    # Completed-cycle/three-round acceptance is an output of testing, not a
    # circular prerequisite for the first attended stationary desktop cycle.
    # Every motion still uses board-local feedback and fresh full-path checks.
    if a.command in ('recover','park'):
        prepare(c,link,out,recovery=True)
        from go2_runtime_observer import lease_ready
        state=json.loads((out/'base_status.json').read_text())
        allowed_modes=(mount['base_mode'],1)
        if not lease_ready(state,time.monotonic(),allowed_modes,max_age_s=1.5):
            sport=state.get('sport',{})
            raise ValueError('Go2静止检查未通过：'+json.dumps(dict(mode=sport.get('mode'),
                expected_mode=list(allowed_modes),error_code=sport.get('error_code'),
                velocity=sport.get('velocity'),yaw_speed=sport.get('yaw_speed'),
                feedback_fresh=state.get('sport_fresh'),steady_s=state.get('steady_s')),
                ensure_ascii=False)+'；未启动机械臂'+('关机收纳' if a.command=='park' else '恢复'))
        # Preserve the original attended recovery/TTY requirements. No fake
        # support answers and no automatic resets/retries on communication loss.
        return subprocess.call(board_entry(c,link,a.command,'--confirm',a.confirm,tty=sys.stdin.isatty()))
    fast_prep=bool(getattr(a,'fast_prepare',False))
    prepare(c,link,out,fast_prepare=fast_prep)
    from go2_runtime_observer import lease_ready
    # One-time preflight remains mandatory. No continuous Go2 DDS watcher runs
    # during an attended stationary arm task; it previously withdrew the board
    # operator lease on a transient >500 ms state/topic/host scheduling gap.
    # Physical Go2 motion AFTER this point cannot be detected by this host gate.
    state=json.loads((out/'base_status.json').read_text())
    if not lease_ready(state,time.monotonic(),mount['base_mode'],min_steady_s=0.8 if fast_prep else 2.0,max_age_s=1.5):
        raise RuntimeError('Go2启动前状态或静止检查未通过；未发送机械臂任务')
    extra=['--sdk-checked-waypoints'] if a.sdk_checked_waypoints else []
    if getattr(a,'grasp_backend','legacy')!='legacy':
        extra+=['--grasp-backend',a.grasp_backend]
    if getattr(a,'hover_only',False):
        extra+=['--hover-only']
    if getattr(a,'grasp_mode','legacy_class')!='legacy_class':
        extra+=['--grasp-mode',a.grasp_mode]
    if getattr(a,'vision_backend','local_trt')!='local_trt':
        extra+=['--vision-backend',a.vision_backend]
    if getattr(a,'vision_url',None):
        extra+=['--vision-url',a.vision_url]
    if getattr(a,'target_prompt',None):
        extra+=['--target-prompt',a.target_prompt]
    cmd=board_entry(c,link,'run','--object',a.object,'--side',a.side,'--confirm',a.confirm,*extra)
    from piper_l_task.task_progress import AppendedLines, progress_line
    host_progress = AppendedLines(out/'board_task.log')
    with (out/'board_task.log').open('w')as log:
        process=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT,text=True)
        try:
            while process.poll()is None:
                for line in host_progress.drain():
                    if progress_line(line):print(line,flush=True)
                # Operator/SSH lease is independent of Go2's ROS/DDS telemetry.
                # Board-local watchdogs still abort on operator-channel loss.
                process.stdin.write('PIPER_TASK_LEASE_V1\n');process.stdin.flush();time.sleep(.25)
        except (KeyboardInterrupt,BrokenPipeError,RuntimeError)as exc:
            # Closing only the lease channel requests the board-local existing
            # abort path. Do not kill a remote controller to make SSH exit.
            if process.stdin:process.stdin.close()
            try:process.wait(timeout=20)
            except subprocess.TimeoutExpired:raise RuntimeError('板端退出未确认，保留现场并检查状态；不强杀或重试')
            if isinstance(exc,RuntimeError):raise
            return 2
        finally:
            if process.stdin and not process.stdin.closed:process.stdin.close()
        for line in host_progress.drain():
            if progress_line(line):print(line,flush=True)
        return process.wait()


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--config',type=Path,default=ROOT/'config/go2_runtime.json')
    p.add_argument('command',choices=('plan','status','prepare','start','stop','recover','park','diagnose'))
    p.add_argument('--transport',choices=('wireless','wired'),default='wireless')
    p.add_argument('--object',type=str,default='yellow_cube')
    p.add_argument('--side',choices=('left','right','front'),default='left')
    p.add_argument('--seconds',type=int,default=15);p.add_argument('--execute',action='store_true');p.add_argument('--confirm',default='')
    p.add_argument('--sdk-checked-waypoints',action='store_true',
                   help='experimental path-preserving SDK executor; requires separate on-robot acceptance')
    p.add_argument('--fast-prepare',action='store_true',
                   help='reuse verified active camera/monitor tunnel when healthy, falling back to full prepare otherwise')
    p.add_argument('--grasp-backend',choices=('legacy','grasp6dof'),default='legacy',
                   help='grasp planner backend (default legacy 17-step; grasp6dof uses on-board single-shot 6-DoF pointcloud)')
    p.add_argument('--grasp-mode',choices=('legacy_class','auto_geometry'),default='legacy_class',
                   help='grasp6dof routing mode (legacy_class or auto_geometry)')
    p.add_argument('--vision-backend',choices=('local_trt','dev_yoloe'),default='local_trt',
                   help='grasp6dof vision backend (local_trt 18870 or dev_yoloe HTTP)')
    p.add_argument('--vision-url',type=str,default=None,help='dev_yoloe /infer_wrist URL')
    p.add_argument('--target-prompt',type=str,default=None,help='dev_yoloe target prompt label')
    p.add_argument('--hover-only',action='store_true',
                   help='grasp6dof only: descend to 8cm pregrasp hover and retreat without contact')
    p.add_argument('--json',action='store_true',help='终端显示完整只读报告；默认只显示摘要，完整证据始终保存')
    a=p.parse_args(argv)
    if a.grasp_backend=='legacy' and a.object not in ('yellow_cube','zucchini','bowl'):
        p.error(f"argument --object: invalid choice: {a.object!r} (choose from 'yellow_cube', 'zucchini', 'bowl')")
    if not a.execute or a.command not in ('start', 'recover', 'park'):
        return run_command(a,p)
    started=time.monotonic()
    try:
        return run_command(a,p)
    finally:
        elapsed=time.monotonic()-started
        minutes,seconds=divmod(round(elapsed,1),60)
        print(f'[总用时] {int(minutes)}分{seconds:04.1f}秒',flush=True)


def run_command(a,p):
    c=load(a.config);link=a.transport
    if not 5<=a.seconds<=60:p.error('--seconds must be5..60')
    if a.execute and a.command not in ('start','recover','park'):p.error('--execute only for start/recover/park')
    if a.sdk_checked_waypoints and a.command!='start':
        p.error('--sdk-checked-waypoints is only valid for start')
    out=ROOT/'output/go2_runtime'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');out.mkdir(parents=True)
    uri=out/'cyclonedds.xml';uri.write_text(cyclone_xml(c,link))
    plan=dict(board=endpoint(c,link),execution_location=c['execution_location'],transport=link,
        wrist_camera_host=endpoint(c,link).split('@')[-1],front_camera_host=endpoint(c,link).split('@')[-1],
        front_port=c['front_port'],dds_uri=uri.as_uri(),preserved_sha256=preserved_hashes(),
        algorithm_sha256=algorithm_hashes(),native_backend_default_enabled=False,
        stages=['通信准备','腕相机/前相机','定位状态只读核对','PiPER依赖与CAN状态','显式授权后的PiPER任务'],
        walking_started=False,wireless_three_rounds_verified=False)
    (out/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    print('本次日志：'+str(out),flush=True)
    try:
        if a.command=='plan':
            shown=dict(plan)
            if not a.json:shown['algorithm_sha256']=dict(file_count=len(plan['algorithm_sha256']),note='当前完整源码摘要已保存到plan.json；包括今日原生SDK接入与限位检查')
            print(json.dumps(shown,ensure_ascii=False,indent=2));return 0
        if a.command=='status':
            report=readiness(c,link);(out/'readiness.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            if a.json:print(json.dumps(report,ensure_ascii=False,indent=2))
            else:
                b=report['board'];n=report['local']
                print('板端：'+endpoint(c,link)+'｜可达：'+str(b.get('reachable',False)))
                print('电脑IPv4：'+','.join(n['actual_ipv4'])+'｜两端路由配置一致：'+str(n['installed_routing']==c['routing']and b.get('routing')==c['routing']))
                print('PiPER部署：'+str(b.get('arm_deployed',False))+'｜原生完整抓取：未启用｜无线三轮：未验收')
                for issue in report['issues']:print('[待完成] '+issue)
                print('完整只读证据：'+str(out/'readiness.json'))
            return 2 if report['issues']else 0
        if a.command in ('prepare','start')and not a.execute:prepare(c,link,out,fast_prepare=getattr(a,'fast_prepare',False));return 0
        if a.command in ('start','recover','park'):return execute(c,link,out,a)
        if a.command=='stop':
            require_ok(call(board_entry(c,link,'stop'),timeout=25),'板端停止确认')
            from run_go2_board import Owner
            Owner({**c,'board_state':str(ROOT/'output/go2_runtime/processes')}).stop('camera_tunnel')
            print('已请求停止项目自有任务/相机，通信服务保留；原执行器中断处理可能撤去保持力，不自动恢复。');return 0
        interfaces=require_ok(call(['ip','-j','address','show']),'接口只读查询')
        routes=require_ok(call(['ip','-j','route','get',c['routing']['internal_peers'][0]]),'路由只读查询')
        require_diagnostic_route(c,link,json.loads(interfaces['stdout']),json.loads(routes['stdout']))
        cmd=child_command(c,link,uri.as_uri(),['/usr/bin/python3',
            str(ROOT.parents[1]/'integration/hardware/wifi/dds_sensor_probe.py'),'--seconds',str(a.seconds)])
        report=call(cmd,timeout=a.seconds+20)
        report.update(transport=link,probe_sha256=__import__('hashlib').sha256((ROOT.parents[1]/'integration/hardware/wifi/dds_sensor_probe.py').read_bytes()).hexdigest(),
            motion_commands_sent=False,new_diagnostic_is_not_original_navigation_gate=True)
        (out/'sensor_diagnostic.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(report['stdout']);print(report['stderr'],file=sys.stderr)
        return report['code']
    except (OSError,ValueError,RuntimeError,subprocess.SubprocessError)as e:
        (out/'blocked.json').write_text(json.dumps(dict(reason=str(e),automatic_retry=False),ensure_ascii=False,indent=2)+'\n')
        print('未继续启动：'+str(e),file=sys.stderr);return 2


if __name__=='__main__':raise SystemExit(main())
