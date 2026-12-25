import copy
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest
from piper_l_task.go2_runtime import load,endpoint,ssh,worker_argv,cyclone_xml,child_command,require_mount,preserved_hashes,require_diagnostic_route

ROOT=Path(__file__).resolve().parents[1]


def test_clock_interval_refuses_stale_slow_and_jumping_samples():
    from piper_l_task.go2_runtime import clock_alignment
    assert clock_alignment(100.05,100.,100.1,.1)['verified']
    assert not clock_alignment(90.,100.,100.1,.1)['verified']
    assert not clock_alignment(101.,100.,102.,2.)['verified']
    assert not clock_alignment(100.05,100.,100.1,.5)['verified']
    assert not clock_alignment(float('nan'),100.,100.1,.1)['verified']


def test_usb2_advertised_formats_do_not_inherit_usb3_capture_permission():
    m=module('probe_wrist_camera')
    assert m.assess('wrist','3.2',[('color',1280,720,30,'bgr8'),('depth',848,480,30,'z16')])['ready']
    result=m.assess('wrist','2.1',[('color',1280,720,15,'bgr8'),('depth',848,480,10,'z16')])
    assert not result['ready']and len(result['missing_profiles'])==2
    stream=dict(color_width=640,color_height=480,depth_width=640,depth_height=480,fps=6)
    assert m.assess('wrist','2.1',[('color',640,480,6,'bgr8'),('depth',640,480,6,'z16')],stream)['ready']


def module(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/'tools'/f'{name}.py')
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m


@pytest.mark.parametrize('outcome',[0, 2, RuntimeError, KeyboardInterrupt])
def test_execute_reports_total_time_on_return_and_error(monkeypatch,capsys,outcome):
    m=module('run_go2_project')
    times=iter((10., 82.5))
    monkeypatch.setattr(m, 'time', SimpleNamespace(monotonic=lambda: next(times)))

    def run_command(args,parser):
        if isinstance(outcome,type):
            raise outcome()
        return outcome

    monkeypatch.setattr(m,'run_command',run_command)
    args=['start','--execute','--confirm','ATTENDED_GO2_PIPER']
    if isinstance(outcome,type):
        with pytest.raises(outcome):
            m.main(args)
    else:
        assert m.main(args)==outcome
    assert capsys.readouterr().out=='[总用时] 1分12.5秒\n'


def test_one_profile_supplies_ssh_cameras_and_dds_peer():
    c=load();c['routing']['board_wifi_ip']='192.168.123.119'
    assert endpoint(c,'wireless')=='lzq@192.168.123.119'
    assert '192.168.123.119:17400'in cyclone_xml(c,'wireless')
    assert '192.168.123.18'in endpoint(c,'wired')
    args=ssh(c,'wireless')
    assert 'StrictHostKeyChecking=yes'in args and 'HostKeyAlias=192.168.123.18'in args
    assert not any('StrictHostKeyChecking=no'in a for a in args)


def test_board_container_only_executes_explicit_existing_piper_runtime():
    c=load();c['board_runtime']=dict(kind='docker',container='piper-l-runtime')
    argv=worker_argv(c,['python3','worker.py'],stdin=True,tty=True)
    assert argv==['docker','exec','-i','-t','piper-l-runtime','python3','worker.py']
    assert not any(word in argv for word in ('run','pull','start','--privileged'))
    c['board_runtime']['container']=''
    with pytest.raises(ValueError,match='explicit'):worker_argv(c,['python3'])


def test_wired_comparison_cannot_silently_run_through_wireless_route():
    c=load();rows=[dict(ifname=c['wired_laptop_interface'],flags=['UP'],addr_info=[dict(family='inet')])]
    with pytest.raises(ValueError,match='不走所选'):
        require_diagnostic_route(c,'wired',rows,[dict(dev='wlp4s0',gateway='192.168.123.117')])
    with pytest.raises(ValueError,match='无线板端网关'):
        require_diagnostic_route(c,'wired',rows,[dict(dev=c['wired_laptop_interface'],gateway='192.168.123.117')])
    require_diagnostic_route(c,'wired',rows,[dict(dev=c['wired_laptop_interface'],gateway='192.168.123.18')])
    with pytest.raises(ValueError,match='未启用'):require_diagnostic_route(c,'wired',[],[])


def test_dds_is_applied_after_vendor_setup_and_planner_stays_isolated(tmp_path):
    c=load();setup=tmp_path/'vendor.sh'
    setup.write_text('export CYCLONEDDS_URI=wrong RMW_IMPLEMENTATION=wrong ROS_DOMAIN_ID=99\n')
    c['nav_setup']=str(setup)
    query=[sys.executable,'-c','import os,json; print(json.dumps({k:os.environ.get(k) for k in ["CYCLONEDDS_URI","RMW_IMPLEMENTATION","ROS_DOMAIN_ID","UNITREE_NET_IFACE"]}))']
    output=subprocess.check_output(child_command(c,'wireless','file:///tmp/reviewed.xml',query),text=True)
    env=json.loads(output)
    assert env==dict(CYCLONEDDS_URI='file:///tmp/reviewed.xml',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',ROS_DOMAIN_ID='0',UNITREE_NET_IFACE=c['routing']['laptop_interface'])
    plan=child_command(c,'wireless','file:///tmp/reviewed.xml',['true'],role='piper-plan')
    assert 'rmw_fastrtps_cpp'in plan[4] and 'ROS_LOCALHOST_ONLY=1'in plan[4]
    assert '51'in plan and 'unset CYCLONEDDS_URI'in plan[4]


def test_unqualified_go2_mount_cannot_inherit_desktop_or_D1_permission():
    c=load()
    with pytest.raises(ValueError,match='尚未验收'):require_mount(c)
    assert len(preserved_hashes())>=7
    assert all('d1_manipulation/config'not in n for n in preserved_hashes())


def test_missing_base_feedback_or_motion_withholds_task_lease():
    m=module('go2_runtime_observer')
    record=dict(observed_mono=10.,sport_fresh=True,steady_s=2.1,
        sport=dict(mode=7,error_code=0,velocity=[0.,0.,0.],yaw_speed=0.))
    assert m.lease_ready(record,10.1,7)
    assert m.lease_ready(record,10.1,(7,1))
    assert not m.lease_ready(record,11.,7)
    assert not m.lease_ready(record,10.1,1)
    standing=dict(observed_mono=10.,sport_fresh=True,steady_s=2.1,
        sport=dict(mode=1,error_code=0,velocity=[0.,0.,0.],yaw_speed=0.))
    assert m.lease_ready(standing,10.1,(7,1))
    assert not m.lease_ready(standing,10.1,7)
    record['sport']['velocity'][0]=.1
    assert not m.lease_ready(record,10.1,7)
    assert not m.lease_ready(record,10.1,(7,1))
    assert not m.lease_ready({},10.,7)


def test_board_dds_env_does_not_inherit_go2_cyclone(monkeypatch):
    m=module('run_go2_board');monkeypatch.setenv('CYCLONEDDS_URI','old')
    env=m.board_env(load())
    assert 'CYCLONEDDS_URI'not in env
    assert env['ROS_DOMAIN_ID']=='51'and env['RMW_IMPLEMENTATION']=='rmw_fastrtps_cpp'


def test_project_plan_does_not_connect_or_start_services(monkeypatch):
    m=module('run_go2_project');calls=[]
    monkeypatch.setattr(m,'call',lambda *a,**k:calls.append(a))
    assert m.main(['plan'])==0
    assert not calls


def test_real_start_fails_before_remote_access_for_unqualified_mount(monkeypatch):
    m=module('run_go2_project');calls=[]
    def missing(c):raise ValueError('missing installation scene')
    monkeypatch.setattr(m,'require_stationary_scene',missing)
    monkeypatch.setattr(m,'call',lambda *a,**k:calls.append(a))
    assert m.main(['start','--execute','--confirm','ATTENDED_GO2_PIPER'])==2
    assert not calls


def test_stationary_scene_covers_height_interval_and_binds_actual_planner_profile():
    from piper_l_task.stationary_installation import obstacles,require_stationary_scene
    c=load();scene=require_stationary_scene(c)
    assert scene['physical_cycle_verified']is False
    assert scene['base_obstacles'][0]['fixed_contacts']==['base_link']
    reference=json.loads((ROOT/scene['body_reference']).read_text())
    mount=json.loads((ROOT/scene['mount_input']).read_text())
    box=obstacles(reference,mount)[0];z=box['base_from_box'][2][3];half=box['dimensions_m'][2]/2
    assert z+half>=reference['body_bounds_go2_base_m']['max'][2]-reference['reference_plate_z_in_go2_base_m']-.012
    assert z-half<=reference['body_bounds_go2_base_m']['min'][2]-reference['reference_plate_z_in_go2_base_m']-.014


def test_lease_closed_requests_only_existing_local_task_abort(monkeypatch,tmp_path):
    m=module('run_go2_board');c=load();c['_root']=str(ROOT)
    monkeypatch.setattr(m,'require_mount',lambda c:None)
    monkeypatch.setattr(m,'desktop',lambda *a:['existing-piper-task'])
    monkeypatch.setattr(m.sys,'stdin',iter([]))
    monkeypatch.setattr(m.signal,'signal',lambda *a:None)
    stopped=[]
    child=SimpleNamespace(poll=lambda:None)
    owner=SimpleNamespace(state=tmp_path,get=lambda n:None,
        start=lambda *a,**kw:dict(pid=10),children={'task':child},stop=lambda n:stopped.append(n))
    assert m.run_task(c,owner,'run','yellow_cube','left','ATTENDED_GO2_PIPER')==2
    assert stopped==['task']


def test_readonly_requirements_report_undeployed_board_without_success_claim():
    m=module('run_go2_project')
    issues=m.requirements(load(),dict(reachable=True,arm_deployed=False,modules={'can':False},ros_setups={}))
    assert any('尚未部署'in s for s in issues)and any('can'in s for s in issues)


def test_recovery_requirements_do_not_depend_on_live_camera_or_detector():
    m=module('run_go2_project');c=load()
    record=dict(reachable=True,arm_deployed=True,preserved_sha256=preserved_hashes(),
        modules=dict(numpy=True,scipy=True,cv2=False),
        role_modules=dict(sdk=dict(can=True,pyAgxArm=True),vision=dict(torch=False)),
        wrist_capability=dict(ready=False,error='camera absent'),
        ros_setups={'/opt/ros/humble/setup.bash':True},clock_alignment=dict(verified=True))
    assert m.requirements(c,record,recovery=True)==[]
    assert m.requirements(c,record)


def test_recovery_preparation_never_starts_camera_or_full_task_prepare(tmp_path,monkeypatch):
    m=module('run_go2_project');c=load();seen=[]
    def ready(c,link,*,recovery=False):
        assert recovery;return dict(issues=[])
    monkeypatch.setattr(m,'readiness',ready)
    monkeypatch.setattr(m,'board_entry',lambda *a,**k:pytest.fail('camera preparation is unrelated to homing'))
    monkeypatch.setattr(m,'start_tunnel',lambda *a:pytest.fail('camera tunnel is unrelated to homing'))
    monkeypatch.setattr(m,'child_command',lambda c,link,uri,args:args)
    def call(args,**kw):
        seen.append(args)
        (tmp_path/'base_status.json').write_text(json.dumps(dict(sport_fresh=True)))
        return dict(code=0,stdout='',stderr='')
    monkeypatch.setattr(m,'call',call)
    m.prepare(c,'wired',tmp_path,recovery=True)
    assert len(seen)==1 and any('go2_runtime_observer.py'in a for a in seen[0])


def test_fast_prepare_reuses_healthy_tunnel_and_falls_back_when_stale(tmp_path,monkeypatch):
    m=module('run_go2_project');c=load()
    seen=[];tunnels=[]
    monkeypatch.setattr(m,'_fast_readiness_cache_path',lambda:tmp_path/'no_cache.json')
    monkeypatch.setattr(m,'readiness',lambda c,link,*,recovery=False:dict(issues=[]))
    monkeypatch.setattr(m,'board_entry',lambda *a,**k:['board-prepare'])
    monkeypatch.setattr(m,'start_tunnel',lambda *a:tunnels.append(1))
    monkeypatch.setattr(m,'child_command',lambda c,link,uri,args:args)

    def fake_call(args,**kw):
        seen.append(args)
        for p in (tmp_path/'hot',tmp_path/'cold'):
            if p.is_dir():
                (p/'base_status.json').write_text(json.dumps(dict(sport_fresh=True,localization_fresh=False)))
        return dict(code=0,stdout='',stderr='')

    monkeypatch.setattr(m,'call',fake_call)

    # 1) 热链路健康时：跳过重复 wireless/board prepare，但保留 readiness 与 go2_runtime_observer 静止观察
    hot_dir=tmp_path/'hot';hot_dir.mkdir()
    monkeypatch.setattr(m,'_fast_prepare_healthy',lambda cfg:True)
    m.prepare(c,'wireless',hot_dir,fast_prepare=True)
    assert len(seen)==1 and any('go2_runtime_observer.py'in a for a in seen[0])
    assert not tunnels

    # 2) 热链路失活/帧过期时：自动无缝回退完整 prepare
    seen.clear();tunnels.clear()
    cold_dir=tmp_path/'cold';cold_dir.mkdir()
    monkeypatch.setattr(m,'_fast_prepare_healthy',lambda cfg:False)
    m.prepare(c,'wireless',cold_dir,fast_prepare=True)
    assert any('run_wireless_ready.sh'in str(a) for a in seen)
    assert ['board-prepare'] in seen
    assert len(tunnels)==1
    assert any('go2_runtime_observer.py'in str(a) for a in seen)


def test_rl_backend_recovery_uses_isolated_local_lo_domain_and_extended_window(tmp_path,monkeypatch):
    m=module('run_go2_project');c=load()
    captured=[]
    monkeypatch.setenv('GO2_MOTION_BACKEND','rl')
    monkeypatch.setenv('GO2_RL_LOCAL_DOMAIN_ID','10')
    monkeypatch.setattr(m,'readiness',lambda cfg,link,*,recovery=False:dict(issues=[]))
    def fake_child(cfg,link,uri,args,**kw):
        captured.append((cfg,uri,args))
        return args
    def fake_call(args,**kw):
        (tmp_path/'base_status.json').write_text(json.dumps(dict(sport_fresh=True,localization_fresh=False)))
        return dict(code=0,stdout='',stderr='')
    monkeypatch.setattr(m,'child_command',fake_child)
    monkeypatch.setattr(m,'call',fake_call)
    m.prepare(c,'wired',tmp_path,recovery=True)
    assert len(captured)==1
    cfg_used,uri_used,args_used=captured[0]
    assert cfg_used['ros_domain']==10
    assert cfg_used['routing']['laptop_interface']=='lo'
    assert 'cyclonedds_local_lo.xml' in uri_used
    assert '--seconds' in args_used and args_used[args_used.index('--seconds')+1]=='7.5'
