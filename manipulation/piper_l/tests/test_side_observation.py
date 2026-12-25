"""Forward/side handoff and target-free acquisition; no hardware imports."""
import copy,math
import pytest
from piper_l_task.side_observation import choose_side,front_start,view_goal,folded_path,registered_support,validate_front_short,validate_unobserved_scene,check_target_side,OBSERVE_OPERATION,SHORT_OPERATION
from piper_l_task.trajectory_stream import validate_short_commissioning
from piper_l_task.return_ready import READY_DEG
from piper_l_task.bench_restart import restart_start,recovery_segments


@pytest.mark.parametrize('text,side',[('左侧','left'),('LEFT','left'),('右','right'),('right','right')])
def test_handoff_has_explicit_forward_relative_side(text,side):
    assert choose_side(text)==side


@pytest.mark.parametrize('value',['front','正前方'])
def test_front_side_accepted(value):
    from piper_l_task.side_observation import view_goal, check_target_side
    assert choose_side(value) == 'front'
    assert len(view_goal('front')) == 6
    check_target_side('front', [0.50, 0.0, -0.15])

@pytest.mark.parametrize('value',['',None,'后面'])
def test_unknown_side_does_not_default_to_left(value):
    with pytest.raises(ValueError):choose_side(value)


@pytest.mark.parametrize('side,sign',[('left',1),('right',-1)])
def test_folded_path_turns_then_observes_without_target_coordinates(side,sign):
    path=folded_path([0.]*6,side)
    assert path[-1]==pytest.approx(view_goal(side))
    assert list(READY_DEG)==[0]*6
    previous=[0.]*6;turned=False
    for q in path:
        assert max(abs(a-b) for a,b in zip(q,previous))<=math.radians(1)+1e-9
        if abs(q[0]-sign*math.pi/2)<1e-9 and max(abs(x) for x in q[1:])<1e-9:turned=True
        if max(abs(x) for x in q[1:])>1e-9:assert turned
        previous=q
    check_target_side(side,[.03,sign*.35,.05])
    with pytest.raises(ValueError):check_target_side(side,[.03,-sign*.35,.05])


def test_front_start_rejects_old_side_ready_and_short_keeps_existing_motion_limits():
    with pytest.raises(ValueError):front_start([math.pi/2,0,0,0,0,0])
    plan=dict(purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',execution_mode='timed_stream',operation=SHORT_OPERATION,
        start_joints_rad=[0.]*6,command_joints_rad=folded_path([0.]*6,'left',short=True))
    validate_front_short(plan)
    plan['command_joints_rad'][0][0]=math.radians(.1)
    with pytest.raises(ValueError):validate_front_short(plan)


def scene():
    support,_=registered_support()
    return dict(operation=OBSERVE_OPERATION,gripper_operation=False,grasp_geometry_valid=False,
        support_table=support,table=dict(support,offset_m=support['offset_m']-.08),unobserved_object_height_m=.08,
        start_joints_rad=[0.]*6,goal_joints_rad=view_goal('right'),target_side='right',command_joints_rad=folded_path([0.]*6,'right'))


@pytest.mark.parametrize('bad',['low_slab','changed_table','wrong_operation','jaw','grasp','wrong_side','cross_side'])
def test_unknown_target_scene_cannot_remove_safety_constraints(bad):
    p=scene();validate_unobserved_scene(p)
    if bad=='low_slab':p['table']['offset_m']=-.01
    if bad=='changed_table':p['support_table']=dict(p['support_table'],offset_m=1.)
    if bad=='wrong_operation':p['operation']='DESCENT'
    if bad=='jaw':p['gripper_operation']=True
    if bad=='grasp':p['grasp_geometry_valid']=True
    if bad=='wrong_side':p['goal_joints_rad']=view_goal('left')
    if bad=='cross_side':p['command_joints_rad'][0]=[.2,0,0,0,0,0]
    with pytest.raises(ValueError):validate_unobserved_scene(p)


@pytest.mark.parametrize('side',['left','right'])
def test_initial_camera_points_down_before_first_detection(side):
    import json,numpy as np
    from pathlib import Path
    from piper_l_task.model import PiperLModel
    root=Path(__file__).resolve().parents[1]
    hand=json.loads((root/'config/grasp_sensor_calibration.json').read_text())['flange_from_camera_optical']
    camera=PiperLModel(flange_from_tcp=np.eye(4)).fk(view_goal(side))@np.array(hand)
    table,_=registered_support()
    assert camera[:3,2]@(-np.array(table['normal']))>math.cos(math.radians(5))


@pytest.mark.parametrize('side,sign',[('left',1),('right',-1)])
def test_fixed_initial_view_covers_varied_targets_without_changing_d1_detection_gate(side,sign):
    import json,numpy as np
    from pathlib import Path
    from piper_l_task.model import PiperLModel
    from piper_l_task.object_profiles import profiles
    root=Path(__file__).resolve().parents[1];cal=json.loads((root/'config/grasp_sensor_calibration.json').read_text())
    camera=PiperLModel(flange_from_tcp=np.eye(4)).fk(view_goal(side))@np.array(cal['flange_from_camera_optical'])
    inv=np.linalg.inv(camera);k=cal['color_intrinsics'];table,_=registered_support();n=table['normal']
    for obj in profiles().values():
        for x in (-.03,0,.03):
            for delta_y in (-.03,0,.03):
                y=sign*(.35+delta_y);z=(obj['height_m']-table['offset_m']-n[0]*x-n[1]*y)/n[2]
                p=inv@np.array([x,y,z,1]);u=k['fx']*p[0]/p[2]+k['cx'];v=k['fy']*p[1]/p[2]+k['cy']
                assert p[2]>0 and 5<u<k['width']-5 and 5<v<k['height']-5
                assert math.hypot(u-k['cx'],v-k['cy'])*960/k['width']<200


def test_registered_environment_does_not_require_historical_grasp_files(tmp_path):
    import json
    from pathlib import Path
    root=Path(__file__).resolve().parents[1];(tmp_path/'config').mkdir()
    for name in ('side_observation.json','initial_observation_scene.json'):
        (tmp_path/'config'/name).write_bytes((root/'config'/name).read_bytes())
    support,files=registered_support(tmp_path)
    assert support['normal'][2]>.99 and len(files)==1
    registered = json.loads(files[0].read_text())
    assert support['source'] == 'manual_go2_mode7_ground'
    assert support['offset_m'] == 0.183
    assert support['operating_mode'] == 7
    assert 'source_file' not in registered
    assert 'source_sha256' not in registered
    assert registered['hardware_execution_permitted'] is False


def test_bad_side_planner_result_never_falls_back_to_direct_joint_motion(monkeypatch):
    from piper_l_task.side_observation import plan_side_path
    monkeypatch.setattr('piper_l_task.ros_plan_only.plan_request',lambda request:dict(execution_sent=False,plans=[],full_state_collision_points=0))
    with pytest.raises(ValueError,match='planning evidence'):plan_side_path([0.]*6,'left',.0955,scene()['table'])


@pytest.mark.parametrize('qualified',[False,True])
def test_first_side_view_does_not_invoke_target_detection(qualified,tmp_path):
    from types import SimpleNamespace
    from tools.run_desktop_task import Console
    c=object.__new__(Console);c.out=tmp_path;c.record=tmp_path/'record.json' if qualified else None
    c.a=SimpleNamespace(side='right',speed_percent=5,sdk_python='sdk');c.camera=tmp_path/'camera.json';c.profile=tmp_path/'sensor.json'
    calls=[];c.capture=lambda name:tmp_path/name;c.event=lambda *a:None;c.cache_backend=lambda *a:None
    c.tool=lambda python,script,*args,**kw:calls.append((script,args));c.bench=lambda *a,**kw:calls.append(('EXECUTE_SIDE',a))
    c.side_view()
    assert calls[-1][0]=='EXECUTE_SIDE'
    assert 'run_side_observation_planning.py' in [name for name,args in calls]
    assert not any(name in ('analyze_tabletop.py','run_d1_top_observation.py') for name,args in calls)
    assert sum(name=='record_stream_commissioning.py' for name,args in calls)==int(not qualified)


def test_program_handoff_requires_explicit_side_and_attended_authorization(monkeypatch):
    from types import SimpleNamespace
    from tools import run_desktop_task as cli
    monkeypatch.setattr(cli.sys.stdin,'isatty',lambda:False)
    args=SimpleNamespace(command='run',execute=True,confirm=cli.TOKEN,side='right')
    cli.require_execute(args)
    args.side=None
    with pytest.raises(ValueError):cli.require_execute(args)
    args.side='right';args.confirm=''
    with pytest.raises(ValueError):cli.require_execute(args)


@pytest.mark.parametrize('yaw',[-90,0,90])
def test_supported_recovery_uses_folded_endpoint_sectors_and_returns_forward(yaw):
    q=[math.radians(yaw),0.,0.,0.,math.radians(15),0.]
    restart_start(q);path=recovery_segments(q,[0.]*6)
    if path:assert path[-1]==pytest.approx([0.]*6)
    assert all(max(abs(v) for v in goal[1:4])==0 for goal in path)
    with pytest.raises(ValueError):restart_start([math.radians(45),0,0,0,0,0])
