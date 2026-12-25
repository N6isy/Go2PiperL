"""Operator orchestration checks, entirely fake I/O: no CAN or SDK imports."""
import json
from pathlib import Path
from types import SimpleNamespace
import pytest

from piper_l_task import desktop_session as grants
from piper_l_task.motion_latch import require_motion_latch_clear
from tools import run_desktop_task as cli


def fixture(root, purpose='run'):
    for name in ('piper_l_task', 'tools', 'config', 'output'):
        (root/name).mkdir()
    for name in ('piper_l_task/a.py','tools/run_bench_home.py','tools/run_desktop_task.py',
                 'config/tcp_nominal_stock.json','config/hand_eye_20261024.json'):
        (root/name).write_text('{}')
    out=root/'output/test';out.mkdir()
    return grants.create(root,out,confirmation=grants.TOKEN,purpose=purpose),out


def test_new_session_never_clears_global_incident_or_allows_contact_without_proof(tmp_path):
    global_latch=tmp_path/'original.json';global_latch.write_text('{"all_bench_motion_suspended":true}')
    path,out=fixture(tmp_path)
    require_motion_latch_clear(path,stage='tabletop-hover')
    for stage in ('protected-first-grasp','protected-carry-return','restart-prepare','home'):
        with pytest.raises(ValueError):require_motion_latch_clear(path,stage=stage)
    assert json.loads(path.read_text())['all_bench_motion_suspended'] is True
    assert json.loads(global_latch.read_text())['all_bench_motion_suspended'] is True
    (out/'session_finished.json').write_text('{}')
    with pytest.raises(ValueError,match='finished'):require_motion_latch_clear(path,stage='tabletop-hover')


@pytest.mark.parametrize('change',('boot','old','future','code'))
def test_boot_expiry_and_changed_control_code_reject_session(tmp_path,change):
    path,_=fixture(tmp_path);state=json.loads(path.read_text());s=state['desktop_operator_session']
    if change=='boot':s['boot_id']='another boot'
    elif change=='old':s['created_wall_s']-=1801
    elif change=='future':s['created_wall_s']+=60
    else:(tmp_path/'piper_l_task/a.py').write_text('new control code')
    path.write_text(json.dumps(state))
    with pytest.raises(ValueError):grants.check_file(path,tmp_path,'tabletop-hover')


def test_recovery_session_cannot_grant_grasp_or_no_contact_approach(tmp_path):
    path,_=fixture(tmp_path,'recover')
    require_motion_latch_clear(path,stage='restart-prepare')
    for stage in ('tabletop-hover','protected-first-grasp','protected-carry-return'):
        with pytest.raises(ValueError):require_motion_latch_clear(path,stage=stage)


@pytest.mark.parametrize('target',('bowl','zucchini'))
def test_unsupported_hardware_class_rejected_before_any_io(monkeypatch,target):
    monkeypatch.setattr(cli,'Console',lambda *a:pytest.fail('must reject before constructor / CAN'))
    with pytest.raises(SystemExit):
        cli.main(['run','--object',target,'--execute','--confirm',grants.TOKEN,
                  '--sdk-python','fake','--sdk-site','fake','--vision-python','fake'])


def test_carry_cannot_replace_physical_contact_confirmation_with_software_success(tmp_path):
    path,_=fixture(tmp_path)
    with pytest.raises(ValueError,match='physical contact'):
        grants.add_carry(path,tmp_path,tmp_path/'does-not-exist',physical_confirmation='flags64')
    assert 'supervised_carry_return_session' not in json.loads(path.read_text())


def test_bowl_mechanical_grant_is_bound_to_successful_contact_in_same_task(tmp_path,monkeypatch):
    import time
    from piper_l_task import carry_session, object_profiles
    path,out=fixture(tmp_path)
    monkeypatch.setattr(carry_session,'CONTROL_FILES',('tools/run_bench_home.py',))
    profiles=object_profiles.profiles(cli.ROOT)
    monkeypatch.setattr(object_profiles,'profiles',lambda root:profiles)
    contact=out/'contact_execute.jsonl'
    rows=[
        dict(phase='PROTECTED_CONTINUOUS_DESCENT_HELD',data={'joints':[0.]*6}),
        dict(phase='BOWL_CLOSURE_POSITION_SETTLED'),
        dict(phase='PROTECTED_GRIP_CONTACT_HELD_NO_LIFT',data=dict(
            target_class='bowl',contact_candidate=True,lift_executed=False,width_m=.004,
            reported_force_n=-1.04,flags=64)),
        dict(phase='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET',data={'stage':'protected-first-grasp'}),
    ]
    def write():
        contact.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    write()
    with pytest.raises(ValueError,match='carry-held mode'):
        grants.add_carry(path,tmp_path,contact,bowl_mechanical_retention=True)
    rows[2]['data']['target_class']='yellow_cube';write()
    with pytest.raises(ValueError,match='invalid bowl clamp'):
        grants.add_carry(path,tmp_path,contact,carry_only=True,bowl_mechanical_retention=True)
    rows[2]['data']['target_class']='bowl';write()
    grants.add_carry(path,tmp_path,contact,carry_only=True,bowl_mechanical_retention=True)
    state=json.loads(path.read_text())
    grant=carry_session.session(state,tmp_path,time.time())
    assert grant['bowl_mechanical_retention'] and not grant['physical_contact_confirmed']
    assert 'visual_reference' not in grant
    rows.append(dict(phase='FAILED_NO_AUTOMATIC_RETRY'));write()
    with pytest.raises(ValueError,match='contact evidence changed'):
        carry_session.session(state,tmp_path,time.time())


def fake_console(tmp_path,monkeypatch,*,contact_failure=False,answer='已夹住且未抵桌'):
    monkeypatch.setattr(cli,'require_execute',lambda _:None)
    monkeypatch.setattr(cli,'create',lambda *a,**k:tmp_path/'session.json')
    events=[]
    monkeypatch.setattr(cli,'add_first_contact',lambda *a,**k:events.append('contact_grant'))
    def carry_grant(*a,visual_reference):
        if answer=='没有夹住':raise ValueError('automatic visual reference absent')
        events.append('carry_grant')
    monkeypatch.setattr(cli,'add_carry',carry_grant)
    monkeypatch.setattr('builtins.input',lambda _:pytest.fail('normal task must not prompt'))
    a=SimpleNamespace(object='yellow_cube',side='left',speed_percent=1,confirm=grants.TOKEN,start='fold',stream_record=None,sdk_python='sdk',
                      sdk_site='sdk-site',vision_python='vision')
    class Fake(cli.Console):
        def __init__(self):
            self.a=a;self.out=tmp_path;self.camera=tmp_path/'camera.json';self.profile=tmp_path/'height.json';self.session=None;self.record=None
        def event(self,*a,**k):pass
        def capture(self,name,**kw):
            out=tmp_path/name;out.mkdir(exist_ok=True)
            (out/'sample.json').write_text(json.dumps(dict(gripper_width_m=.095,joints_rad=[0]*6)))
            return out
        def cached_backend(self):return None
        def cache_backend(self,record):pass
        def side_view(self,*a):events.append('side_view')
        def check_sensor_geometry(self):events.append('sensor_qualified')
        def fine(self,name):events.append(name);return tmp_path/'observation'
        def proposal(self,obs,name):events.append(name);return tmp_path/(name+'.json'),tmp_path/'collision.json'
        def precheck_carry(self,*a):events.append('precheck_escape')
        def checked_carry(self,*a):events.append('recheck_actual_carry');return tmp_path/'carry.json',tmp_path/'carry_collision.json'
        def tool(self,python,script,*args,**kw):
            events.append(script)
            if script=='run_d1_top_observation.py':
                top=Path(args[args.index('--output')+1]);top.mkdir()
                result=top/'no_contact.json'
                result.write_text(json.dumps(dict(camera_profile=str(self.camera))))
                (top/'result.json').write_text(json.dumps(dict(stream_record=str(tmp_path/'record.json'),no_contact_result=str(result))))
        def bench(self,stage,*a):
            events.append(stage)
            if stage=='protected-first-grasp' and contact_failure:raise RuntimeError('real contact feedback failed')
    return Fake(),events


def test_full_console_orders_fresh_alignment_before_grip_then_actual_loaded_replan(tmp_path,monkeypatch):
    c,events=fake_console(tmp_path,monkeypatch)
    c.run_cube()
    assert events[0]=='sensor_qualified'
    assert events.index('side_view')<events.index('run_d1_top_observation.py')<events.index('finetune')
    assert events.index('finetune')<events.index('precheck_escape')<events.index('protected-first-grasp')
    assert events.index('carry_grant')<events.index('recheck_actual_carry')<events.index('protected-carry-return')
    result=json.loads((tmp_path/'result.json').read_text())
    assert result['physical_success_verified'] is False
    assert not any('recover_home' in e for e in events)
    assert 'prepare_continuous_stop_test.py' not in events
    assert 'capture_grasp_ready.py' in events
    assert 'height' not in events


@pytest.mark.parametrize('reference_ok',[True,False])
def test_sdk_carry_waits_for_parallel_reference(tmp_path,monkeypatch,reference_ok):
    c,events=fake_console(tmp_path,monkeypatch)
    c.a.motion_backend='sdk-checked-waypoints'

    @cli.contextmanager
    def pending(*args):
        events.append('reference_started')
        def finish():
            events.append('reference_joined')
            if not reference_ok:
                raise RuntimeError('invalid visual reference')
        yield finish

    c.running_tool=pending
    if reference_ok:
        c.run_cube()
        assert events.index('reference_joined')<events.index('carry_grant')<events.index('protected-carry-return')
    else:
        with pytest.raises(RuntimeError,match='invalid visual reference'):
            c.run_cube()
        assert 'carry_grant' not in events
        assert 'protected-carry-return' not in events
    assert events.index('reference_started')<events.index('recheck_actual_carry')<events.index('reference_joined')


def test_bowl_carry_held_skips_rgb_and_preserves_fresh_collision_check(tmp_path,monkeypatch):
    c,events=fake_console(tmp_path,monkeypatch)
    c.a.object='bowl';c.a.carry_only=True;c.a.motion_backend='sdk-checked-waypoints'
    c.running_tool=lambda *_:pytest.fail('bowl must not run visual reference worker')
    def grant(*_,**options):
        assert options==dict(carry_only=True,bowl_mechanical_retention=True)
        events.append('carry_grant')
    monkeypatch.setattr(cli,'add_carry',grant)
    c.require_carry_held_result=lambda _,**options:events.append(options)
    c.run_cube()
    assert events.index('recheck_actual_carry')<events.index('carry_grant')<events.index('protected-carry-return')
    assert {'bowl_mechanical':True} in events
    result=json.loads((tmp_path/'result.json').read_text())
    assert result['bowl_lift_retention_checked'] and not result['automatic_object_follow_verified']


def test_missing_side_prompts_once_and_records_handoff_before_detection(tmp_path,monkeypatch):
    c,events=fake_console(tmp_path,monkeypatch);c.a.side=None;questions=[]
    monkeypatch.setattr('builtins.input',lambda prompt:questions.append(prompt) or '右侧')
    c.run_cube()
    assert len(questions)==1 and c.a.side=='right'
    receipt=json.loads((tmp_path/'side_handoff.json').read_text())
    assert receipt['first_view']=='top_down' and not receipt['object_coordinates_provided']
    assert events.index('side_view')<events.index('run_d1_top_observation.py')


def test_sensor_failure_blocks_before_any_can_jaw_or_motion(monkeypatch,tmp_path):
    c,events=fake_console(tmp_path,monkeypatch)
    def fail():raise ValueError('SENSOR_GEOMETRY_UNVERIFIED')
    c.check_sensor_geometry=fail
    monkeypatch.setattr(cli,'create',lambda *a,**k:pytest.fail('no motion grant before qualification'))
    with pytest.raises(ValueError,match='SENSOR_GEOMETRY_UNVERIFIED'):c.run_cube()
    assert not events


def test_fine_geometry_profile_is_propagated_before_the_coarse_approach(tmp_path,monkeypatch):
    c,_=fake_console(tmp_path,monkeypatch);calls=[];original=c.tool
    def record(python,script,*args,**kw):
        calls.append((script,args));return original(python,script,*args,**kw)
    c.tool=record;c.run_cube()
    args=next(args for script,args in calls if script=='run_d1_top_observation.py')
    assert args[args.index('--finetune-calibration-profile')+1]==tmp_path/'height.json'


@pytest.mark.parametrize('contact_failure,answer',[(True,'已夹住且未抵桌'),(False,'没有夹住')])
def test_contact_failure_or_negative_observation_never_lifts_or_retries(tmp_path,monkeypatch,contact_failure,answer):
    c,events=fake_console(tmp_path,monkeypatch,contact_failure=contact_failure,answer=answer)
    with pytest.raises((RuntimeError,ValueError)):c.run_cube()
    assert events.count('protected-first-grasp')==1
    assert 'protected-carry-return' not in events
    assert not (tmp_path/'result.json').exists()


def resume_fixture(tmp_path):
    task=tmp_path/'output/old';coarse=task/'top_observe/no_contact';coarse.mkdir(parents=True)
    record=task/'record.json';camera=task/'camera.json'
    record.write_text('{}');camera.write_text('{}')
    (task/'failure.json').write_text(json.dumps(dict(reason="could not convert string to float: '156mm'")))
    (coarse/'result.json').write_text(json.dumps(dict(status='COARSE_HELD_NO_DESCENT',
        stream_record=str(record),camera_profile=str(camera))))
    return task,record,camera


def test_height_resume_reuses_only_verified_configuration_not_old_trajectory(tmp_path,monkeypatch):
    task,record,camera=resume_fixture(tmp_path);before=(task/'failure.json').read_bytes();calls=[]
    monkeypatch.setattr('piper_l_task.stream_record.verify_record',lambda *a:calls.append(a))
    assert cli.resume_height_context(task,tmp_path,100.,'boot')==(record,camera)
    assert calls==[(record,tmp_path,100.,'boot')]
    assert (task/'failure.json').read_bytes()==before


def test_repaired_precontact_cube_shape_failure_can_reobserve_without_replaying_motion(tmp_path,monkeypatch):
    task,record,camera=resume_fixture(tmp_path)
    (task/'failure.json').write_text(json.dumps(dict(reason='cube top shape/scale inconsistent with the known object')))
    monkeypatch.setattr('piper_l_task.stream_record.verify_record',lambda *a,**kw:None)
    assert cli.resume_height_context(task,tmp_path,100.,'boot',normal=True)==(record,camera)


def test_shape_message_cannot_mask_a_control_fault_for_resume(tmp_path,monkeypatch):
    task,_,_=resume_fixture(tmp_path)
    (task/'failure.json').write_text(json.dumps(dict(reason='cube top shape/scale inconsistent with the known object; ReportedSpeedLimitExceeded')))
    with pytest.raises(ValueError):cli.resume_height_context(task,tmp_path,100.,'boot')


@pytest.mark.parametrize('bad',['control_failure','entered_contact','expired'])
def test_resume_cannot_auto_retry_control_failures_contacts_or_expired_qualification(tmp_path,monkeypatch,bad):
    task,_,_=resume_fixture(tmp_path)
    if bad=='control_failure':(task/'failure.json').write_text('{"reason":"CAN error frame"}')
    if bad=='entered_contact':(task/'contact_execute.jsonl').write_text('{}')
    def verify(*a):
        if bad=='expired':raise ValueError('expired')
    monkeypatch.setattr('piper_l_task.stream_record.verify_record',verify)
    with pytest.raises(ValueError):cli.resume_height_context(task,tmp_path,100.,'boot')
