import json,hashlib,time
from pathlib import Path
import pytest
from piper_l_task.carry_session import CONTROL_FILES,session,consume
from piper_l_task.motion_latch import require_motion_latch_clear


def fixture(root):
    log=root/'contact.jsonl';log.write_text('{}\n')
    hashes={}
    for name in CONTROL_FILES:
        f=root/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text('version')
        hashes[name]=hashlib.sha256(f.read_bytes()).hexdigest()
    grant=dict(operator_confirmed=True,physical_contact_confirmed=True,scope='held_cube_carry_return_release',
        boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),confirmed_wall_s=time.time(),
        control_sha256=hashes,contact_log='contact.jsonl',contact_log_sha256=hashlib.sha256(log.read_bytes()).hexdigest(),
        consumed_marker='once.json')
    state=dict(all_bench_motion_suspended=True,supervised_carry_return_session=grant)
    path=root/'config/cube_approach_incident_hold.json';path.parent.mkdir(exist_ok=True);path.write_text(json.dumps(state))
    return path,state,grant


def test_loaded_permission_does_not_reenable_grasp_reset_or_repeated_carry(tmp_path):
    path,state,grant=fixture(tmp_path)
    require_motion_latch_clear(path,stage='protected-carry-return')
    for stage in ('protected-first-grasp','restart-prepare','home','cube-approach'):
        with pytest.raises(ValueError):require_motion_latch_clear(path,stage=stage)
    consume(path)
    with pytest.raises(ValueError,match='consumed'):session(state,tmp_path,time.time())
    assert json.loads(path.read_text())['all_bench_motion_suspended'] is True


@pytest.mark.parametrize('bad',['expired','boot','photo','code','log'])
def test_changed_or_unconfirmed_carry_state_does_not_authorize_motion(tmp_path,bad):
    path,state,s=fixture(tmp_path)
    if bad=='expired':s['confirmed_wall_s']-=1801
    elif bad=='boot':s['boot_id']='oldboot'
    elif bad=='photo':s['physical_contact_confirmed']=False
    elif bad=='code':(tmp_path/CONTROL_FILES[0]).write_text('changed')
    else:(tmp_path/'contact.jsonl').write_text('{"changed":true}')
    with pytest.raises(ValueError):session(state,tmp_path,time.time())



def test_mechanical_target_match_accepts_cube_without_class_name_and_rejects_mismatch():
    from piper_l_task.carry_session import mechanical_target_matches
    assert mechanical_target_matches(dict(target_class='yellow_cube',cube=dict(dimensions_m=[.05,.05,.05])))
    assert mechanical_target_matches(dict(target_class='zucchini',cube=dict(class_name='zucchini')))
    assert mechanical_target_matches(dict(target_class='bowl',cube=dict(class_name='bowl')))
    assert not mechanical_target_matches(dict(target_class='zucchini',cube=dict(dimensions_m=[.05,.05,.05])))
    assert not mechanical_target_matches(dict(target_class='yellow_cube',cube=dict(class_name='bowl')))
    assert not mechanical_target_matches(dict(target_class='apple',cube=dict(class_name='apple')))
