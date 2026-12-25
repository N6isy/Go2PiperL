import hashlib,json,time
from pathlib import Path
import pytest
from piper_l_task.first_contact_session import CONTROL_FILES,verify,consume,hold_snapshot
from piper_l_task.motion_latch import require_motion_latch_clear


def session_fixture(tmp_path):
    log=tmp_path/'stop.jsonl'
    state=dict(enabled=[True]*6,ctrl_mode=1,arm_status=0,motion_mode=1,joints=[0.]*6)
    rows=[dict(phase='SPEED_FAULT_POSITION_HOLD_VERIFIED_TASK_STOPPED',data=state),
        dict(phase='MOVING_J5_INJECTION_STOP_HELD_NOT_REAL_OVERSPEED_CERTIFIED',data={})]
    log.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    hashes={}
    for name in CONTROL_FILES:
        p=tmp_path/name;p.parent.mkdir(exist_ok=True,parents=True);p.write_text('version')
        hashes[name]=hashlib.sha256(p.read_bytes()).hexdigest()
    session=dict(operator_confirmed=True,scope='first_contact_no_lift_no_release',confirmed_wall_s=time.time(),
        boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),control_sha256=hashes,
        stop_test_log='stop.jsonl',stop_test_sha256=hashlib.sha256(log.read_bytes()).hexdigest(),consumed_marker='consumed.json')
    latch=tmp_path/'config/cube_approach_incident_hold.json';latch.parent.mkdir(exist_ok=True)
    value=dict(all_bench_motion_suspended=True,protected_descent_motion_suspended=True,
        supervised_first_contact_session=session)
    latch.write_text(json.dumps(value));return latch,value,log


def test_permission_is_first_contact_only_and_one_shot_without_clearing_global_latches(tmp_path):
    f,state,log=session_fixture(tmp_path)
    require_motion_latch_clear(f,stage='protected-first-grasp')
    for stage in ('home','restart-prepare','tabletop-descent','cube-approach'):
        with pytest.raises(ValueError):require_motion_latch_clear(f,stage=stage)
    consume(f)
    with pytest.raises(ValueError,match='consumed'):verify(state,tmp_path,time.time())
    with pytest.raises(ValueError):consume(f)
    assert json.loads(f.read_text())['all_bench_motion_suspended'] is True
    assert json.loads(f.read_text())['protected_descent_motion_suspended'] is True


@pytest.mark.parametrize('bad',['expired','scope','boot','code','evidence','unsigned'])
def test_stale_changed_or_unconfirmed_permissions_do_not_enable_gripping(tmp_path,bad):
    f,state,log=session_fixture(tmp_path);s=state['supervised_first_contact_session']
    if bad=='expired':s['confirmed_wall_s']-=1801
    elif bad=='scope':s['scope']='full_mission'
    elif bad=='boot':s['boot_id']='previous_boot'
    elif bad=='code':(tmp_path/CONTROL_FILES[0]).write_text('changed')
    elif bad=='evidence':log.write_text(log.read_text()+'{}\n')
    else:s['operator_confirmed']=False
    with pytest.raises(ValueError):verify(state,tmp_path,time.time())


@pytest.mark.parametrize('phase',['FAILED_NO_AUTOMATIC_RETRY','FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED',
    'J5_INJECTION_INCONCLUSIVE_NORMAL_POSITION_HOLD_VERIFIED'])
def test_failed_or_inconclusive_hold_proof_is_rejected(tmp_path,phase):
    f,state,log=session_fixture(tmp_path);log.write_text(log.read_text()+json.dumps(dict(phase=phase,data={}))+'\n')
    with pytest.raises(ValueError):hold_snapshot(log,time.time())
