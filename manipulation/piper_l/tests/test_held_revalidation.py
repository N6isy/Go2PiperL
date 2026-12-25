from dataclasses import asdict,replace
import json,math
from pathlib import Path
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.hold_evidence import HoldEvidence
from piper_l_task.held_revalidation import source,check_sample,read_receipt,contact_and_pose,sha


def fixture(root,target='yellow_cube'):
    task=root/'output/failed';task.mkdir(parents=True);(root/'config').mkdir()
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    (root/'config/desktop_session_failed.json').write_text(json.dumps(dict(desktop_operator_session=dict(boot_id=boot,created_wall_s=100.))))
    s=Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
    close=.048 if target=='yellow_cube' else .006 if target=='zucchini' else 0.
    rows=[dict(phase='PROTECTED_CONTINUOUS_DESCENT_HELD',data=asdict(s)),
          dict(phase='command',data=dict(api='move_gripper_m',args=dict(value=close,force=1.))),
          dict(phase='TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING'),
          dict(phase='FAILED_NO_AUTOMATIC_RETRY',data="TimeoutError('jaw endpoint/contact not verified; no lift or retry')")]
    (task/'contact_execute.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    report=task/'object.json';report.write_text('{}');cam=task/'camera.json';cam.write_text('{}')
    (task/'task_context.json').write_text(json.dumps(dict(camera_profile=str(cam))))
    (task/'contact_proposal.json').write_text(json.dumps(dict(target_class=target,grasp_parameters=dict(close_target_m=close),
        source_object_report=str(report),source_files_sha256={str(report.relative_to(root)):sha(report)})))
    return task,boot,s


def test_source_keeps_original_failure_and_allows_only_contact_width_timeout(tmp_path):
    task,boot,_=fixture(tmp_path);log=task/'contact_execute.jsonl';before=log.read_bytes()
    assert source(task,tmp_path,110.,boot)['log']==log
    assert log.read_bytes()==before
    log.write_text(log.read_text().replace('jaw endpoint/contact not verified; no lift or retry','arm driver fault'))
    with pytest.raises(ValueError):source(task,tmp_path,110.,boot)


@pytest.mark.parametrize('bad',['boot','late','lifted','opened','changed_geometry'])
def test_source_does_not_resume_unknown_or_changed_payload_state(tmp_path,bad):
    task,boot,_=fixture(tmp_path);now=110.
    if bad=='boot':boot='different'
    if bad=='late':now=2000.
    if bad=='lifted':(task/'carry_execute.jsonl').write_text('{}')
    if bad=='opened':
        with (task/'contact_execute.jsonl').open('a') as f:f.write(json.dumps(dict(phase='command',data=dict(api='move_gripper_m',args=dict(value=.095,force=1.))))+'\n')
    if bad=='changed_geometry':(task/'object.json').write_text('{"changed":true}')
    with pytest.raises(ValueError):source(task,tmp_path,now,boot)


@pytest.mark.parametrize('target,width,force',[('yellow_cube',.0549,-1.04),('zucchini',.0211,-.352),('bowl',.004,-.3)])
def test_fresh_read_receipt_uses_new_samples_not_relabelled_old_failure(tmp_path,target,width,force):
    task,boot,s=fixture(tmp_path,target);src=source(task,tmp_path,110.,boot)
    rows=[]
    for i in range(27):
        stamp=10.+i*.021;state=asdict(replace(s,source_times=(stamp,)*16))
        rows.append(dict(phase='held_contact_sample',monotonic=stamp,data=state,gripper=['width',width,force,64],gripper_stamp=stamp))
    proof=dict(source_task=str(task.relative_to(tmp_path)),source_sha256=src['bindings'],snapshot=rows[-1]['data'],created_wall_s=110.,hardware_control_sent=False)
    rows.append(dict(phase='CURRENT_HELD_CONTACT_REVALIDATED_NO_CONTROL',data=proof))
    path=task/'new_passive.jsonl';path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    contact,pose=read_receipt(path,tmp_path,111.)
    assert contact['width_m']==width and contact['contact_candidate'] and contact['target_class']==target
    assert not contact['object_lift_verified'] and pose['enabled']==[True]*6
    with pytest.raises(ValueError):read_receipt(path,tmp_path,240.)


@pytest.mark.parametrize('bad',['drift','disabled','no_force','stale_grip'])
def test_new_contact_samples_reject_physical_changes(bad):
    s=Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
    origin=asdict(s);hold=HoldEvidence(s,goal=s.joints,adaptive_velocity=True)
    grip=['width',.0549,-1.04,64];stamp=10.
    if bad=='drift':s=replace(s,joints=(math.radians(.2),)+(0.,)*5)
    if bad=='disabled':s=replace(s,enabled=(False,)*6)
    if bad=='no_force':grip[2]=0.
    if bad=='stale_grip':stamp=9.
    with pytest.raises((ValueError,RuntimeError)):check_sample(s,grip,stamp,10.,origin,hold)


@pytest.mark.parametrize('case',['bowl','duplicate','late','disabled','yellow_cube','old_bowl'])
def test_carry_handoff_uses_verified_post_close_pose_only_for_bowl(tmp_path,case):
    initial=Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
    moved=replace(initial,joints=(0.,0.,0.,0.,math.radians(.26),0.))
    if case=='disabled':moved=replace(moved,enabled=(False,)*6)
    descent=dict(phase='PROTECTED_CONTINUOUS_DESCENT_HELD',data=asdict(initial))
    close_pose=dict(phase='BOWL_POST_CLOSE_HOLD_POSE',data=asdict(moved))
    contact=dict(phase='PROTECTED_GRIP_CONTACT_HELD_NO_LIFT',
                 data={'target_class':'yellow_cube' if case=='yellow_cube' else 'bowl'})
    rows=[descent,close_pose,contact]
    if case=='duplicate': rows.insert(1,close_pose)
    if case=='late': rows=[descent,contact,close_pose]
    if case=='old_bowl': rows=[descent,contact]
    path=tmp_path/'contact.jsonl'
    path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    if case in ('duplicate','late','disabled'):
        with pytest.raises(ValueError,match='post-close hold'):
            contact_and_pose(path,tmp_path,11.)
    else:
        _,pose=contact_and_pose(path,tmp_path,11.)
        assert pose['joints']==list(moved.joints if case=='bowl' else initial.joints)
