"""Minimal pick--lift--carry-held regression; no motor/USB/network access."""
import inspect
import json
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.carry_return import assemble_held
from piper_l_task.height_calibration import observation_depth
from piper_l_task.bench_carry_return import PayloadRetentionLost
from test_bench_carry_return import rig
from test_height_calibration import fixture


def test_all_three_objects_share_new_task_endpoint_and_no_empty_return():
    from tools.run_go2_board import run_task
    source=inspect.getsource(run_task)
    assert "if kind=='run':args+=['--object',object_name,'--side',side,'--carry-only']" in source
    assert '--return-ready' not in source
    assert all(x in source for x in ('object_name','side','--carry-only'))


def test_planner_assembles_lift_carry_only():
    a=[0.0]*6;b=[0.02]*6;c=[0.04]*6
    stages=assemble_held(a,[b],[b,c])
    assert [x['phase'] for x in stages]==['lift','carry']
    assert all(x['type']=='ARM_JOINT_PROPOSAL' for x in stages)
    assert all(x.get('phase') not in ('open_release','replace','retreat') for x in stages)


def test_live_carry_executor_finishes_enabled_and_does_not_open(monkeypatch):
    r,p,ctrl=rig(monkeypatch)
    p['task_mode']='carry-held';p['stages']=p['stages'][:2]
    # This is a read-only fake; a true automatic task must still pass a visual follow gate.
    ctrl.automatic_follow_required=True;ctrl.payload_vision={'configured':True}
    ctrl.prepare_visual_follow=lambda *_:None
    ctrl.verify_visual_follow=lambda s,grip:s
    events=[];ctrl.emit=lambda name,data:events.append((name,data))
    ctrl.run_cycle(p,r.grip)
    assert r.moves==['lift','carry']
    assert r.actions==[]
    done=[value for name,value in events if name=='PICK_LIFT_CARRY_HELD']
    assert len(done)==1
    assert all(done[0][key] for key in ('arm_enabled','gripper_remains_closed','mechanical_retention_checked','physical_object_follow_verified','no_release_sent'))


def test_live_carry_rejects_loss_of_grasp_without_releasing(monkeypatch):
    r,p,ctrl=rig(monkeypatch,lose_at_carry=True)
    p['task_mode']='carry-held';p['stages']=p['stages'][:2]
    ctrl.automatic_follow_required=True;ctrl.payload_vision={'configured':True}
    ctrl.prepare_visual_follow=lambda *_:None
    ctrl.verify_visual_follow=lambda s,grip:s
    with pytest.raises(PayloadRetentionLost):ctrl.run_cycle(p,r.grip)
    assert r.moves==['lift','carry'] and r.actions==[]


def test_completion_requires_true_retention_and_no_release(tmp_path):
    from tools.run_desktop_task import Console
    path=tmp_path/'log.jsonl'
    def write(rows):path.write_text('\n'.join(json.dumps(x) for x in rows)+'\n')
    proof=dict(arm_enabled=True,gripper_remains_closed=True,mechanical_retention_checked=True,
        physical_object_follow_verified=True,no_release_sent=True)
    rows=[dict(phase='PICK_LIFT_CARRY_HELD',data=proof),dict(phase='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET')]
    write(rows);Console.require_carry_held_result(path)
    write(rows+[dict(phase='RELEASE_AT_ORIGINAL_SUPPORT_POSE')])
    with pytest.raises(RuntimeError,match='forbidden'):Console.require_carry_held_result(path)
    write([dict(phase='PICK_LIFT_CARRY_HELD',data=dict(proof,physical_object_follow_verified=False)),rows[-1]])
    with pytest.raises(RuntimeError,match='incomplete'):Console.require_carry_held_result(path)


def test_factory_depth_fallback_when_five_degree_limit_reached():
    profile,metadata,sample=fixture()
    raw=np.full((30,30),250,dtype=np.uint16)
    # Existing calibrated pose remains eligible for the original correction.
    corrected,tag=observation_depth(raw,metadata,sample,profile)
    assert tag['mode']=='VERIFIED_LOCAL_DEPTH_CORRECTION'
    assert corrected[0,0]==pytest.approx(.25*1.0229)
    # 0-degree flange example exceeds calibration's local posture but is valid RGB-D.
    sample=dict(joints_rad=[0.]*6)
    factory,tag=observation_depth(raw,metadata,sample,profile)
    assert tag['mode']=='FACTORY_RAW_DEPTH_UNCALIBRATED_HEIGHT'
    assert tag['physical_height_verified'] is False
    assert factory[0,0]==pytest.approx(.25)
    metadata['camera']['serial_number']='wrong'
    with pytest.raises(ValueError,match='camera changed'):observation_depth(raw,metadata,sample,profile)


def test_factory_depth_never_extrapolates_multiplier():
    profile,metadata,sample=fixture()
    raw=np.full((30,30),530,dtype=np.uint16)
    raw_depth,tag=observation_depth(raw,metadata,sample,profile)
    assert tag['physical_height_verified'] is False
    assert raw_depth[0,0]==pytest.approx(.530)
    with pytest.raises(ValueError,match='insufficient'):
        observation_depth(np.full((3,3),530,dtype=np.uint16),metadata,sample,profile)


def test_precontact_screening_accepts_only_five_live_stages():
    from tests.test_full_grasp_screening_structure import load_checker,FakeModel
    checker=load_checker()
    p=json.loads((Path(__file__).parent/'fixtures'/'proposal.json').read_text())
    p['task_mode']='pick-carry-held'
    p['stages']=p['stages'][:5]
    p['stage_count']=5
    p['command_count']=sum(len(s.get('command_joints_rad',[])) for s in p['stages'])
    stages=checker.dense_phases(p,FakeModel())
    assert [x['name'] for x in stages]==[x['phase'] for x in p['stages']]
    assert all(x['name'] not in ('replace','open_release','retreat') for x in stages)
