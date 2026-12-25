"""Three-class obstacle bounds and completed-release recovery, without hardware."""
import json,math
from pathlib import Path
from types import SimpleNamespace
import pytest
from piper_l_task.return_ready import empty_obstacle,completed_task,check_current
from piper_l_task.object_profiles import profiles


@pytest.mark.parametrize('target',['yellow_cube','bowl','zucchini'])
def test_empty_return_keeps_same_top_and_enlarges_short_object(target):
    p=profiles()[target];h=p['height_m']+.006
    shape=empty_obstacle([0,.4,.05],[0,0,1],.10,h)
    assert shape['height_m']>=h and shape['height_m']>=.05
    assert shape['center'][2]+shape['height_m']/2==pytest.approx(.05)
    assert shape==empty_obstacle(**{k:shape[k] for k in ('top','normal','radius_m','height_m')})


@pytest.mark.parametrize('radius,height',[(.02,.05),(.16,.05),(.10,.01),(.10,.2),(.10,float('nan'))])
def test_invalid_obstacle_dimensions_still_block(radius,height):
    with pytest.raises(ValueError):empty_obstacle([0,.4,.05],[0,0,1],radius,height)


def finished_task(root):
    task=root/'output/done';task.mkdir(parents=True)
    (task/'result.json').write_text(json.dumps(dict(status='AUTOMATIC_PICK_LIFT_REPLACE_CYCLE_COMPLETED',automatic_object_follow_verified=True)))
    end=dict(enabled=[True]*6,ctrl_mode=1,arm_status=0,motion_mode=1,joints=[0]*6)
    rows=[dict(phase='RELEASE_AT_ORIGINAL_SUPPORT_POSE'),dict(phase='CARRY_RETURN_RETREAT_HELD',data=end),
          dict(phase='CARRY_RETURN_PLACED_RELEASED_RETREATED')]
    (task/'carry_execute.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    (task/'carry_return.json').write_text('{}')
    return task,end


def test_later_return_planning_failure_does_not_erase_successful_release(tmp_path):
    task,end=finished_task(tmp_path)
    (task/'failure.json').write_text(json.dumps(dict(reason='empty return planning failed')))
    assert completed_task(task,tmp_path)[2]==end
    sample=dict(kind='STATIONARY_TABLETOP_RGBD',joints_rad=[0]*6,gripper_width_m=.095)
    check_current(sample,end)
    sample['joints_rad'][0]=math.radians(.2)
    with pytest.raises(ValueError):check_current(sample,end)


def test_actual_carry_fault_cannot_be_relabelled_as_return_planning_failure(tmp_path):
    task,_=finished_task(tmp_path)
    with (task/'carry_execute.jsonl').open('a') as f:f.write(json.dumps(dict(phase='FAILED_NO_AUTOMATIC_RETRY'))+'\n')
    with pytest.raises(ValueError):completed_task(task,tmp_path)


@pytest.mark.parametrize('target',['yellow_cube','bowl','zucchini'])
def test_ready_preflight_is_hypothetical_checked_and_never_executes(tmp_path,monkeypatch,target):
    from tools import run_desktop_task as cli
    root=Path(__file__).resolve().parents[1];monkeypatch.setattr(cli,'ROOT',tmp_path)
    out=tmp_path/'output/preflight';out.mkdir(parents=True)
    body=dict(dimensions_m=[.116,.116,.05001143] if target=='bowl' else [.15,.04,.03312] if target=='zucchini' else [.05]*3,
        top_base_m=[0,.4,.05],normal=[0,0,1])
    carry=out/'carry.json';report=out/'report.json'
    carry.write_text(json.dumps(dict(cube=body,source_files_sha256={},camera_stamp_s=1.,
        stages=[dict(target_width_m=.0955),dict(goal_joints_rad=[0]*6)])))
    report.write_text(json.dumps(dict(table=dict(normal=[0,0,1],offset_m=0))))
    for name in ('piper_l_task/return_ready.py','tools/plan_return_ready.py'):
        f=tmp_path/name;f.parent.mkdir(parents=True,exist_ok=True);f.write_text((root/name).read_text())
    c=object.__new__(cli.Console);c.a=SimpleNamespace(speed_percent=5);c.out=out;c.camera=out/'camera.json'
    calls=[];c.event=lambda *a:None;c.tool=lambda python,script,*args:calls.append((script,args))
    c.precheck_ready(carry,report)
    assert [x[0] for x in calls]==['run_return_ready_planning.py','run_calibration_collision_check.py']
    scene=json.loads((out/'ready_preflight_scene.json').read_text())
    assert scene['hypothetical_precontact_only'] and scene['recorded_replay'] and not scene['hardware_execution']
    assert scene['gripper_width_m']==.0955
