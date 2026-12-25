import json
from pathlib import Path
from types import SimpleNamespace
import pytest
from tools import run_desktop_task as cli


@pytest.mark.parametrize('execute',[False,True])
@pytest.mark.parametrize('target',['yellow_cube','zucchini','bowl'])
def test_held_resume_never_reopens_or_repeats_descent(tmp_path,monkeypatch,execute,target):
    task=tmp_path/'output/old';task.mkdir(parents=True)
    (task/'task_context.json').write_text(json.dumps(dict(stream_record=str(task/'record.json'))))
    src=dict(task=task,report=task/'report.json',camera=task/'camera.json',target_class=target)
    monkeypatch.setattr(cli,'ROOT',tmp_path)
    monkeypatch.setattr('piper_l_task.held_revalidation.source',lambda *a:src)
    monkeypatch.setattr('piper_l_task.stream_record.verify_record',lambda *a,**k:None)
    monkeypatch.setattr(cli,'require_execute',lambda *a:None)
    monkeypatch.setattr(cli,'create',lambda *a,**k:tmp_path/'session.json')
    monkeypatch.setattr(cli,'add_carry',lambda *a,**k:None)
    c=object.__new__(cli.Console);c.a=SimpleNamespace(task=task,object=target,execute=execute,confirm='ATTENDED_PIPER_L_DESKTOP',
        speed_percent=5,sdk_python=Path('/sdk/python'),vision_python=Path('/vision/python'),return_ready=False)
    c.out=tmp_path/'new';c.out.mkdir();c.profile=tmp_path/'profile.json';c.session=None
    calls=[];c.check_sensor_geometry=lambda:None;c.capture=lambda *a:c.out/'observation'
    c.tool=lambda python,script,*args,**kw:calls.append((script,args))
    c.checked_carry=lambda *a:(c.out/'carry.json',c.out/'collision.json')
    c.event=lambda *a,**kw:None;c.bench=lambda *a,**kw:calls.append(('bench',a))
    c.resume_held()
    names=[a[0] for a in calls]
    assert 'capture_held_contact.py' in names
    assert 'run_empty_gripper_test.py' not in names and 'run_cube_finetune.py' not in names
    assert 'plan_full_grasp_offline.py' not in names
    bench=[args for name,args in calls if name=='bench']
    assert len(bench)==int(execute)
    if execute:
        assert bench[0][0]=='protected-carry-return'
        assert json.loads((c.out/'result.json').read_text())['automatic_object_follow_verified']
        assert json.loads((c.out/'result.json').read_text())['object']==target
