import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import pytest
from test_restart_signature import rows as signature_rows


@pytest.mark.parametrize('observation',[False,True])
@pytest.mark.parametrize('faults,expected,preparations',[(0,0,1),(1,0,2),(2,2,2)])
def test_entry_has_at_most_one_operator_confirmed_resync(tmp_path,monkeypatch,faults,expected,preparations,observation):
    script=Path(__file__).resolve().parents[1]/'tools'/'recover_home.py'
    spec=importlib.util.spec_from_file_location('recover_entry_test',script)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    module.__file__=str(tmp_path/'tools'/'recover_home.py')
    config=tmp_path/'config';config.mkdir()
    mesh=tmp_path/'mount.stl';mesh.write_text('mock geometry')
    camera=config/'desktop_camera.json'
    camera.write_text(json.dumps(dict(boxes=[dict(name='housing')],meshes=[dict(mesh_file=str(mesh))])))
    monkeypatch.setattr(sys,'argv',[str(script),'--execute','--supported-restore']+(['--observation-fold'] if observation else []))
    recovery_stage='restart-observe' if observation else 'restart-zero'
    monkeypatch.setattr(sys.stdin,'isatty',lambda:True)
    answers=iter(['已支撑','手已移开','已支撑','手已移开'])
    monkeypatch.setattr('builtins.input',lambda _:next(answers))
    calls=[];zero_count=0
    def run(cmd,check):
        nonlocal zero_count
        calls.append(cmd)
        output=Path(cmd[cmd.index('--output')+1])
        if '--stage' not in cmd:
            assert '--continuous-segments' in cmd
            assert ('--restart-observe-snapshot' if observation else '--restart-snapshot') in cmd
            snapshot=Path(cmd[cmd.index('--restart-observe-snapshot' if observation else '--restart-snapshot')+1])
            data=json.loads(snapshot.read_text())
            if observation:
                assert data['camera_profile']==str(camera.resolve())
                assert Path(data['camera_profile']).is_file()
            output.write_text('{"valid":true}');return subprocess.CompletedProcess(cmd,0)
        stage=cmd[cmd.index('--stage')+1]
        evidence=[dict(phase='INITIAL_FRESH_STATE',data=dict(joints=[0.]*6)),
                  dict(phase='RESTART_GRIPPER_GEOMETRY',data=dict(width_m=.0946))]
        if stage==recovery_stage and '--execute' in cmd:
            assert '--continuous-segments' in cmd
            zero_count+=1
            if zero_count<=faults:
                output.write_text('\n'.join(json.dumps(x) for x in signature_rows()))
                raise subprocess.CalledProcessError(2,cmd)
            evidence.append(dict(phase='OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED' if observation else 'HOME_AND_TELEMETRY_HOLD_VERIFIED'))
        output.write_text('\n'.join(json.dumps(x) for x in evidence))
        return subprocess.CompletedProcess(cmd,0)
    monkeypatch.setattr(module.subprocess,'run',run)
    assert module.main()==expected
    assert len([c for c in calls if '--stage' in c and c[c.index('--stage')+1]=='restart-prepare' and '--execute' in c])==preparations
    assert zero_count<=2


def test_observation_recovery_rejects_missing_camera_before_sdk_or_reset(tmp_path,monkeypatch):
    script=Path(__file__).resolve().parents[1]/'tools/recover_home.py'
    spec=importlib.util.spec_from_file_location('recover_missing_camera_test',script)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    module.__file__=str(tmp_path/'tools/recover_home.py')
    monkeypatch.setattr(sys,'argv',[str(script),'--execute','--observation-fold'])
    monkeypatch.setattr(module.subprocess,'run',lambda *a,**kw:pytest.fail('missing model must fail before SDK'))
    with pytest.raises(SystemExit) as error:module.main()
    assert error.value.code==2


def test_real_collision_wrapper_rejects_old_incomplete_snapshot_before_launch(tmp_path,monkeypatch):
    from tools import run_calibration_collision_check as check
    snapshot=tmp_path/'old.json';snapshot.write_text(json.dumps(dict(q_deg=[90,0,0,0,0,0],gripper_width_m=.095)))
    output=tmp_path/'collision.json'
    monkeypatch.setattr(sys,'argv',['run_calibration_collision_check.py',
        '--restart-observe-snapshot',str(snapshot),'--continuous-segments','--output',str(output)])
    monkeypatch.setattr(check.subprocess,'Popen',lambda *a,**kw:pytest.fail('cannot launch without registered camera'))
    with pytest.raises(SystemExit) as error:check.main()
    assert error.value.code==2
    assert not output.exists()


@pytest.mark.parametrize('fault',[False,True])
def test_automatic_healthy_return_never_prompts_or_retries_a_motion_fault(tmp_path,monkeypatch,fault):
    from tools import recover_home as entry
    from dataclasses import asdict
    from piper_l_task.lifecycle import Snapshot
    state=asdict(Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1))
    camera=tmp_path/'camera.json';mesh=tmp_path/'mount.stl';mesh.write_text('test')
    camera.write_text(json.dumps(dict(boxes=[{}],meshes=[dict(mesh_file=str(mesh))])))
    monkeypatch.setattr(entry,'__file__',str(tmp_path/'tools/recover_home.py'))
    monkeypatch.setattr(sys,'argv',['recover_home.py','--execute','--observation-fold','--camera-profile',str(camera)])
    monkeypatch.setattr(sys.stdin,'isatty',lambda:True)
    monkeypatch.setattr('builtins.input',lambda *_:pytest.fail('healthy return must not prompt'))
    calls=[]
    def run(cmd,check):
        calls.append(cmd);output=Path(cmd[cmd.index('--output')+1])
        if '--stage' not in cmd:
            output.write_text('{"valid":true}');return subprocess.CompletedProcess(cmd,0)
        stage=cmd[cmd.index('--stage')+1]
        if '--restart-resync-evidence' in cmd:
            assert stage == 'restart-prepare'
            assert '--allow-normal-boot' not in cmd
            assert '--require-existing-hold' not in cmd
            evidence = Path(cmd[cmd.index('--restart-resync-evidence')+1])
            assert evidence.is_file()
        else:
            expected = ('--allow-normal-boot'
                if stage=='restart-prepare' and '--execute' not in cmd
                else '--require-existing-hold')
            assert expected in cmd
        rows=[dict(phase='INITIAL_FRESH_STATE',data=state),dict(phase='RESTART_GRIPPER_GEOMETRY',data=dict(width_m=.095))]
        if stage=='restart-observe' and '--execute' in cmd:
            if fault:
                output.write_text('\n'.join(json.dumps(r) for r in signature_rows()))
                raise subprocess.CalledProcessError(2,cmd)
            rows.append(dict(phase='OBSERVATION_FOLD_AND_TELEMETRY_HOLD_VERIFIED'))
        output.write_text('\n'.join(json.dumps(r) for r in rows));return subprocess.CompletedProcess(cmd,0)
    monkeypatch.setattr(entry.subprocess,'run',run)
    assert entry.main()==(2 if fault else 0)
    assert sum('--stage' in c and c[c.index('--stage')+1]=='restart-prepare' and '--execute' in c for c in calls)==1
    assert sum('--stage' in c and c[c.index('--stage')+1]=='restart-observe' and '--execute' in c for c in calls)==1


@pytest.mark.parametrize('change',[dict(enabled=[False]*6),dict(arm_status=1),dict(ctrl_mode=2),dict(teach_status=2),dict(driver_fault=True)])
def test_lost_holding_state_cannot_enter_prompt_free_recovery(change):
    from tools.recover_home import require_existing_hold
    state=dict(enabled=[True]*6,ctrl_mode=1,arm_status=0,motion_mode=1,teach_status=0,
               driver_fault=False,joint_fault=False,velocities=[0.]*6)
    require_existing_hold(state)
    with pytest.raises(RuntimeError):require_existing_hold(dict(state,**change))


@pytest.mark.parametrize('serialized',[False,True])
def test_existing_hold_accepts_real_snapshot_tuples_and_json_lists(serialized):
    from tools.recover_home import require_existing_hold
    from dataclasses import asdict
    from piper_l_task.lifecycle import Snapshot
    state=asdict(Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1))
    if serialized:state=json.loads(json.dumps(state))
    require_existing_hold(state)
    state['enabled']=tuple([False]*6) if not serialized else [False]*6
    state['ctrl_mode']=0
    with pytest.raises(RuntimeError,match='使能0/6轴'):require_existing_hold(state)
