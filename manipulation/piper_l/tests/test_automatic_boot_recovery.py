from dataclasses import asdict,replace
import json,math,sys,subprocess
from pathlib import Path
import pytest
from piper_l_task.automatic_recovery import normal_boot,stopped_recovery
from piper_l_task.lifecycle import Snapshot
from piper_l_task.bench_restart import BenchRestart
from test_bench_home import Bench


def boot():
    q=tuple(math.radians(v) for v in (90,0,0,0,27,0))
    return asdict(Snapshot((10.,)*16,q,q,(0.,)*6,(False,)*6,ctrl_mode=0,motion_mode=0))


def test_known_quiet_normal_boot_is_eligible():
    normal_boot(boot(),.095)


@pytest.mark.parametrize('change',[
    dict(arm_status=1),dict(driver_fault=True),dict(joint_fault=True),dict(ctrl_mode=2),
    dict(teach_status=2),dict(enabled=(True,False,False,False,False,False)),
    dict(motion_mode=255),dict(velocities=(.1,)*6),dict(motors=(float('nan'),)*6),
    dict(joints=(0.,1.,0.,0.,0.,0.))])
def test_fault_or_unknown_state_cannot_auto_enable(change):
    with pytest.raises((ValueError,RuntimeError)):normal_boot(dict(boot(),**change),.095)


@pytest.mark.parametrize('width',[-.001,None,float('nan')])
def test_invalid_jaw_geometry_cannot_auto_restore(width):
    with pytest.raises(RuntimeError):normal_boot(boot(),width)


def test_normal_boot_preparation_initializes_once_without_motion():
    b=Bench(stopped=True);b.status=0;b.ctrl=0;b.mode=0
    b.q=b.motors=boot()['joints'];b.set_speed_percent=lambda value:b.calls.append(('speed',value))
    policy=BenchRestart(b,b.read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    policy.prepare_normal_boot(.095)
    assert b.calls.count('enable')==1
    assert b.calls.count('reset')==1 and 'home' not in b.calls
    assert b.enabled and (b.ctrl,b.mode)==(1,1)


@pytest.mark.parametrize('fault',['estop','moving','pose_change'])
def test_preparation_state_change_before_enable_stops_without_reset(fault):
    b=Bench(stopped=True);b.status=0;b.ctrl=0;b.mode=0;b.q=b.motors=boot()['joints']
    original=b.read
    def read(phase):
        s=original(phase)
        if b.t>10.2:
            if fault=='estop':return replace(s,arm_status=1)
            if fault=='moving':return replace(s,velocities=(.1,)*6)
            return replace(s,joints=(0.,1.,0.,0.,0.,0.))
        return s
    policy=BenchRestart(b,read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    with pytest.raises((RuntimeError,ValueError,TimeoutError)):policy.prepare_normal_boot(.095)
    assert not b.calls


@pytest.mark.parametrize('fault',[None,'collision','motion','estop'])
def test_default_recovery_normal_boot_has_no_prompts_and_no_retry(tmp_path,monkeypatch,fault):
    from tools import recover_home as entry
    monkeypatch.setattr(entry,'__file__',str(tmp_path/'tools/recover_home.py'))
    monkeypatch.setattr(sys,'argv',['recover_home.py','--execute'])
    monkeypatch.setattr(sys.stdin,'isatty',lambda:True)
    monkeypatch.setattr('builtins.input',lambda *_:pytest.fail('normal boot must not ask for typed confirmation'))
    initial=boot();prepared=False;calls=[]
    if fault=='estop':initial['arm_status']=1
    def run(cmd,check):
        nonlocal prepared
        calls.append(cmd);output=Path(cmd[cmd.index('--output')+1])
        if '--stage' not in cmd:
            output.write_text(json.dumps(dict(valid=fault!='collision')))
            return subprocess.CompletedProcess(cmd,0)
        stage=cmd[cmd.index('--stage')+1];execute='--execute' in cmd
        if stage=='restart-prepare':assert '--allow-normal-boot' in cmd
        else:assert '--require-existing-hold' in cmd
        state=dict(initial)
        if prepared:state.update(enabled=[True]*6,ctrl_mode=1,motion_mode=1,arm_status=0)
        rows=[dict(phase='INITIAL_FRESH_STATE',data=state),dict(phase='RESTART_GRIPPER_GEOMETRY',data=dict(width_m=.095))]
        if execute and stage=='restart-prepare':
            assert any('--stage' not in c for c in calls[:-1]),'must check path before enable'
            prepared=True
        if execute and stage=='restart-zero':
            if fault=='motion':
                output.write_text('');raise subprocess.CalledProcessError(2,cmd)
            rows.append(dict(phase='HOME_AND_TELEMETRY_HOLD_VERIFIED'))
        output.write_text('\n'.join(json.dumps(r)for r in rows));return subprocess.CompletedProcess(cmd,0)
    monkeypatch.setattr(entry.subprocess,'run',run)
    assert entry.main()==(0 if fault in (None,'estop') else 2)
    executions=[c for c in calls if '--execute' in c]
    assert len(executions)==(0 if fault=='collision' else 2)
    assert sum('--stage' in c and c[c.index('--stage')+1]=='restart-prepare' and '--execute' in c for c in calls)<=1


@pytest.mark.parametrize('angles',[
    (1.892,-2.2,2.068,1.812,27.971,-4.724),
    (.671,-2.710,2.482,-2.994,28.376,-1.390),
    (-2.006,-2.074,2.152,1.281,27.158,-5.640)])
def test_recorded_boundary_starts_recover_using_only_legal_sdk_targets(angles):
    from piper_l_task.lifecycle import bounded
    q=tuple(math.radians(x)for x in angles)
    state=dict(boot(),joints=q,motors=q)
    normal_boot(state,.0585)  # Actual width feeds collision geometry, not a 90mm gate.
    b=Bench(stopped=True);b.status=0;b.ctrl=0;b.mode=0;b.q=b.motors=q
    b.set_speed_percent=lambda value:b.calls.append(('speed',value))
    targets=[]
    def move_j(target):
        bounded(target);targets.append(tuple(target));b.q=b.motors=tuple(target)
    b.move_j=move_j
    policy=BenchRestart(b,b.read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    policy.prepare_normal_boot(.0585)
    policy.recover_segments()
    assert b.calls.count('reset')==1 and b.calls.count('enable')==1
    assert targets[0][1:3]==(0.,0.) and targets[-1]==(0.,)*6
    assert b.enabled


def test_unsupported_boot_pose_still_stops_before_control():
    q=tuple(math.radians(x)for x in (1.892,-2.2,2.068,1.812,27.971,-4.724))
    q=q[:1]+(math.radians(-10),)+q[2:]
    with pytest.raises(ValueError):normal_boot(dict(boot(),joints=q,motors=q),.0959)


@pytest.mark.parametrize('enabled',[False,True])
def test_recorded_folded_electronic_stop_reuses_one_sdk_reset(enabled):
    state=dict(boot(),enabled=[enabled]*6,arm_status=1,ctrl_mode=0,motion_mode=1)
    q=tuple(math.radians(v)for v in (-1.223,-2.696,2.562,2.981,28.539,-3.791))
    state.update(joints=q,motors=q);stopped_recovery(state,.1021)
    b=Bench(stopped=True);b.enabled=enabled;b.ctrl=0;b.mode=1;b.status=1;b.q=b.motors=q
    b.set_speed_percent=lambda value:b.calls.append(('speed',value))
    policy=BenchRestart(b,b.read,clock=lambda:b.t,sleep=b.sleep,emit=lambda *_:None,speed_percent=1)
    policy.prepare_normal_boot(.1021)
    assert b.calls.count('reset')==1 and b.calls.count('enable')==1
    assert 'home'not in b.calls and b.enabled and b.status==0


@pytest.mark.parametrize('change',[
    dict(driver_fault=True),dict(joint_fault=True),dict(teach_status=1),dict(ctrl_mode=2),
    dict(enabled=(True,False,True,True,True,True)),dict(arm_status=5),
    dict(velocities=(.1,)*6),dict(motors=(float('nan'),)*6),dict(joints=(0.,1.,0.,0.,0.,0.))])
def test_electronic_stop_does_not_permit_other_faults_or_unknown_pose(change):
    state=dict(boot(),enabled=[True]*6,arm_status=1,ctrl_mode=0,motion_mode=1)
    with pytest.raises((ValueError,RuntimeError)):stopped_recovery(dict(state,**change),.1021)


@pytest.mark.parametrize('failure',[None,'second_motion','resync_state','resync_collision'])
def test_recognized_first_target_syncs_once_without_input_and_replans(tmp_path,monkeypatch,failure):
    from tools import recover_home as entry
    from test_restart_signature import rows as signature_rows
    monkeypatch.setattr(entry,'__file__',str(tmp_path/'tools/recover_home.py'))
    monkeypatch.setattr(sys,'argv',['recover_home.py','--execute'])
    monkeypatch.setattr(sys.stdin,'isatty',lambda:True)
    monkeypatch.setattr('builtins.input',lambda *_:pytest.fail('automatic sync must not request typed support answers'))
    calls=[];prepared=False;first_failed=False;syncs=0
    def run(cmd,check):
        nonlocal prepared,first_failed,syncs
        calls.append(cmd);output=Path(cmd[cmd.index('--output')+1]);executing='--execute'in cmd
        if '--stage'not in cmd:
            valid=not(failure=='resync_collision' and first_failed)
            output.write_text(json.dumps(dict(valid=valid)));return subprocess.CompletedProcess(cmd,0)
        stage=cmd[cmd.index('--stage')+1];resync='--restart-resync-evidence'in cmd
        if resync and failure=='resync_state':raise subprocess.CalledProcessError(2,cmd)
        state=boot()
        if prepared:state.update(enabled=[True]*6,ctrl_mode=1,motion_mode=1)
        rows=[dict(phase='INITIAL_FRESH_STATE',data=state),dict(phase='RESTART_GRIPPER_GEOMETRY',data=dict(width_m=.095))]
        if stage=='restart-prepare' and executing:
            prepared=True
            if resync:
                syncs+=1
                assert any('before_resync_collision'in str(x)for c in calls[:-1]for x in c)
        if stage=='restart-zero' and executing:
            if not first_failed or failure=='second_motion':
                first_failed=True;output.write_text('\n'.join(json.dumps(r)for r in rows+signature_rows()))
                raise subprocess.CalledProcessError(2,cmd)
            assert any('plan_start_collision_1'in str(x)for c in calls[:-1]for x in c)
            rows.append(dict(phase='HOME_AND_TELEMETRY_HOLD_VERIFIED'))
        output.write_text('\n'.join(json.dumps(r)for r in rows));return subprocess.CompletedProcess(cmd,0)
    monkeypatch.setattr(entry.subprocess,'run',run)
    assert entry.main()==(0 if failure is None else 2)
    assert syncs==(0 if failure in ('resync_state','resync_collision')else 1)
    assert sum('--restart-resync-evidence'in c and '--execute'in c for c in calls)<=1
