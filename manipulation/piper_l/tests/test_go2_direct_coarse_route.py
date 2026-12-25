"""Offline orchestration: skip unnecessary second top move on a valid live view."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

from tools import run_d1_top_observation as runner


def test_valid_current_top_view_routes_straight_to_checked_no_contact(monkeypatch,tmp_path):
    calls=[]
    observation=dict(kind='STATIONARY_TABLETOP_RGBD',joints_rad=[0]*6,camera_stamp_s=1.)
    hint=dict(actual_start_joints_rad=[0]*6,camera_stamp_s=1.)
    monkeypatch.setattr('piper_l_task.coarse_view_handoff.decision',lambda *args:
        dict(status='USE_CURRENT_VIEW',target_depth_m=.53,hardware_execution_permitted=False))
    def fake_run(command,**kw):
        command=[str(x) for x in command]
        script=Path(command[1]).name
        calls.append((script,command))
        if script=='collect_hand_eye_sample.py':
            folder=Path(command[command.index('--output')+1]);folder.mkdir()
            (folder/'sample.json').write_text(json.dumps(observation))
            (folder/'metadata.json').write_text(json.dumps({'intrinsics':{}}))
        if script=='prepare_top_observation_hint.py':
            folder=Path(command[command.index('--output')+1]);folder.write_text(json.dumps(hint))
        if script=='resume_cube_no_contact.py':
            folder=Path(command[command.index('--output')+1]);folder.mkdir()
            (folder/'result.json').write_text(json.dumps(dict(status='COARSE_HELD_NO_DESCENT',camera_profile='current.camera.json')))
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(runner.subprocess,'run',fake_run)
    out=tmp_path/'direct'
    record=tmp_path/'record.json';record.write_text('{}')
    monkeypatch.setattr(sys,'argv',['run_d1_top_observation.py','--camera-profile',str(tmp_path/'camera.json'),
        '--sdk-python','/usr/bin/python3','--sdk-site','/tmp/sdk','--vision-python','/usr/bin/python3',
        '--stream-record',str(record),'--sdk-checked-waypoints','--object','yellow_cube',
        '--output',str(out),'--stop-after-coarse','--execute',
        '--confirm','SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT'])
    runner.main()
    scripts=[name for name,_ in calls]
    assert scripts==['collect_hand_eye_sample.py','analyze_tabletop.py',
                     'prepare_top_observation_hint.py','resume_cube_no_contact.py']
    args=dict(calls)['resume_cube_no_contact.py']
    assert '--from-live-top-view' in args
    assert '--sdk-checked-waypoints' in args
    assert '--stop-after-coarse' in args
    assert 'run_tabletop_planning.py' not in scripts
    assert json.loads((out/'result.json').read_text())['status']=='COARSE_VIEW_REUSED_AND_NO_CONTACT_SEQUENCE_RETURNED'
