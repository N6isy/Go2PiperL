import copy
import json
import math
import runpy
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from piper_l_task.model import PiperLModel
from piper_l_task.side_observation import folded_path,SHORT_OPERATION
from piper_l_task.sdk_native_linear_short import validate,run,require_hardware_ready
from piper_l_task.sdk_native_motion import command_fingerprint
from piper_l_task.lifecycle import Snapshot

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def prepared():
    tcp=np.array(json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    model=PiperLModel(flange_from_tcp=tcp)
    flange=PiperLModel(flange_from_tcp=np.eye(4))
    # Fake SDK FK is mathematical, as the real SDK is: allow evaluating an
    # inverse infinitesimally outside limits for diagnosis, never for control.
    flange.validate=lambda q:np.array(q,dtype=float)
    def pose(t):return list(t[:3,3])+Rotation.from_matrix(t[:3,:3]).as_euler('xyz').tolist()
    def to_flange(p):
        t=np.eye(4);t[:3,:3]=Rotation.from_euler('xyz',p[3:]).as_matrix();t[:3,3]=p[:3]
        return pose(t@np.linalg.inv(tcp))
    sdk=SimpleNamespace(fk=lambda q:pose(flange.fk(q)),tcp_to_flange=to_flange)
    start=[0.]*6
    p=dict(purpose='TRAJECTORY_STREAM_SHORT_COMMISSIONING',operation=SHORT_OPERATION,
        execution_mode='timed_stream',start_joints_rad=start,command_joints_rad=folded_path(start,'left',short=True))
    prepare=runpy.run_path(str(ROOT/'tools/prepare_sdk_native_linear_short.py'))['prepare']
    return prepare(p,model,sdk),sdk


def test_bounded_ik_is_vertical_out_and_back_with_constant_orientation(prepared):
    p,sdk=prepared
    a,b=validate(p,sdk)
    assert a['api']==b['api']=='move_l'
    assert a['target'][2]-b['target'][2]==pytest.approx(.005,abs=1e-6)
    assert max(abs(a['target'][i]-b['target'][i])for i in (0,1,3,4,5))<1e-6
    assert b['goal_joints_rad']==[0.]*6
    assert len(p['command_joints_rad'])==20


def test_target_edit_cannot_be_hidden_by_recomputing_command_hash(prepared):
    p,sdk=prepared;r=p['native_short_requests'][0]
    r['target'][2]+=.01;r['command_sha256']=command_fingerprint(r)
    with pytest.raises(ValueError,match='SDK endpoint FK'):validate(p,sdk)


def test_wrong_distance_and_unbounded_joint_path_are_rejected(prepared):
    p,sdk=prepared;bad=copy.deepcopy(p);bad['cartesian_test_distance_m']=.01
    with pytest.raises(ValueError,match='5mm'):validate(bad,sdk)
    p['command_joints_rad'][0][4]=math.radians(10)
    with pytest.raises(ValueError,match='envelope'):validate(p,sdk)


def test_zero_return_is_rejected_before_any_native_control(prepared):
    from piper_l_task.sdk_native_motion import execute
    p,sdk=prepared;a,b=validate(p,sdk)
    assert a['encoded_endpoint_check']['status']=='PASS'
    assert b['backend']=='native_blocked'
    assert b['encoded_endpoint_check']['status'] in ('REJECTED','UNVERIFIED')
    # Changing a backend label cannot turn rejected geometry into permission.
    b['backend']='sdk_native'
    with pytest.raises(ValueError,match='endpoint check missing/failed'):
        execute(object(),b,None,authorize=lambda _:True)


def test_failed_hardware_entry_is_blocked_before_control(prepared,monkeypatch):
    p,sdk=prepared
    monkeypatch.setattr('piper_l_task.sdk_geometry.geometry',lambda:sdk)
    with pytest.raises(ValueError,match='0x04'):require_hardware_ready()
    # No policy attributes may be used before the failed qualification gate.
    with pytest.raises(ValueError,match='0x04'):run(object(),p)


def test_hardware_protection_message_preserves_actual_status():
    from dataclasses import replace
    from piper_l_task.bench_home import healthy
    s=Snapshot((10.,)*16,(0.,)*6,(0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=2)
    with pytest.raises(RuntimeError,match='0x04.*TARGET_POS_EXCEEDS_LIMIT'):
        healthy(replace(s,arm_status=4))
