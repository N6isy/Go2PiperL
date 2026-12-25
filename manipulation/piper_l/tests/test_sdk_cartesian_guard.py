import math
from types import SimpleNamespace

import pytest
from piper_l_task.sdk_cartesian_guard import check_endpoint,encoded_pose


def geometry():
    return SimpleNamespace(fk=lambda q:[q[1]+.073061068,q[2]-.2,q[0]+.3,q[3],q[4],q[5]])


def test_quantized_position_can_require_negative_J2_at_legal_zero():
    sdk=geometry();seed=[0.,0.,-.1,0.,.1,0.];target=sdk.fk(seed)
    report=check_endpoint(target,seed,sdk)
    assert report['status']=='REJECTED'
    assert report['local_inverse_joints_rad'][1]<0
    assert report['violations'][0]['joint']==2
    assert report['hardware_execution_permitted'] is False
    assert seed==[0.,0.,-.1,0.,.1,0.]  # no limit clamping or target edits


def test_interior_encoded_endpoint_pass_is_not_a_firmware_permit():
    sdk=geometry();seed=[0.,.1,-.1,0.,.1,0.]
    report=check_endpoint(sdk.fk(seed),seed,sdk)
    assert report['status']=='PASS'
    assert report['firmware_ik_verified'] is False
    assert report['hardware_execution_permitted'] is False


def test_nonfinite_or_incomplete_coordinates_are_rejected():
    for p in ([0]*5,[0,0,math.nan,0,0,0]):
        with pytest.raises(ValueError):encoded_pose(p)


def test_locally_unreachable_pose_is_unverified_without_control():
    sdk=SimpleNamespace(fk=lambda q:[0.]*6)
    report=check_endpoint([.1,0,0,0,0,0],[0.]*6,sdk)
    assert report['status']=='UNVERIFIED'
