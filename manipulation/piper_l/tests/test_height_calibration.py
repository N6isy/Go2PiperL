import copy
import hashlib
import json
import numpy as np
import pytest
from piper_l_task.height_calibration import apply_near_depth,refine_hand_eye,read_profile
from piper_l_task.height_calibration import checked_registered_table


def fixture():
    H=np.eye(4);H[:3,3]=[-.07,.04,.032]
    C=H.copy();C[2,3]+=.0088
    k=dict(fx=913.,fy=913.,cx=634.,cy=378.,width=1280,height=720)
    profile=dict(camera_serial='camera',color_intrinsics=k,factory_depth_scale_m=.001,
        original_flange_from_camera_optical=H.tolist(),flange_from_camera_optical=C.tolist(),
        depth_multiplier=1.0229,valid_raw_depth_m=[.2,.28],maximum_tool_tilt_deg=5)
    meta=dict(camera={'serial_number':'camera'},intrinsics=k.copy(),depth_scale_m=.001)
    sample=dict(joints_rad=np.radians([88.832,116.807,-102.036,1.101,78.821,1.076]).tolist())
    return profile,meta,sample


def test_near_depth_scale_has_metric_effect_and_does_not_extrapolate():
    p,m,s=fixture();raw=np.full((20,20),250,np.uint16);raw[0,:2]=[100,350]
    depth=apply_near_depth(raw,m,s,p)
    assert depth[1,1]==pytest.approx(.255725)
    assert np.isnan(depth[0,:2]).all()
    assert raw[1,1]==250


@pytest.mark.parametrize('fault',['camera','intrinsics','units','tilt'])
def test_profile_cannot_be_used_for_a_different_sensor_or_unchecked_pose(fault):
    p,m,s=fixture()
    if fault=='camera':m['camera']['serial_number']='different'
    if fault=='intrinsics':m['intrinsics']['fx']+=1
    if fault=='units':m['depth_scale_m']=.002
    if fault=='tilt':s['joints_rad']=[0.]*6
    with pytest.raises(ValueError):apply_near_depth(np.full((20,20),250,np.uint16),m,s,p)


def test_only_axial_refinement_preserves_rotation_and_execution_block():
    p,_,_=fixture();old=dict(flange_from_camera_optical=p['original_flange_from_camera_optical'],hardware_execution_permitted=False)
    result=refine_hand_eye(old,p)
    assert result['physical_height_verified']
    assert result['physical_point_accuracy_verified'] is False
    assert result['hardware_execution_permitted'] is False
    np.testing.assert_array_equal(np.array(result['flange_from_camera_optical'])[:3,:3],np.eye(3))
    assert old['flange_from_camera_optical']==p['original_flange_from_camera_optical']
    bad=copy.deepcopy(p);bad['flange_from_camera_optical'][0][3]+=.001
    with pytest.raises(ValueError):refine_hand_eye(old,bad)


def test_changing_physical_evidence_invalidates_the_profile(tmp_path):
    data=tmp_path/'source.json';data.write_text('{}')
    p=dict(kind='NEAR_FIELD_AXIAL_HEIGHT_CALIBRATION',independent_height_pass=True,
        independent_depth_pass=True,original_numeric_held_out_pass=True,hardware_execution_permitted=False,
        source_sha256={'source.json':hashlib.sha256(data.read_bytes()).hexdigest()})
    profile=tmp_path/'profile.json';profile.write_text(json.dumps(p));assert read_profile(profile,tmp_path)==p
    data.write_text('{"changed":true}')
    with pytest.raises(ValueError,match='source changed'):read_profile(profile,tmp_path)


def test_registered_table_requires_live_depth_agreement():
    plane=dict(normal=[0,0,1],offset_m=.02,held_out_pass=True)
    pts=np.zeros((200,3));pts[:,2]=-.019
    assert checked_registered_table(pts,plane)['median_signed_residual_m']==pytest.approx(.001)
    # A moved table/base, or foreground samples, must not be forced onto the reference.
    pts[:,2]+=.01
    with pytest.raises(ValueError,match='disagrees'):checked_registered_table(pts,plane)
    pts[:,2]=-.02;pts[:20,2]=.03
    with pytest.raises(ValueError,match='disagrees'):checked_registered_table(pts,plane)
    with pytest.raises(ValueError,match='insufficient'):checked_registered_table(pts[:10],plane)
