import copy
import math
import numpy as np
import pytest
from piper_l_task.local_table_reference import prepare,check_domain
from piper_l_task.height_calibration import _checked_table_points


def scene():
    planes=[dict(normal=[0,0,1],offset_m=0,support_ratio=.999,p95_residual_m=.001,points=1000) for _ in range(2)]
    poses=[np.eye(4),np.eye(4)]
    for p in poses:p[2,3]=.174
    samples=[dict(kind='STATIONARY_TABLETOP_RGBD',joints_rad=[0]*6,max_stationary_range_deg=0,camera_stamp_s=t) for t in (100,101)]
    return planes,poses,samples


def test_independent_manual_height_and_distinct_repeated_views_are_required():
    planes,poses,samples=scene();ref=prepare(planes,poses,samples,.175)
    assert ref['predicted_vertical_heights_m']==pytest.approx([.174,.174])
    assert ref['hardware_execution_permitted'] is False
    assert ref['physical_full_pose_verified'] is False
    with pytest.raises(ValueError,match='ruler'):prepare(planes,poses,samples,.184)
    samples[1]['camera_stamp_s']=100
    with pytest.raises(ValueError,match='different stationary'):prepare(planes,poses,samples,.175)


@pytest.mark.parametrize('fault',['support','residual','points','plane_normal','moving','nonfinite'])
def test_local_reference_does_not_turn_bad_geometry_into_a_pass(fault):
    planes,poses,samples=scene()
    if fault=='support':planes[0]['support_ratio']=.8
    elif fault=='residual':planes[0]['p95_residual_m']=.01
    elif fault=='points':planes[0]['points']=20
    elif fault=='plane_normal':planes[0]['normal']=[0,0,-1]
    elif fault=='moving':samples[1]['joints_rad'][0]=.1
    else:planes[0]['offset_m']=float('nan')
    with pytest.raises(ValueError):prepare(planes,poses,samples,.175)


def test_session_reference_expires_and_does_not_extrapolate_to_other_views():
    planes,poses,samples=scene();ref=prepare(planes,poses,samples,.175)
    ref.update(created_wall_s=100,boot_id='boot')
    check_domain(ref,poses[0],now=101,boot_id='boot')
    for now,boot in ((3701,'boot'),(101,'new_boot')):
        with pytest.raises(ValueError):check_domain(ref,poses[0],now=now,boot_id=boot)
    changed=poses[0].copy();changed[0,3]+=.07
    with pytest.raises(ValueError,match='extrapolation'):check_domain(ref,changed,now=101,boot_id='boot')
    changed=poses[0].copy();a=math.radians(6);changed[:2,:2]=[[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]]
    with pytest.raises(ValueError):check_domain(ref,changed,now=101,boot_id='boot')


def test_live_depth_keeps_the_same_support_and_residual_gates():
    pts=np.zeros((200,3));pts[:,2]=.001
    _checked_table_points(pts,np.array([0,0,1]),0,assumption='local',source='test')
    pts[:,2]=.01
    with pytest.raises(ValueError,match='disagrees'):
        _checked_table_points(pts,np.array([0,0,1]),0,assumption='local',source='test')
