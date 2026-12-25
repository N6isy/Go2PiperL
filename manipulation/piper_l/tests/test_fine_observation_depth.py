import copy
import numpy as np
import pytest
from piper_l_task.fine_observation_depth import adjust,verify


def scene():
    tcp=np.diag([1.,-1.,-1.,1.]);tcp[:3,3]=[0,0,.13]
    hand=np.eye(4);hand[2,3]=-.14
    profile=dict(flange_from_camera_optical=hand.tolist(),depth_multiplier=1.02,valid_raw_depth_m=[.209,.269])
    report=dict(status='GEOMETRY_PROPOSAL_ONLY',target_class='yellow_cube',
        table=dict(normal=[0,0,1]),object_geometry=dict(surface_center_m=[0,0,.05],axis=[1,0,0],width_m=.05),
        candidates=[dict(pregrasp=tcp.tolist(),grasp=tcp.tolist(),lift=tcp.tolist())])
    return report,profile


def test_distance_is_derived_from_sensor_interval_not_a_fixed_world_position():
    report,profile=scene();original=copy.deepcopy(report)
    result=adjust(report,np.eye(4),profile);candidate=result['candidates'][0]
    assert candidate['fine_observation_depth']['predicted_raw_depth_range_m']==pytest.approx([.239,.239])
    assert .065<=candidate['fine_observation_depth']['clearance_m']<=.12
    assert candidate['grasp']==original['candidates'][0]['grasp']
    assert report==original
    shift=np.array([.1,-.2,.07]);moved=copy.deepcopy(report)
    moved['object_geometry']['surface_center_m']=(np.array(report['object_geometry']['surface_center_m'])+shift).tolist()
    pose=np.array(moved['candidates'][0]['pregrasp']);pose[:3,3]+=shift;moved['candidates'][0]['pregrasp']=pose.tolist()
    adjusted=np.array(adjust(moved,np.eye(4),profile)['candidates'][0]['pregrasp'])
    assert adjusted[:3,3]==pytest.approx(np.array(candidate['pregrasp'])[:3,3]+shift)


def test_distance_cannot_be_satisfied_by_widening_the_clearance_or_sensor_range():
    report,profile=scene();profile['flange_from_camera_optical'][2][3]=0.
    with pytest.raises(ValueError,match='outside calibrated'):adjust(report,np.eye(4),profile)
    assert profile['valid_raw_depth_m']==[.209,.269]


def test_compiler_must_recheck_actual_endpoint_not_just_request():
    report,profile=scene();candidate=adjust(report,np.eye(4),profile)['candidates'][0]
    endpoint=np.array(candidate['pregrasp']);endpoint[2,3]-=.1
    with pytest.raises(ValueError,match='outside calibrated'):verify(report,endpoint,np.eye(4),profile)
