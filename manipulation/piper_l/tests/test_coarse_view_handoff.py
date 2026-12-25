"""Real recorded Go2 observation geometry, pure offline policy checks."""
import copy
import json
import math
import sys
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from piper_l_task.coarse_view_handoff import decision
from piper_l_task.geometry import transform
from piper_l_task.model import PiperLModel

ROOT=Path(__file__).parents[1]
Q=[-1.7557488676287358,1.1923740383774861,-1.1678696156794857,
   0.08424704299376629,1.2615414366340214,-0.22910937090929565]


def case(monkeypatch):
    hand=json.loads((ROOT/'config/hand_eye_20261024.json').read_text())
    camera=PiperLModel(flange_from_tcp=np.eye(4)).fk(Q)@transform(hand['flange_from_camera_optical'])
    # Stub ONLY missing sibling D1 package in isolated test environment; the
    # camera matrix comes from the actual PiPER FK and current hand-eye fit.
    mod=ModuleType('piper_l_task.tabletop')
    mod.camera_transform=lambda *a:camera
    monkeypatch.setitem(sys.modules,mod.__name__,mod)
    import piper_l_task.object_profiles as profiles
    monkeypatch.setattr(profiles,'profiles',lambda: {
        'yellow_cube':{'height_m':.05,'width_m':.05},
        'zucchini':{'height_m':.03312,'width_m':.04,'length_m':.15},
    })
    k=hand['color_intrinsics']
    meta={'intrinsics':k,'camera':{'serial_number':hand['camera_serial']}}
    sample=dict(kind='STATIONARY_TABLETOP_RGBD',units='m_rad',
        joints_rad=Q,stationary_span_s=.595,max_stationary_range_deg=.11459,
        joint_camera_max_delta_s=.00098,camera_stamp_s=1794989011.1160016)
    hint=dict(kind='PIPER_L_COARSE_VIEW_HINT',status='VIEWPOINT_HINT_ONLY',
        target_class='yellow_cube',grasp_geometry_valid=False,actual_start_joints_rad=Q,
        gripper_width_m=.095,cube_size_m=.05,uncertainty_radius_m=.05,
        camera_stamp_s=sample['camera_stamp_s'],
        table={'normal':[.09660186378041179,-.058654303689199556,.993593353728217],
               'offset_m':.14053170945940982},
        object_geometry={'surface_center_m':[-.07999283274598963,-.27941843759217955,-.09983294096097456]},
        observation_target_base_m=[-.08240787934049992,-.27795207999994953,-.12467277480417999])
    return sample,meta,hand,hint,camera


def test_recorded_go2_top_view_is_already_usable_no_redundant_second_view(monkeypatch):
    s,m,hand,hint,_=case(monkeypatch)
    result=decision(s,m,hand,hint)
    assert result['status']=='USE_CURRENT_VIEW'
    assert result['target_depth_m']==pytest.approx(.53238,abs=.001)
    assert result['target_center_pixel']==pytest.approx([777.,494.],abs=.5)
    assert result['camera_gravity_angle_deg']<.2
    assert 6.<result['camera_table_angle_deg']<7.
    assert result['grasp_geometry_valid'] is False
    assert result['hardware_execution_permitted'] is False


def test_recorded_go2_view_refuses_second_view_skip_if_target_offscreen(monkeypatch):
    s,m,hand,hint,_=case(monkeypatch)
    hint['observation_target_base_m']=[-.1,0.4,-.1247]
    result=decision(s,m,hand,hint)
    assert result['status']=='PLAN_SECOND_VIEW'
    assert any('image' in reason for reason in result['reasons'])


def test_view_integrity_mismatch_is_not_silently_fallback(monkeypatch):
    s,m,hand,hint,_=case(monkeypatch)
    altered=copy.deepcopy(hint);altered['camera_stamp_s']+=.01
    with pytest.raises(ValueError,match='fresh RGB-D'):
        decision(s,m,hand,altered)
    altered=copy.deepcopy(hint);altered['actual_start_joints_rad'][0]+=.01
    with pytest.raises(ValueError,match='measured joints'):
        decision(s,m,hand,altered)


def test_distant_top_view_is_not_reused(monkeypatch):
    s,m,hand,hint,_=case(monkeypatch)
    hint['observation_target_base_m'][2]-=.15
    r=decision(s,m,hand,hint)
    assert r['status']=='PLAN_SECOND_VIEW'
    assert any('distance' in x for x in r['reasons'])


def test_tilted_camera_requests_second_view(monkeypatch):
    s,m,hand,hint,cam=case(monkeypatch)
    from scipy.spatial.transform import Rotation
    cam[:3,:3]=Rotation.from_euler('x',15,degrees=True).as_matrix()@cam[:3,:3]
    r=decision(s,m,hand,hint)
    assert r['status']=='PLAN_SECOND_VIEW'
    assert any('vertical' in x for x in r['reasons'])


def test_in_frame_zucchini_reuses_top_view_without_blind_uncertainty_inflation(monkeypatch):
    s,m,hand,hint,_=case(monkeypatch)
    hint.update(target_class='zucchini',cube_size_m=.03312,uncertainty_radius_m=.15)
    n=np.asarray(hint['table']['normal'],float)
    n/=np.linalg.norm(n)
    top=np.asarray(hint['object_geometry']['surface_center_m'],float)
    top=top-(float(top@n+hint['table']['offset_m'])-.03312)*n
    hint['object_geometry']['surface_center_m']=top.tolist()
    r=decision(s,m,hand,hint)
    assert r['status']=='USE_CURRENT_VIEW'
