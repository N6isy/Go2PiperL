import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from piper_l_task.camera_collision import housing
from piper_l_task.geometry import rotation_from_up
from piper_l_task.offline_scene import descriptions

ROOT=Path(__file__).resolve().parents[1]


def test_actual_tcp_and_mount_enter_the_robot_collision_model():
    he=json.loads((ROOT/'config/hand_eye_20261024.json').read_text())
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    mesh=dict(name='wrist_camera_mount',parent_frame='link6',
        mesh_file=str(ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl'),
        fixed_mount_contacts=['link6','flange_link','gripper_base','wrist_d435i_housing'])
    urdf,srdf=descriptions(tcp,dict(boxes=[housing(he['flange_from_camera_optical'])],meshes=[mesh]))
    robot=ET.fromstring(urdf);semantic=ET.fromstring(srdf)
    assert robot.find("link[@name='wrist_camera_mount']/collision/geometry/mesh") is not None
    assert robot.find("link[@name='wrist_d435i_housing']/collision/geometry/box") is not None
    assert robot.find("joint[@name='synthetic_offline_tcp']/origin").get('xyz')=='0.0 0.0 0.1425'
    contacts=[x.get('link1') for x in semantic.findall('disable_collisions') if x.get('link2')=='wrist_camera_mount']
    assert set(contacts)=={'link6','flange_link','gripper_base','wrist_d435i_housing'}
    mesh['fixed_mount_contacts']=['link3']
    with pytest.raises(ValueError):descriptions(tcp,dict(boxes=[],meshes=[mesh]))


def test_camera_body_and_bracket_registration_are_explicitly_bounded():
    he=json.loads((ROOT/'config/hand_eye_20261024.json').read_text())
    body=housing(he['flange_from_camera_optical'])
    assert body['dimensions_m']==[.03505,.100,.035]
    assert body['physical_mount_envelope_verified'] is False
    registered=json.loads((ROOT/'vendor/camera_mount_registered/registration.json').read_text())
    assert registered['gripper_bounds_max_error_m']<.003
    assert registered['camera_center_discrepancy_m']<.010
    assert registered['compound_camera_and_gripper_parts_excluded'] is True


@pytest.mark.parametrize('n',[[0,0,1],[.01,-.02,.999],[0,0,-1]])
def test_table_rotation_has_no_unconstrained_yaw_warning(n):
    r=rotation_from_up(n)
    assert np.allclose(r@[0,0,1],np.array(n)/np.linalg.norm(n))
    assert np.linalg.det(r)==pytest.approx(1.)
