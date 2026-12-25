"""Actual stock CAD contacts and rejection of the wrong finger/body surfaces."""
import numpy as np
import pytest
import json
from pathlib import Path
from piper_l_task.finger_contact_geometry import patch_distance,distal_contact_witness
from piper_l_task.tool_geometry import stock_gripper_geometry


def test_recorded_zucchini_toe_contact_is_on_stock_mesh():
    width=.0287680163166
    tcp=stock_gripper_geometry(width)['flange_from_tcp']
    point=[-.00164815063,-.019972633336,-.000239361388]
    assert patch_distance(point,width,1,tcp)==pytest.approx(.000239361,abs=1e-7)
    assert patch_distance(point,width,2,tcp)>.02


def test_cad_patch_rejects_finger_back_and_base():
    width=.05;tcp=stock_gripper_geometry(width)['flange_from_tcp']
    assert patch_distance([0,.025,-.007],width,2,tcp)<1e-6
    assert patch_distance([0,.025,-.007],width,1,tcp)>.04
    assert patch_distance([0,.050,-.007],width,2,tcp)>.005


@pytest.mark.parametrize('index,point,depth',[
    (1,[-.01046396318,-.01651164043,-.00797185059],.001770881812),
    (2,[-.00965028998,.01450102334,-.00530406617],.001941245891)])
def test_recorded_tight_grasp_contacts_use_actual_toe_flanks(index,point,depth):
    width=.0209;tcp=stock_gripper_geometry(width)['flange_from_tcp']
    assert distal_contact_witness(point,width,index,tcp) is not None
    assert distal_contact_witness(point,width,3-index,tcp) is None
    base=list(point);base[2]=-.06
    assert distal_contact_witness(base,width,index,tcp) is None
    distant=list(point);distant[0]=.1
    assert distal_contact_witness(distant,width,index,tcp) is None


def test_recorded_fcl_vertices_require_a_stock_cad_witness_in_target_material():
    from piper_l_task.cube_contact import CubeContactModel
    data=json.loads((Path(__file__).parent/'fixtures/zucchini_tight_contact.json').read_text())
    policy=CubeContactModel(data['cube'],data['grasp_tcp'])
    for case in data['cases']:
        c=case['contact'];args=(case['phase'],c['bodies'],c['position'],c['depth'],data['grasp_tcp'],case['width_m'])
        assert policy.expected_contact(*args)
        # A body pair alone never exempts an unrelated remote contact or large
        # penetration; the target and finite distal CAD witness must both match.
        far=np.asarray(c['position'])+[.2,0,0]
        assert not policy.expected_contact(case['phase'],c['bodies'],far,c['depth'],data['grasp_tcp'],case['width_m'])
        assert not policy.expected_contact(case['phase'],c['bodies'],c['position'],.01,data['grasp_tcp'],case['width_m'])


def test_ellipsoid_mesh_error_is_derived_from_enclosure_not_contact_log():
    import math
    from piper_l_task.object_shapes import enclosure_error,ELLIPSOID_BANDS
    body=dict(shape='ellipsoid',dimensions_m=[.15,.04,.03312])
    error=enclosure_error(body,.002)
    assert error==pytest.approx((.075+.002)*(1/math.cos(math.pi/ELLIPSOID_BANDS)-1))
    scaled=dict(shape='ellipsoid',dimensions_m=[.30,.08,.06624])
    assert enclosure_error(scaled,.004)==pytest.approx(2*error)
    assert enclosure_error(dict(shape='box',dimensions_m=[.15,.04,.03312]),.002)==0.

