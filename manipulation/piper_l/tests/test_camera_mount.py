import importlib.util
import json
from pathlib import Path

import pytest
pytest.importorskip('manifold3d',reason='optional CAD environment required')
pytest.importorskip('trimesh',reason='optional CAD environment required')

ROOT=Path(__file__).parents[1]
spec=importlib.util.spec_from_file_location('mount_cad',ROOT/'hardware/camera_mount/build_mount.py')
cad=importlib.util.module_from_spec(spec);spec.loader.exec_module(cad)


@pytest.fixture(scope='module')
def design():
    p=json.loads((cad.HERE/'parameters.json').read_text())
    return p,cad.build(p)


def test_no_fake_measured_mount_or_live_calibration(design):
    p,_=design
    assert not p['arm_attachment_measured'] and not p['camera_mount_measured']
    assert json.loads((ROOT/'config/task.json').read_text())['calibration']['flange_from_camera_optical'] is None


def test_all_parts_are_closed_connected_positive_volume(design):
    _,parts=design
    for solid in parts.values():
        m=cad.mesh(solid)
        assert m.is_watertight and m.volume > 0 and len(m.split()) == 1


@pytest.mark.parametrize('angle',[10,20,30,40])
def test_candidate_parts_have_no_volume_overlap_at_lock_angles(design,angle):
    p,parts=design;fixed,moving,_=parts.values()
    assert (fixed ^ moving.rotate((-angle,0,0)).translate((0,0,p['pivot_height']))).volume() < .001


def test_camera_proxy_does_not_interpenetrate_bracket(design):
    p,parts=design;fixed,moving,_=parts.values()
    proxy=cad.box((90,25,25),(0,55.5,22))
    assert (proxy ^ moving).volume() < .001
    for angle in p['pitch_detents_deg']:
        assert (fixed ^ proxy.rotate((-angle,0,0)).translate((0,0,p['pivot_height']))).volume() < .001
