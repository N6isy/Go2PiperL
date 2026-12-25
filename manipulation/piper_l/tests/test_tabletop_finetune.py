import math
import numpy as np
import pytest
from piper_l_task.model import PiperLModel
from piper_l_task.tabletop_finetune import correction


def setup_scene():
    tcp=np.eye(4);tcp[2,3]=.1425
    model=PiperLModel(flange_from_tcp=tcp)
    q=np.radians([95,110.6,-92.5,1,75.4,97.7])
    center=model.fk(q)[:3,3]+[0,.036,-.09]
    return model,q,center


def test_horizontal_correction_is_capped_and_does_not_descend():
    model,q,top=setup_scene();r=correction(model,q,top,[0,0,1])
    assert r['error_m']==pytest.approx(.036)
    start=model.fk(q)[:3,3];end=np.array(r['end_tcp_base_m'])
    assert end[1]-start[1]==pytest.approx(.012,abs=.001)
    assert end[2]==pytest.approx(start[2],abs=.001)
    previous=q
    for target in r['commands']:
        assert np.max(np.abs(np.array(target)-previous))<=math.radians(1)+1e-8
        previous=target
    assert r['minimum_clearance_m']>=.089


def test_close_target_stops_without_motion():
    model,q,top=setup_scene();top=model.fk(q)[:3,3]+[.002,0,-.09]
    assert correction(model,q,top,[0,0,1])['commands']==[]


def test_stream_finetune_preserves_small_fixed_axis_without_pose_snap():
    model,q,_=setup_scene();q[3]=math.radians(-.09)
    start=model.fk(q)[:3,3];top=start+[0,.02,-.10]
    result=correction(model,q,top,[0,0,1],preserve_precision=True)
    assert result['commands']
    assert all(v[3]==pytest.approx(q[3]) for v in result['commands'])
    endpoint=np.array(result['end_tcp_base_m'])
    assert np.linalg.norm(endpoint-(start+[0,.012,0]))<.001


def test_rejects_large_error_or_insufficient_vertical_clearance():
    model,q,top=setup_scene()
    with pytest.raises(ValueError,match='60mm'):correction(model,q,top+[0,.1,0],[0,0,1])
    with pytest.raises(ValueError,match='55..150'):correction(model,q,top+[0,0,.06],[0,0,1])
