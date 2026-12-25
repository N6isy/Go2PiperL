import json
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.d1_perception import load_model_profile
from piper_l_task.d1_perception import finetune_policy
from piper_l_task.object_grasp import geometry


def test_three_object_models_are_explicit_and_hash_checked():
    assert Path(load_model_profile('yellow_cube')['resolved_model_file']).name=='mcislab_trash_collect.pt'
    assert Path(load_model_profile('bowl')['resolved_model_file']).name=='mcislab_trash_collect.pt'
    assert Path(load_model_profile('zucchini')['resolved_model_file']).name=='paper_objects_dev_best.pt'
    assert load_model_profile('bowl')['inference_image_size']==640
    with pytest.raises(ValueError):load_model_profile('unknown')


def test_model_tampering_fails_closed(tmp_path):
    root=tmp_path/'piper';(root/'config').mkdir(parents=True)
    weights=tmp_path/'runtime/perception_runtime_v1/weights';weights.mkdir(parents=True)
    (weights/'test.pt').write_bytes(b'wrong')
    data=dict(schema_version=1,profiles=dict(bowl=dict(model_file='../runtime/perception_runtime_v1/weights/test.pt',model_sha256='0'*64)))
    (root/'config/d1_model_profiles.json').write_text(json.dumps(data))
    with pytest.raises(ValueError,match='hash changed'):load_model_profile('bowl',root)

def test_d1_class_specific_finetune_limits_are_read_from_source():
    cube=finetune_policy('yellow_cube');zucchini=finetune_policy('zucchini')
    assert cube==dict(gain=.4,step_m=.008,max_total_m=.035,max_corrections=8)
    assert zucchini==dict(gain=.4,step_m=.008,max_total_m=.020,max_corrections=5)


@pytest.mark.parametrize('target',['bowl','zucchini'])
@pytest.mark.parametrize('observed_radius',[.0572,.061])
def test_d1_projection_semantics_are_converted_to_piper_top_frame(monkeypatch,target,observed_radius):
    from piper_l_task.object_profiles import profiles
    from piper_l_task import tabletop,perception
    h=profiles()[target]['height_m'];camera=np.array([.03,.35,.4]);top=np.array([0,.4,h])
    points=np.tile(top,(100,1))
    monkeypatch.setattr(tabletop,'points_from_depth',lambda *a,**kw:(points,None,None))
    if target=='zucchini':
        def fit(*args):
            assert args[-1]==pytest.approx(-h/2)
            center=top-[0,0,h/2]
            return center,np.array([1,0,0]),np.array([center,center+[.01,0,0]]),.15,.04
        monkeypatch.setattr(perception,'fit_zucchini_axis_on_plane',fit)
    else:
        def fit(*args):
            assert args[-1]==0.
            factor=(.4-h)/.4
            # D1's robust fitter accepts partial arcs; the PiPER layer must
            # not reject them with a second, unrelated 50% support gate.
            return camera+(top-camera)/factor,observed_radius/factor,.432
        monkeypatch.setattr(perception,'fit_bowl_circle_on_plane',fit)
    t=np.eye(4);t[:3,3]=camera;tcp=np.eye(4);tcp[:3,3]=top+[0,0,.1]
    k=dict(fx=600,fy=600,cx=100,cy=100)
    obj,options,q=geometry(target,type('D',(),dict(mask=np.ones((20,20),bool)))(),np.ones((20,20)),k,t,
        dict(normal=[0,0,1],offset_m=0.),tcp=tcp)
    assert q['body_top_center_m']==pytest.approx(top)
    if target=='bowl':
        assert obj.radius_m==.058
        assert q['observed_radius_m']==pytest.approx(observed_radius)
        assert q['radius_m']==.058
        assert all(c.opening_m==.06 for c in options)


def test_bowl_wrong_metric_radius_still_blocks_before_planning(monkeypatch):
    from piper_l_task import tabletop,perception
    from piper_l_task.object_profiles import profiles
    h=profiles()['bowl']['height_m']
    monkeypatch.setattr(tabletop,'points_from_depth',lambda *a,**kw:(np.tile([0,0,h],(100,1)),None,None))
    monkeypatch.setattr(perception,'fit_bowl_circle_on_plane',lambda *a:(np.zeros(3),.15,.9))
    t=np.eye(4);t[:3,3]=[0,0,.4]
    with pytest.raises(ValueError,match='dimension mismatch'):
        geometry('bowl',type('D',(),dict(mask=np.ones((20,20),bool)))(),np.ones((20,20)),
            dict(fx=600,fy=600,cx=100,cy=100),t,dict(normal=[0,0,1],offset_m=0.),tcp=np.eye(4))
