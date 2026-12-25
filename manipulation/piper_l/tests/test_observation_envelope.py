import math,json
import pytest
from piper_l_task.observation_envelope import coarse_obstacle,manifest_obstacle
from piper_l_task.object_profiles import profiles
from piper_l_task.return_ready import empty_obstacle


def hint(target):
    p=profiles()[target];h=p['height_m'];u=max(h,p.get('length_m',0),2*p.get('radius_m',0),p.get('width_m',0))
    return dict(kind='PIPER_L_COARSE_VIEW_HINT',status='VIEWPOINT_HINT_ONLY',target_class=target,grasp_geometry_valid=False,
        cube_size_m=h,uncertainty_radius_m=u,object_geometry=dict(surface_center_m=[0,.4,h]),table=dict(normal=[0,0,1],offset_m=0))


@pytest.mark.parametrize('target',['yellow_cube','bowl','zucchini'])
def test_observation_keeps_uncertainty_and_actual_horizontal_footprint(target):
    d=hint(target);o=coarse_obstacle(d);p=profiles()[target]
    footprint=p.get('radius_m',math.hypot(p.get('length_m',p.get('width_m',0)),p.get('width_m',0))/2)
    assert o['radius_m']>=d['uncertainty_radius_m']+footprint-1e-12
    assert o['height_m']>=p['height_m']
    assert o['center'][2]+o['height_m']/2==pytest.approx(p['height_m'])
    if target!='yellow_cube':
        assert o['radius_m']>.15
        with pytest.raises(ValueError):empty_obstacle(o['top'],o['normal'],o['radius_m'],o['height_m'])


@pytest.mark.parametrize('key,value',[('uncertainty_radius_m',.01),('uncertainty_radius_m',float('nan')),('cube_size_m',.2)])
def test_no_arbitrary_enlargement_or_shrinking_of_observation_geometry(key,value):
    d=hint('zucchini');d[key]=value
    with pytest.raises(ValueError):coarse_obstacle(d)


def test_checker_recomputes_from_source_hint_and_rejects_different_envelope(tmp_path):
    h=tmp_path/'hint.json';h.write_text(json.dumps(hint('zucchini')))
    p=tmp_path/'plan.json';p.write_text(json.dumps(dict(source_proposal=str(h))))
    o=coarse_obstacle(hint('zucchini'));m=dict(source_plan=str(p),cube_top_base_m=o['top'],table=hint('zucchini')['table'],cube_envelope_radius_m=o['radius_m'],cube_envelope_height_m=o['height_m'])
    assert manifest_obstacle(m)==o
    m['cube_envelope_radius_m']=.15
    with pytest.raises(ValueError):manifest_obstacle(m)
