import copy
import numpy as np
import pytest
from piper_l_task.live_support import consistent_pair
from piper_l_task.tabletop import table_plane,cube_geometry
from piper_l_task.live_monitor import model_clearances
from test_tabletop import observation


@pytest.mark.parametrize('translation',[[0,-.7,-.4],[.3,.2,.25],[-.4,-.5,-.55]])
def test_current_surface_follows_scene_translation_without_desktop_bounds(translation):
    k,t,depth,det=observation()
    original=table_plane(depth,k,t,det.mask,legacy_desktop_roi=False)
    t[:3,3]+=translation
    moved=table_plane(depth,k,t,det.mask,legacy_desktop_roi=False)
    n=np.array(original['normal'])
    assert moved['offset_m']==pytest.approx(original['offset_m']-n@translation,abs=1e-8)
    obj,candidates,_=cube_geometry(depth,k,t,det,moved)
    assert np.array(obj.surface_center_m)@n+moved['offset_m']==pytest.approx(.05)
    assert len(candidates)==4 and moved['source']=='live_rgbd_support'


def report(offset):
    return dict(support_plane_policy='LIVE_RGBD',table=dict(normal=[0,0,1],offset_m=offset,
        source='live_rgbd_support',points=500,support_ratio=.99,p95_residual_m=.001),
        object_geometry=dict(surface_center_m=[0,.4,.05-offset]))


def test_pair_consistency_compares_current_planes_instead_of_historical_height():
    for offset in (0,.5,-.5):assert consistent_pair(report(offset),report(offset+.001))
    with pytest.raises(ValueError,match='3mm'):consistent_pair(report(.5),report(.51))
    fixed=report(0);fixed['table']['source']='registered_table'
    with pytest.raises(ValueError,match='current'):consistent_pair(fixed,report(0))


def test_monitor_does_not_display_old_reference_as_current_clearance():
    class Model:
        def fk(self,q):return np.eye(4)
    assert model_clearances(Model(),[],None)['tip_to_table_mm'] is None
