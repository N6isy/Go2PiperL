import math

import numpy as np
import pytest

from piper_l_task.cube_grasp import GO2_NORMAL_TRIAL, GO2_NORMAL_TRIAL_ENV, minimum_normal_z
from piper_l_task.support_region import trial_table_plane


@pytest.mark.parametrize('target', ['yellow_cube','zucchini'])
def test_trial_limit_only_for_live_calibrated_go2_trial_class(monkeypatch,target):
    report = dict(target_class=target, support_plane_policy='LIVE_RGBD',
        height_calibration_profile={'file':'calibrated.json'}, support_normal_trial=GO2_NORMAL_TRIAL,
        status='GEOMETRY_PROPOSAL_ONLY', diagnostic_only=False)
    n = math.cos(math.radians(9.2))
    assert n < minimum_normal_z(report)
    monkeypatch.setenv(GO2_NORMAL_TRIAL_ENV, GO2_NORMAL_TRIAL)
    assert math.cos(math.radians(9.6)) < minimum_normal_z(report) < n
    assert n < minimum_normal_z(dict(report,target_class='bowl'))
    assert n < minimum_normal_z(dict(report,support_plane_policy='DIAGNOSTIC_FIXED_TABLE'))
    assert n < minimum_normal_z(dict(report,height_calibration_profile=None))


@pytest.mark.parametrize('degrees', [9.2, 9.7])
def test_trial_plane_keeps_compatible_metric_support_and_rejects_boundary_projection(degrees):
    h, w = 240, 320
    k = dict(fx=300.,fy=300.,cx=w/2,cy=h/2)
    v,u=np.indices((h,w))
    n=np.array([math.sin(math.radians(degrees)),0.,math.cos(math.radians(degrees))])
    depth=.25/(n[2]+n[0]*(u-k['cx'])/k['fx'])
    mask=np.ones_like(depth,bool)
    if degrees>9.5:
        with pytest.raises(ValueError,match='gravity constraint|no gravity-consistent ground plane'):
            trial_table_plane(depth,depth,k,np.eye(4),~mask,mask)
    else:
        p=trial_table_plane(depth,depth,k,np.eye(4),~mask,mask)
        assert p['normal']==pytest.approx(n,abs=1e-7)
        assert p['offset_m']==pytest.approx(-.25)
        assert p['p95_residual_m']<1e-7
