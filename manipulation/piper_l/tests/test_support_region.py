import numpy as np
import pytest
from piper_l_task.support_region import select_support
from piper_l_task.tabletop import table_plane


def scene():
    raw=np.full((240,320),.25);metric=raw*1.02;metric[:,96:]=np.nan
    region=np.zeros_like(raw,bool);region[:,160:]=True
    k=dict(fx=500.,fy=500.,cx=160.,cy=120.,width=320,height=240)
    return raw,metric,region,k,np.zeros_like(region)


def test_same_current_plane_outside_local_ring_can_supply_metric_height():
    raw,metric,region,k,excluded=scene()
    mask,audit=select_support(metric,raw,k,np.eye(4),excluded,region)
    assert audit['local_metric_samples']==0 and audit['selected_metric_samples']>=150
    plane=table_plane(metric,k,np.eye(4),support_mask=mask,orientation_depth_m=raw)
    assert plane['offset_m']==pytest.approx(-.255)
    assert audit['metric_height_from_calibrated_depth_only']


def test_unrelated_visible_plane_cannot_replace_target_support():
    raw,metric,region,k,excluded=scene();raw[:,:96]=.30;metric[:,:96]=.306
    with pytest.raises(ValueError,match='current target support plane'):
        select_support(metric,raw,k,np.eye(4),excluded,region)


def test_current_local_plane_must_have_independent_orientation_evidence():
    raw,metric,region,k,excluded=scene();raw[:,160:]=0
    with pytest.raises(ValueError,match='orientation support'):
        select_support(metric,raw,k,np.eye(4),excluded,region)


def test_sufficient_local_depth_preserves_existing_region():
    raw,metric,region,k,excluded=scene();metric=raw*1.02
    selected,audit=select_support(metric,raw,k,np.eye(4),excluded,region)
    assert audit['policy']=='current_target_local_region'
    assert np.array_equal(selected,region)
