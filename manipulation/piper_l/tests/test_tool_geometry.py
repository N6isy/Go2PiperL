import numpy as np
import pytest
from piper_l_task.tool_geometry import stock_gripper_geometry


@pytest.mark.parametrize('opening',[0.,.06,.1])
def test_stock_tcp_stays_at_midpoint_as_fingers_open(opening):
    model=stock_gripper_geometry(opening)
    np.testing.assert_allclose(model['flange_from_tcp'][:3,3],[0,0,.1425],atol=1e-8)
    fingers=model['flange_from_fingers']
    assert np.linalg.norm(fingers[0][:3,3]-fingers[1][:3,3])==pytest.approx(opening)
    assert model['measured'] is False


@pytest.mark.parametrize('opening',[-.01,.2,float('nan')])
def test_unknown_opening_never_silently_clamps(opening):
    with pytest.raises(ValueError): stock_gripper_geometry(opening)
