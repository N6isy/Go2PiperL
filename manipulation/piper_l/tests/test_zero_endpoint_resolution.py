import math
from dataclasses import replace
import pytest
from piper_l_task.near_zero_feedback import NearZeroReference
from piper_l_task.lifecycle import Snapshot


def sample(q,m=None):
    return Snapshot((10.,)*16,tuple(q),tuple(q if m is None else m),(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)


def test_recorded_zero_residual_uses_encoder_difference_resolution_only():
    # Last nonzero J6 controller reading 0.171deg; encoder already in its
    # final quantization bin. A raw zero later leaves this inferred residual.
    q=[0.]*6;q[5]=math.radians(.171)
    ref=NearZeroReference(sample(q,[0.]*6));s=sample([0.]*6)
    assert math.degrees(ref.estimate(s)[5])==pytest.approx(.171)
    assert max(ref.endpoint_errors(s,[0.]*6))<=math.radians(.15)
    # Do not erase the actual residual or re-anchor the independent encoder.
    assert ref.q[5]==q[5]


@pytest.mark.parametrize('target,raw,residual',[(0,0,.22),(0,.18,.18),(.01,0,.18),(0,0,1.)])
def test_quantization_does_not_excuse_motion_or_nonzero_goals(target,raw,residual):
    q=[0.]*6;q[5]=math.radians(residual)
    ref=NearZeroReference(sample(q,[0.]*6));reported=[0.]*6;reported[5]=math.radians(raw)
    goal=[0.]*6;goal[5]=math.radians(target)
    assert max(ref.endpoint_errors(sample(reported,[0.]*6),goal))>math.radians(.15)


def test_actual_motion_away_from_zero_is_still_detected():
    ref=NearZeroReference(sample([0.]*6));m=[0.]*6;m[5]=math.radians(.5)
    assert max(ref.endpoint_errors(sample([0.]*6,m),[0.]*6))>math.radians(.15)
