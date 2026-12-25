import math
from dataclasses import replace
import pytest
from piper_l_task.lifecycle import Snapshot
from piper_l_task.incremental_agreement import IncrementalAgreement


def sample(t=10.,error=.0,skew=0.):
    stamps=[t]*16;stamps[1]=t-skew
    return Snapshot(tuple(stamps),(math.radians(error),0.,0.,0.,0.,0.),
                    (0.,)*6,(0.,)*6,(True,)*6,ctrl_mode=1)


def test_quantization_borderline_freezes_without_rebasing_then_resolves():
    s=sample();g=IncrementalAgreement(s,s.joints,10.,5.)
    b=sample(10.1,.2512535746439208)
    r=g.observe(b,b.joints,10.1)
    assert r['verdict']=='pending' and r['first']
    assert g.anchor is s
    c=sample(10.2,.24)
    assert g.observe(c,c.joints,10.2)==dict(verdict='ok',resolved=True)


@pytest.mark.parametrize('error',[.4,.51,-.4])
def test_conclusive_disagreement_still_stops(error):
    s=sample();g=IncrementalAgreement(s,s.joints,10.,5.)
    b=sample(10.1,error)
    assert g.observe(b,b.joints,10.1)['verdict']=='stop'


def test_borderline_cannot_erase_error_by_periodic_rebase():
    s=sample();g=IncrementalAgreement(s,s.joints,10.,5.)
    for t in (10.1,10.2):
        b=sample(t,.27);assert g.observe(b,b.joints,t)['verdict']=='pending'
        assert g.anchor is s
    b=sample(10.301,.27)
    assert g.observe(b,b.joints,10.301)['verdict']=='stop'
    assert g.anchor is s


def test_asynchronous_feedback_cannot_authorize_advancement():
    s=sample();g=IncrementalAgreement(s,s.joints,10.,5.)
    b=sample(10.1,0.,.021)
    assert g.observe(b,b.joints,10.1)['verdict']=='pending'
    b=sample(10.301,0.,.021)
    assert g.observe(b,b.joints,10.301)['verdict']=='stop'


def test_nonfinite_measurement_rejected():
    s=sample();g=IncrementalAgreement(s,s.joints,10.,5.)
    with pytest.raises(ValueError):g.observe(replace(s,motors=(float('nan'),)*6),s.joints,10.1)
