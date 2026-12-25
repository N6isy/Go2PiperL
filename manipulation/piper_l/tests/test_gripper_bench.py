import pytest
from piper_l_task.gripper_bench import make_plan
from piper_l_task.gripper_bench import supported_cube_plan,cube_contact_candidate


def test_supported_cube_requires_contact_above_empty_target():
    assert supported_cube_plan('width',.0945,64,.1)==((.058,1.),(.095,1.))
    assert cube_contact_candidate(.060)
    for width in (.058,.09,float('nan'),float('inf')):
        assert not cube_contact_candidate(width)


def test_small_empty_plan_does_not_use_unverified_open_endpoint():
    assert make_plan('width',.1026,64,.1)==((.09,1.),(.095,1.))


@pytest.mark.parametrize('mode,width,flags,maximum',[
    ('angle',.1,64,.1),('width',.08,64,.1),('width',.11,64,.1),
    ('width',.1,0,.1),('width',.1,65,.1),('width',.1,192,.1),
    ('width',.1,64,.07),('width',float('nan'),64,.1)])
def test_unknown_or_faulted_gripper_does_not_generate_commands(mode,width,flags,maximum):
    with pytest.raises(ValueError): make_plan(mode,width,flags,maximum)
