import numpy as np
import pytest
from piper_l_task.preview import PreviewTimeline
from piper_l_task.offline_scene import MOCK_JOINTS, pickup_request
from piper_l_task.strategies import ObjectGeometry


def plans():
    q=list(MOCK_JOINTS)
    target=q.copy();target[0]+=.1
    return [{'class_name':name,'execution_sent':False,'plans':[
        {'phase':'reach','joint_names':[f'joint{i}' for i in range(1,7)],'positions_rad':[q,target]},
        {'phase':'return','joint_names':[f'joint{i}' for i in range(1,7)],'positions_rad':[target,q]}]}
        for name in ('yellow_cube','zucchini','bowl')]


def test_three_planned_animations_loop_continuously_without_teleporting():
    timeline=PreviewTimeline(plans())
    np.testing.assert_allclose(timeline.sample(0.)[0],MOCK_JOINTS)
    np.testing.assert_allclose(timeline.sample(timeline.duration)[0],MOCK_JOINTS)
    for t in np.linspace(0,timeline.duration,100):
        q,_=timeline.sample(t)
        following,_=timeline.sample(t+.01)
        assert np.max(np.abs(q-following))<=.0046


def test_preview_does_not_claim_execution_or_accept_unplanned_loop_reset():
    value=plans();value[0]['execution_sent']=True
    with pytest.raises(ValueError):PreviewTimeline(value)
    value=plans();value[-1]['plans'][-1]['positions_rad'][-1]=list(MOCK_JOINTS)
    value[-1]['plans'][-1]['positions_rad'][-1][0]+=.1
    with pytest.raises(ValueError,match='planned return'):PreviewTimeline(value)


def test_visual_release_requires_explicit_valid_pose():
    obj=ObjectGeometry('yellow_cube','piper_l_base',(.28,-.26,.08),(1.,0.,0.),.05)
    request=pickup_request(obj,release_pose=np.eye(4))
    assert request['waypoints'][-1]['phase']=='release_approach'
    assert request['return_to_start'] is True


@pytest.mark.parametrize('speed',[0.,2.,float('nan')])
def test_invalid_preview_speed_refused(speed):
    with pytest.raises(ValueError):PreviewTimeline(plans(),speed)
