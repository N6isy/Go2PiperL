import cv2
import numpy as np
import pytest
from piper_l_task.d1_held_color import component

@pytest.mark.parametrize('target,color',[('yellow_cube',(0,255,255)),('zucchini',(0,255,0))])
def test_d1_color_requires_component_in_geometry_tied_roi(target,color):
    image=np.zeros((720,1280,3),np.uint8)
    cv2.rectangle(image,(600,300),(650,350),color,-1)
    assert component(image,(625,325),target)['accepted']
    assert not component(image,(100,100),target)['accepted']
    assert not component(np.zeros_like(image),(625,325),target)['accepted']

def test_d1_does_not_invent_color_rule_for_bowl():
    with pytest.raises(ValueError):component(np.zeros((100,100,3),np.uint8),(50,50),'bowl')
