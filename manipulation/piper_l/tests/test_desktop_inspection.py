"""Real D1 fitting functions on synthetic metric masks, not GPU inference."""
from types import SimpleNamespace
import cv2
import numpy as np
import pytest
from tools.inspect_desktop_object import geometry


def scene(mask):
    camera=np.eye(4);camera[:3,:3]=np.diag([1.,-1.,-1.]);camera[:3,3]=[0,.4,.5]
    intrinsics=dict(fx=500.,fy=500.,cx=320.,cy=240.,width=640,height=480)
    depth=np.full((480,640),.45)
    plane=dict(normal=[0,0,1],offset_m=0)
    return SimpleNamespace(mask=mask),depth,intrinsics,camera,plane


def test_bowl_metric_radius_and_measured_rim_control_opening_not_whole_diameter():
    mask=np.zeros((480,640),np.uint8);cv2.circle(mask,(320,240),50,1,-1)
    obj,options,quality=geometry('bowl',*scene(mask),3.)
    assert obj.radius_m==pytest.approx(.045,abs=.002)
    assert len(options)==8
    assert all(c.opening_m==pytest.approx(.015) for c in options)
    assert quality['circle_support']>.9
    with pytest.raises(ValueError,match='measured'):
        geometry('bowl',*scene(mask),None)


def test_zucchini_closes_across_long_axis_and_rejects_object_wider_than_jaws():
    mask=np.zeros((480,640),np.uint8);mask[215:265,240:400]=1
    obj,options,_=geometry('zucchini',*scene(mask),None)
    assert obj.width_m==pytest.approx(.044,abs=.003)
    assert len(options)==2
    assert abs(np.dot(options[0].grasp[:3,1],obj.axis))<1e-6
    mask[:]=0;mask[170:310,240:400]=1
    with pytest.raises(ValueError,match='opening'):
        geometry('zucchini',*scene(mask),None)
