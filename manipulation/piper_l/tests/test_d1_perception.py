from dataclasses import dataclass
from types import SimpleNamespace
import sys
import numpy as np
import pytest
from piper_l_task.d1_perception import input_rect,restore,select,D1Perception


@dataclass
class Detection:
    class_name:str
    confidence:float
    mask:object
    bbox_xyxy:tuple
    accepted:bool=False
    status:str='rgb_only_near'
    position_camera_m:object=None


def item(target,x=50,confidence=.75,verified=False):
    mask=np.zeros((100,100),bool);mask[48:53,x:x+4]=True
    return Detection(target,confidence,mask,(x,48,x+3,52),verified,
                     'depth_verified' if verified else 'rgb_only_near',
                     (0.,0.,.3) if verified else None)


@pytest.mark.parametrize('target',['yellow_cube','bowl','zucchini'])
def test_fine_reuses_d1_rgb_mask_reacquisition_without_coarse_depth_gate(target):
    near=item(target,50,.55);far=item(target,10,.9,True);other=item('other',50,.99,True)
    assert select([far,near,other],target,'fine',(50,50)) is near
    assert select([near],target,'coarse',(50,50)) is None


def test_coarse_reuses_d1_confidence_depth_and_optical_centre_policy():
    weak=item('zucchini',50,.69,True);rgb=item('zucchini',50,.9)
    good=item('zucchini',20,.71,True);far=item('zucchini',0,.99,True)
    assert select([weak,rgb,good,far],'zucchini','coarse',(50,50)) is good
    assert select([good],'zucchini','coarse',(500,500),radius=200) is None


def test_crop_mask_and_box_restore_to_calibrated_original_pixels():
    shape=(720,1280,3);rect=input_rect(shape);assert rect==(160,0,960,720)
    mask=np.zeros((720,960),bool);mask[250:280,200:250]=True
    source=Detection('zucchini',.75,mask,(200,250,249,279))
    mapped=restore(source,shape,rect)
    assert mapped.bbox_xyxy==(360,250,409,279)
    assert np.array_equal(mapped.mask[:,160:1120],source.mask)
    assert not mapped.mask[:,:160].any() and not mapped.mask[:,1120:].any()
    assert input_rect((480,640,3))==(0,0,640,480)
    with pytest.raises(ValueError):restore(source,shape,(160,0,959,720))


def test_original_full_frame_keeps_native_coverage(monkeypatch):
    monkeypatch.setitem(sys.modules,'perception_runtime.models',
        SimpleNamespace(CameraIntrinsics=lambda **kw:SimpleNamespace(**kw)))
    p=D1Perception.__new__(D1Perception)
    p.native_inference_size=960
    p.target="zucchini";p.model_profile=dict(inference_image_size=960)
    p.parameters=dict(minimum_target_confidence=.7,max_optical_center_mask_distance_px=200.)
    calls=[]
    def predict(image):
        calls.append(image.shape)
        mask=np.zeros((720,1280),bool);mask[300:340,50:100]=True
        assert p.runtime.config['model']['imgsz']==960
        return [Detection('zucchini',.8,mask,(50,300,99,339))]
    p.runtime=SimpleNamespace(segmenter=SimpleNamespace(predict=predict),
        depth_filter=SimpleNamespace(measure=lambda d,*_:d),
        config=dict(model=dict(imgsz=640,confidence=.5)),
        model_path=__import__('pathlib').Path(__file__))
    k=dict(fx=600.,fy=600.,cx=640.,cy=360.,width=1280,height=720)
    ds,chosen,audit=p.process(np.zeros((720,1280,3),np.uint8),np.ones((720,1280)),k,'zucchini','fine')
    assert chosen is ds[0] and chosen.bbox_xyxy==(50,300,99,339)
    assert calls==[(720,1280,3)]
    assert audit['masks_in_original_pixels'] and not audit['intrinsics_changed']


def test_bowl_native_640_does_not_double_original_pixel_association_radius(monkeypatch):
    monkeypatch.setitem(sys.modules,'perception_runtime.models',
        SimpleNamespace(CameraIntrinsics=lambda **kw:SimpleNamespace(**kw)))
    p=D1Perception.__new__(D1Perception);p.native_inference_size=960;p.target='bowl'
    p.model_profile=dict(inference_image_size=640)
    p.parameters=dict(minimum_target_confidence=.7,max_optical_center_mask_distance_px=200.)
    mask=np.zeros((720,1280),bool);mask[350:370,880:900]=True
    detection=Detection('bowl',.95,mask,(880,350,899,369),True,'depth_verified',(0.,0.,.3))
    p.runtime=SimpleNamespace(segmenter=SimpleNamespace(predict=lambda _: [detection]),
        depth_filter=SimpleNamespace(measure=lambda d,*_:d),config=dict(model=dict(imgsz=640,confidence=.5)),
        model_path=__import__('pathlib').Path(__file__))
    k=dict(fx=600.,fy=600.,cx=640.,cy=360.,width=1280,height=720)
    _,chosen,audit=p.process(np.zeros((720,1280,3),np.uint8),np.ones((720,1280)),k,'bowl','coarse')
    assert chosen is None
    assert 'mask_too_far' in audit['attempts'][0]['selection_diagnostics'][0]
