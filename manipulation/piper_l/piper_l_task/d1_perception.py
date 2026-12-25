"""Explicit per-object weights and original D1 full-frame coarse/fine selection.

Per-object model selection is explicit; the calibrated RGB-D stream stays
unchanged and masks remain in original image pixels.
No arm/ROS/CAN I/O, threshold relaxation, or cached target coordinates.
"""
from dataclasses import replace
import hashlib
from pathlib import Path
import numpy as np
import json

ROOT=Path(__file__).resolve().parents[1]
D1=ROOT.parent/'src/d1_manipulation'
RUNTIME=ROOT.parent/'runtime/perception_runtime_v1'

def finetune_policy(target):
    import yaml
    data=yaml.safe_load((D1/'config/observe_target.yaml').read_text())
    params={k:value for node in data.values() if isinstance(node,dict) for k,value in node.get('ros__parameters',{}).items()}
    prefix='cube' if target=='yellow_cube' else 'zucchini'
    if target=='bowl':return dict(gain=1.,step_m=.012,max_total_m=.060,max_corrections=6)
    return dict(gain=params[prefix+'_finetune_gain'],step_m=params[prefix+'_finetune_max_step_m'],
        max_total_m=params[prefix+'_finetune_max_total_m'],max_corrections=params[prefix+'_finetune_max_corrections'])

def load_model_profile(target,root=ROOT):
    root=Path(root)
    manifest=root/'config/d1_model_profiles.json'
    data=json.loads(manifest.read_text())
    if data.get('schema_version')!=1 or target not in data['profiles']:
        raise ValueError('explicit supported target/model profile required')
    p=dict(data['profiles'][target]);model=(root/p['model_file']).resolve()
    model.relative_to((root.parent/'runtime/perception_runtime_v1/weights').resolve())
    if hashlib.sha256(model.read_bytes()).hexdigest()!=p['model_sha256']:
        raise ValueError('selected object model hash changed: '+target)
    # D1's server overrides runtime.yaml's 960 with its ROS parameter 640.
    # Bowl must use that complete baseline, not just the same weight file.
    expected_size=640 if target=='bowl' else 960
    if p['input_policy']!='original_full_frame' or p['inference_image_size']!=expected_size:
        raise ValueError(f'validated {target} full-frame{expected_size} inference required')
    if target=='bowl':
        source=(root/p['inference_source']).resolve()
        if hashlib.sha256(source.read_bytes()).hexdigest()!=p['inference_source_sha256']:
            raise ValueError('D1 bowl inference parameter source changed; review baseline')
    return dict(p,target_class=target,resolved_model_file=str(model),
        manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest())


def input_rect(shape):
    """Centre4:3 input corresponding to D1's640x480 camera format."""
    h,w=shape[:2]
    if h<=0 or w<=0:raise ValueError('nonempty RGB image required')
    cw=min(w,h*4//3);ch=min(h,w*3//4)
    return ((w-cw)//2,(h-ch)//2,cw,ch)


def restore(raw,shape,rect):
    """Restore ROI mask/box by translation; never resize depth or intrinsics."""
    x,y,w,h=rect
    if raw.mask.shape!=(h,w):raise ValueError('predictor mask must match original ROI resolution')
    mask=np.zeros(shape[:2],dtype=bool);mask[y:y+h,x:x+w]=raw.mask
    a,b,c,d=raw.bbox_xyxy
    return replace(raw,mask=mask,bbox_xyxy=(a+x,b+y,c+x,d+y))


def select(detections,target,stage,principal,*,minimum=.7,radius=200.):
    # Import the actual D1 functions, rather than reimplementing its policy.
    from d1_perception_adapter import match_target_detection,select_class_mask_near_pixel
    if stage=='coarse':
        result=match_target_detection(detections,principal,(0.,0.,0.),radius,(target,),minimum)
        # D1's3D hint is diagnostic only; ranking uses optical-centre distance.
        return None if result is None else result.detection
    if stage=='fine':return select_class_mask_near_pixel(detections,target,principal)
    raise ValueError('D1 perception stage must be coarse or fine')


class D1Perception:
    def __init__(self,target):
        import yaml
        from perception_runtime.runtime import PerceptionRuntime
        self.parameters=yaml.safe_load((D1/'config/perception_adapter.yaml').read_text())['d1_detect_target']['ros__parameters']
        self.model_profile=load_model_profile(target);self.target=target
        self.runtime=PerceptionRuntime(RUNTIME/'configs/runtime.yaml',profile=self.parameters['profile'],
            model_path=self.model_profile['resolved_model_file'])
        self.native_inference_size=int(self.runtime.config['model']['imgsz'])
        self.runtime.config['model']['imgsz']=self.model_profile['inference_image_size']

    def process(self,color,depth,k,target,stage,*,cached_items=None):
        from perception_runtime.models import CameraIntrinsics
        if color.shape[:2]!=depth.shape:raise ValueError('aligned original RGB/depth required')
        if target!=self.target:raise ValueError('target changed after model selection')
        intrinsics=CameraIntrinsics(**{n:k[n] for n in ('fx','fy','cx','cy','width','height')})
        principal=(k['cx'],k['cy'])
        full=(0,0,color.shape[1],color.shape[0]);attempts=[]
        # Original successful D1 baseline: full image,960, one locked model.
        views=[(full,self.model_profile['inference_image_size'])]
        self.last_raw_items=None
        for view,inference_size in views:
            self.runtime.config['model']['imgsz']=inference_size
            x,y,w,h=view
            if cached_items is not None:
                items=list(cached_items)
            else:
                items=self.runtime.segmenter.predict(np.ascontiguousarray(color[y:y+h,x:x+w]))
            self.last_raw_items=list(items)
            detections=[];raw_candidates=[]
            for item in items:
                record=dict(class_name=item.class_name,confidence=float(item.confidence),
                    bbox_xyxy=list(item.bbox_xyxy),clipped_by_input=False)
                raw_candidates.append(record)
                detections.append(self.runtime.depth_filter.measure(restore(item,color.shape,view),depth,intrinsics))
            size=self.runtime.config['model']['imgsz'];scale=min(size/w,size/h)
            radius=float(self.parameters['max_optical_center_mask_distance_px'])
            # Original D1 compares restored masks to camera pixels directly.
            # Keep that unit for bowl's restored server baseline; do not let
            # changing neural input size silently widen its association gate.
            if target!='bowl':radius/=scale
            chosen=select(detections,target,stage,principal,
                minimum=float(self.parameters['minimum_target_confidence']),
                radius=radius)
            from d1_perception_adapter.core import target_detection_diagnostics
            diagnostics=target_detection_diagnostics(detections,principal,
                radius,
                (target,),float(self.parameters['minimum_target_confidence']) if stage=='coarse' else 0.)
            attempts.append(dict(input_rect=list(view),inference_image_size=size,
                target_selected=chosen is not None,raw_candidates=raw_candidates,
                selection_diagnostics=diagnostics,
                detections=[dict(class_name=d.class_name,confidence=float(d.confidence),
                    accepted=bool(d.accepted),status=d.status,
                    reject_reasons=list(getattr(d,'reject_reasons',()))) for d in detections]))
            if chosen is not None:break
        audit=dict(policy='ORIGINAL_D1_COARSE_FINE',stage=stage,
            model_profile=self.model_profile,
            config_file=str(D1/'config/perception_adapter.yaml'),
            config_sha256=hashlib.sha256((D1/'config/perception_adapter.yaml').read_bytes()).hexdigest(),
            model_file=str(self.runtime.model_path),model_sha256=hashlib.sha256(self.runtime.model_path.read_bytes()).hexdigest(),
            detector_confidence=float(self.runtime.config['model']['confidence']),
            coarse_minimum_confidence=float(self.parameters['minimum_target_confidence']),
            attempts=attempts,masks_in_original_pixels=True,intrinsics_changed=False)
        return detections,chosen,audit
