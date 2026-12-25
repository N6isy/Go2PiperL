#!/usr/bin/env python3
"""Real recorded RGB-D, original D1 three-class geometry; NO actuator access.

Bowl/zucchini reports are migration diagnostics, never executable cube plans.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parents[1]/'vision'),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.rgbd_record import validate_record
from piper_l_task.tabletop import camera_transform,table_plane,points_from_depth,cube_geometry
from piper_l_task.strategies import CLASSES,ObjectGeometry,candidates
from piper_l_task.perception import fit_bowl_circle_on_plane,fit_zucchini_axis_on_plane


def geometry(target, detection, depth, k, t, plane, rim_thickness_mm):
    if target=='yellow_cube':
        return cube_geometry(depth,k,t,detection,plane)
    points,_,_=points_from_depth(depth,k,t,detection.mask)
    n=np.asarray(plane['normal']);d=float(plane['offset_m'])
    heights=points@n+d
    heights=heights[(heights>.01)&(heights<.25)]
    if len(heights)<60:raise ValueError('insufficient object depth above table')
    height=float(np.quantile(heights,.85))
    # Explicit approximation for diagnostics; no contact/collision certificate.
    intrinsic=[k['fx'],0.,k['cx'],0.,k['fy'],k['cy'],0.,0.,1.]
    args=(detection.mask,t[:3,3],t[:3,:3],intrinsic,[0.]*5,n,d-height)
    if target=='bowl':
        if rim_thickness_mm is None or not .5<=rim_thickness_mm<=30:
            raise ValueError('bowl requires measured --rim-thickness-mm (.5..30); no cube-width fallback')
        center,radius,support=fit_bowl_circle_on_plane(*args)
        if support<.5:raise ValueError('bowl contour support below .5')
        axis=np.array([1.,0.,0.]);axis-=n*axis.dot(n);axis/=np.linalg.norm(axis)
        obj=ObjectGeometry(target,'piper_l_base',tuple(center),tuple(axis),2*radius,
                           radius_m=radius,rim_thickness_m=rim_thickness_mm*.001)
        quality=dict(circle_support=support,observed_radius_m=radius)
    else:
        center,axis,segment,length,width=fit_zucchini_axis_on_plane(*args)
        obj=ObjectGeometry(target,'piper_l_base',tuple(center),tuple(axis),float(width))
        quality=dict(length_m=float(length),middle_segment_base_m=segment.tolist())
    quality.update(top_height_m=height,model='original D1 mask-to-plane fit; diagnostic top-plane approximation')
    return obj,candidates(obj,target,gravity_up=n),quality


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--object',choices=CLASSES,required=True)
    p.add_argument('--observation',type=Path,required=True)
    p.add_argument('--rim-thickness-mm',type=float)
    a=p.parse_args();out=a.observation/'object_inspection';out.mkdir(exist_ok=False)
    report=dict(target_class=a.object,hardware_control_sent=False,
                hardware_execution_permitted=False,collision_checked=False)
    try:
        from perception_runtime.runtime import PerceptionRuntime
        from perception_runtime.models import CameraIntrinsics
        from perception_runtime.visualization import draw_overlay
        m=json.loads((a.observation/'metadata.json').read_text())
        s=json.loads((a.observation/'sample.json').read_text())
        color,raw=validate_record(a.observation/'rgbd.npz',m)
        depth=raw.astype(float)*m['depth_scale_m'];k=m['intrinsics']
        t=camera_transform(s,m,json.loads((ROOT/'config/hand_eye_20261024.json').read_text()))
        from piper_l_task.d1_perception import D1Perception
        runtime=D1Perception(a.object)
        detections,selected,policy=runtime.process(color,depth,k,a.object,'fine')
        report['perception_policy']=policy
        report['detections']=[d.to_dict() for d in detections]
        cv2.imwrite(str(out/'detections.jpg'),draw_overlay(color,detections,'arm',0.,True))
        eligible=[] if selected is None else [selected]
        if len(eligible)!=1:raise ValueError('exactly one accepted depth-verified target of selected class required')
        excluded=np.zeros(raw.shape,bool)
        for d in detections:excluded|=d.mask.astype(bool)
        plane=table_plane(depth,k,t,excluded)
        from piper_l_task.object_grasp import geometry as live_geometry
        from piper_l_task.model import PiperLModel
        tcp=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']).fk(s['joints_rad'])
        obj,options,quality=live_geometry(a.object,eligible[0],depth,k,t,plane,tcp=tcp)
        report.update(status='READONLY_THREE_CLASS_GEOMETRY',object_geometry=asdict(obj),table=plane,
            quality=quality,candidates=[dict(opening_m=c.opening_m,pregrasp=c.pregrasp.tolist(),
            grasp=c.grasp.tolist(),lift=c.lift.tolist()) for c in options])
        code=0
    except Exception as e:
        report.update(status='BLOCKED_NO_EXECUTION',reason=str(e));code=2
    (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2));return code


if __name__=='__main__':raise SystemExit(main())
