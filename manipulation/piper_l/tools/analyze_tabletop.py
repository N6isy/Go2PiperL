#!/usr/bin/env python3
"""Replay a real stationary wrist observation using the existing grasp perception.

No CAN, ROS execution or enable API. The result is a planning proposal only.
"""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import socket
import sys
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parents[1]/'vision'),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.rgbd_record import validate_record
from piper_l_task.tabletop import camera_transform,table_plane,cube_geometry

_QUALIFICATION_CACHE={}


def _load_raw_detections_cache(obs_dir, rgbd_sha256, runtime, shape):
    cache_path = obs_dir / 'raw_detections_cache.npz'
    if not cache_path.is_file():
        return None
    try:
        from perception_runtime.models import RawDetection
        with np.load(cache_path, allow_pickle=False) as data:
            meta = json.loads(str(data['meta'].item()))
            cfg = runtime.runtime.config['model']
            if (meta.get('rgbd_sha256') != rgbd_sha256
                    or meta.get('model_sha256') != runtime.model_profile['model_sha256']
                    or meta.get('target') != runtime.target
                    or int(meta.get('imgsz', -1)) != int(runtime.model_profile['inference_image_size'])
                    or float(meta.get('confidence', -1)) != float(cfg['confidence'])
                    or float(meta.get('nms_iou', -1)) != float(cfg['nms_iou'])
                    or float(meta.get('mask_threshold', -1)) != float(cfg['mask_threshold'])
                    or tuple(meta.get('shape', ())) != tuple(shape[:2])):
                return None
            h, w = int(shape[0]), int(shape[1])
            total = h * w
            items = []
            for idx, entry in enumerate(meta.get('items', [])):
                bits = np.unpackbits(data[f'mask_{idx}'])[:total]
                items.append(RawDetection(
                    instance_id=int(entry['instance_id']),
                    class_id=int(entry['class_id']),
                    class_name=str(entry['class_name']),
                    confidence=float(entry['confidence']),
                    mask=bits.reshape((h, w)).astype(bool),
                    bbox_xyxy=tuple(int(v) for v in entry['bbox_xyxy']),
                ))
            return items
    except Exception:
        return None


def _save_raw_detections_cache(obs_dir, rgbd_sha256, runtime, shape, items):
    if items is None:
        return
    cache_path = obs_dir / 'raw_detections_cache.npz'
    try:
        cfg = runtime.runtime.config['model']
        meta = dict(
            rgbd_sha256=rgbd_sha256,
            model_sha256=runtime.model_profile['model_sha256'],
            target=runtime.target,
            imgsz=int(runtime.model_profile['inference_image_size']),
            confidence=float(cfg['confidence']),
            nms_iou=float(cfg['nms_iou']),
            mask_threshold=float(cfg['mask_threshold']),
            shape=[int(shape[0]), int(shape[1])],
            items=[
                dict(
                    instance_id=int(item.instance_id),
                    class_id=int(item.class_id),
                    class_name=str(item.class_name),
                    confidence=float(item.confidence),
                    bbox_xyxy=[int(v) for v in item.bbox_xyxy],
                )
                for item in items
            ],
        )
        arrays = {'meta': np.array(json.dumps(meta, ensure_ascii=False))}
        for idx, item in enumerate(items):
            arrays[f'mask_{idx}'] = np.packbits(np.ascontiguousarray(item.mask, dtype=np.uint8).ravel())
        tmp = cache_path.with_name(f'.{cache_path.stem}.{os.getpid()}.tmp.npz')
        np.savez_compressed(tmp, **arrays)
        os.replace(tmp, cache_path)
    except Exception:
        pass


def main(argv=None, runtime=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',required=True,type=Path)
    p.add_argument('--object',choices=('yellow_cube','bowl','zucchini'),default='yellow_cube')
    p.add_argument('--cube-size-mm',type=float,default=50.)
    p.add_argument('--pregrasp-clearance-mm',type=float,default=80.)
    p.add_argument('--calibration-profile',type=Path,help='explicit independently checked near-field height profile')
    p.add_argument('--stage',choices=('coarse','fine'),default='fine',
        help='coarse fits only detection/support for a new view; never grasp geometry')
    p.add_argument('--diagnostic-fixed-table',action='store_true',
        help='historical fixed-table replay ONLY; never eligible for normal hardware use')
    a=p.parse_args(argv);out=a.observation/'analysis';out.mkdir(exist_ok=False)
    report=dict(hardware_execution_permitted=False,target_class=a.object,
        scene='stationary_support_surface',go2_motion=False,status='INCOMPLETE')
    try:
        metadata=json.loads((a.observation/'metadata.json').read_text())
        sample=json.loads((a.observation/'sample.json').read_text())
        hand_eye=json.loads((ROOT/'config/hand_eye_20261024.json').read_text())
        color,raw=validate_record(a.observation/'rgbd.npz',metadata)
        depth=raw.astype(np.float32)*metadata['depth_scale_m']
        if a.calibration_profile:
            from piper_l_task.height_calibration import read_profile,refine_hand_eye,observation_depth
            profile_path=a.calibration_profile.resolve();profile=read_profile(profile_path,ROOT)
            if not a.diagnostic_fixed_table:
                from piper_l_task.sensor_geometry import require_live_profile,qualification
                require_live_profile(profile)
                cache_key=(str(profile_path),hashlib.sha256(profile_path.read_bytes()).hexdigest())
                cached=_QUALIFICATION_CACHE.get(cache_key)
                if cached is None:
                    cached=qualification(profile,ROOT)
                    _QUALIFICATION_CACHE[cache_key]=copy.deepcopy(cached)
                report['sensor_chain_validation']=copy.deepcopy(cached)
            hand_eye=refine_hand_eye(hand_eye,profile)
            depth,depth_quality=observation_depth(raw,metadata,sample,profile)
            report['depth_observation_qualification']=depth_quality
            report['height_calibration_profile']=dict(file=str(profile_path.relative_to(ROOT)),
                sha256=hashlib.sha256(profile_path.read_bytes()).hexdigest(),
                depth_multiplier=profile['depth_multiplier'],valid_raw_depth_m=profile['valid_raw_depth_m'],
                physical_height_verified=depth_quality['physical_height_verified'],
                physical_full_pose_verified=False)
        t=camera_transform(sample,metadata,hand_eye);report['base_from_camera_optical']=t.tolist()
        from piper_l_task.d1_perception import D1Perception
        from perception_runtime.visualization import draw_overlay
        if runtime is None:runtime=D1Perception(a.object)
        if runtime.target!=a.object:raise ValueError('analysis worker target differs from requested object')
        k=metadata['intrinsics']
        rgbd_sha256=hashlib.sha256((a.observation/'rgbd.npz').read_bytes()).hexdigest()
        cached_items=_load_raw_detections_cache(a.observation,rgbd_sha256,runtime,color.shape)
        detections,selected,policy=runtime.process(color,depth,k,a.object,a.stage,cached_items=cached_items)
        if cached_items is None:
            _save_raw_detections_cache(a.observation,rgbd_sha256,runtime,color.shape,runtime.last_raw_items)
        else:
            policy['raw_detections_reused_same_frame']=True
        report['perception_policy']=policy
        report['detections']=[d.to_dict() for d in detections]
        cv2.imwrite(str(out/'detections.jpg'),draw_overlay(color,detections,'arm',0.,True))
        if selected is None:
            observed=[dict(target=d.class_name,confidence=round(d.confidence,4),
                accepted=d.accepted,reject_reasons=list(d.reject_reasons)) for d in detections]
            raise ValueError(f'D1 {a.stage} observation found no eligible {a.object}; '
                f'observed={observed}; saved image: {out/"detections.jpg"}')
        eligible=[selected]
        report['selected_target_instance_id']=selected.instance_id
        if (a.object=='yellow_cube' and a.calibration_profile
                and not selected.depth_verified):
            values=raw[selected.mask].astype(float)*metadata['depth_scale_m']
            values=values[np.isfinite(values)&(values>0)]
            lo,hi=profile['valid_raw_depth_m']
            report['depth_domain_diagnostic']=dict(valid_raw_depth_m=[lo,hi],
                target_raw_depth_quantiles_m=(np.quantile(values,[.1,.5,.9]).tolist() if len(values) else None),
                raw_valid_pixels=int(len(values)),
                target_pixels_in_calibrated_interval=int(np.count_nonzero((values>=lo)&(values<=hi))),
                detector_status=selected.status,confidence=float(selected.confidence))
            raise ValueError('detected cube lacks enough reliable depth samples; '+str(report.get('depth_observation_qualification',{})))
        mask_y,mask_x=np.nonzero(eligible[0].mask)
        if not len(mask_x):raise ValueError('empty accepted cube mask')
        report['coarse_mask_center_pixel']=[float(np.median(mask_x)),float(np.median(mask_y))]
        if a.object=='bowl' and a.stage=='coarse':
            count,labels,stats,_=cv2.connectedComponentsWithStats(selected.mask.astype(np.uint8))
            component=(labels==(1+np.argmax(stats[1:,cv2.CC_STAT_AREA]))).astype(np.uint8)
            moments=cv2.moments(component)
            report['coarse_mask_center_pixel']=[moments['m10']/moments['m00'],moments['m01']/moments['m00']]
        exclude=np.zeros(depth.shape,dtype=bool)
        for detection in detections:exclude |= detection.mask.astype(bool)
        x0,y0,x1,y1=map(int,eligible[0].bbox_xyxy)
        v,u=np.indices(depth.shape)
        # Local to the CURRENT image target, not a fixed location in the base.
        ring=(u>=x0-80)&(u<=x1+80)&(v>=y0-80)&(v<=y1+80)
        ring &= ~((u>=x0-20)&(u<=x1+20)&(v>=y0-20)&(v<=y1+20))
        support=ring
        if (a.calibration_profile and not a.diagnostic_fixed_table
            and profile.get('normal_estimator')=='factory_depth_orientation_calibrated_offset'):
            from piper_l_task.support_region import select_support
            support,selection=select_support(depth,raw.astype(float)*metadata['depth_scale_m'],k,t,exclude,ring)
            report['support_region_selection']=selection
        from piper_l_task.cube_grasp import GO2_NORMAL_TRIAL, GO2_NORMAL_TRIAL_CLASSES, trial_enabled
        from piper_l_task.support_region import trial_table_plane, trial_coarse_table_plane
        orientation_depth=(raw.astype(float)*metadata['depth_scale_m'] if a.calibration_profile
                           and profile.get('normal_estimator')=='factory_depth_orientation_calibrated_offset' else None)
        if (trial_enabled() and a.object in GO2_NORMAL_TRIAL_CLASSES and a.stage=='fine'
                and not a.diagnostic_fixed_table and orientation_depth is not None):
            plane=trial_table_plane(depth,orientation_depth,k,t,exclude,support)
            report['support_normal_trial']=GO2_NORMAL_TRIAL
        elif (trial_enabled() and a.object in GO2_NORMAL_TRIAL_CLASSES
                and not a.diagnostic_fixed_table and orientation_depth is None):
            plane=trial_coarse_table_plane(depth,k,t,exclude,support)
            report['support_normal_trial']=GO2_NORMAL_TRIAL
        else:
            plane=table_plane(depth,k,t,exclude,legacy_desktop_roi=a.diagnostic_fixed_table,
                support_mask=support,orientation_depth_m=orientation_depth)
        report['support_plane_policy']='DIAGNOSTIC_FIXED_TABLE' if a.diagnostic_fixed_table else 'LIVE_RGBD'
        if a.diagnostic_fixed_table and a.calibration_profile and (profile.get('registered_table') or profile.get('session_table_reference') or profile.get('workcell_table_reference')):
            from piper_l_task.height_calibration import checked_registered_table,checked_session_table
            from piper_l_task.tabletop import points_from_depth
            ring &= ~exclude
            points,_,_=points_from_depth(depth,k,t,ring,stride=2)
            report['observed_depth_table']=plane
            if profile.get('workcell_table_reference'):
                from piper_l_task.workspace_geometry import check_table
                from piper_l_task.model import PiperLModel
                from piper_l_task.height_calibration import _checked_table_points
                tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
                n,d=check_table(profile,PiperLModel(flange_from_tcp=tcp).fk(sample['joints_rad']),ROOT)
                plane=_checked_table_points(points,n,d,assumption=profile['workcell_table_reference']['assumption'],
                    source='fixed_workcell_calibration_with_live_depth_check')
                report['height_calibration_profile']['table_reference_scope']=(
                    'cross-pose measured coverage; live depth rechecked' if profile.get('workspace_geometry_evidence')
                    else 'legacy independently height-checked view; not full-workspace calibration')
            elif profile.get('session_table_reference'):
                plane=checked_session_table(points,profile['session_table_reference'],sample,ROOT)
                report['height_calibration_profile']['table_reference_scope']='measured local view only; not global calibration'
            else:
                plane=checked_registered_table(points,profile['registered_table'])
        report['table']=plane
        report['diagnostic_only']=bool(a.diagnostic_fixed_table)
        if a.stage=='coarse':
            report.update(status='COARSE_VIEW_PROPOSAL_ONLY',grasp_geometry_valid=False,
                actual_start_joints_rad=sample['joints_rad'],gripper_width_m=sample['gripper_width_m'])
            print(json.dumps(dict(status=report['status'],grasp_geometry_valid=False)),flush=True)
            return 0
        from piper_l_task.object_grasp import geometry
        from piper_l_task.model import PiperLModel
        tcp=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']).fk(sample['joints_rad'])
        obj,options,quality=geometry(a.object,eligible[0],depth,k,t,plane,tcp=tcp,pregrasp_m=a.pregrasp_clearance_mm*.001,cube_size_m=a.cube_size_mm*.001)
        report.update(object_geometry=dict(class_name=obj.class_name,frame=obj.frame,
            surface_center_m=list(obj.surface_center_m),axis=list(obj.axis),width_m=obj.width_m),
            radius_m=obj.radius_m,rim_thickness_m=obj.rim_thickness_m,
            geometry_quality=quality,candidates=[dict(index=i,opening_m=c.opening_m,
                pregrasp=c.pregrasp.tolist(),grasp=c.grasp.tolist(),lift=c.lift.tolist()) for i,c in enumerate(options)],
            actual_start_joints_rad=sample['joints_rad'],status='GEOMETRY_PROPOSAL_ONLY',
            gripper_width_m=sample['gripper_width_m'],
            collision_checked=False,tcp_physical_point_accuracy_verified=False)
        print(json.dumps(dict(status=report['status'],target_base_m=obj.surface_center_m,candidates=len(options))),flush=True)
        return 0
    except Exception as exc:
        report.update(status='BLOCKED_NO_EXECUTION',reason=str(exc))
        from piper_l_task.object_grasp import ObjectGeometryRejected
        if isinstance(exc,ObjectGeometryRejected):report['geometry_failure']=exc.detail
        if a.diagnostic_fixed_table:
            from piper_l_task.workspace_geometry import GeometryValidationRequired
            if isinstance(exc,GeometryValidationRequired):
                report['geometry_validation']=dict(status='CROSS_POSE_VALIDATION_REQUIRED',**exc.detail)
        print(str(exc),file=sys.stderr);return 2
    finally:(out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


def _prepare_runtime(target):
    import contextlib
    from piper_l_task.d1_perception import D1Perception
    try:
        import torch
        torch.set_num_threads(min(6, max(2, os.cpu_count() or 6)))
    except Exception:
        pass
    with contextlib.redirect_stdout(sys.stderr):
        runtime=D1Perception(target)
        if not getattr(runtime.runtime.segmenter,'_remote_ready',False):
            try:
                dummy=np.zeros((720,1280,3),dtype=np.uint8)
                runtime.runtime.segmenter.predict(dummy)
            except Exception:
                pass
    return runtime


def worker(target):
    """Sequential fresh-image analysis; reuse only model weights, never reports."""
    import contextlib,io
    protocol=sys.stdout
    runtime=_prepare_runtime(target)
    print(json.dumps(dict(ready=True,target=target)),file=protocol,flush=True)
    for line in sys.stdin:
        request=json.loads(line)
        if request.get('close'):break
        captured=io.StringIO()
        try:
            with contextlib.redirect_stdout(captured),contextlib.redirect_stderr(captured):
                code=main(request['argv'],runtime)
        except Exception as exc:
            code=2;captured.write(repr(exc))
        print(json.dumps(dict(returncode=code,output=captured.getvalue())),file=protocol,flush=True)


def daemon_socket(sock_path, target):
    """Task-scoped read-only Unix socket worker; reuses weights across stage tools."""
    import contextlib,io
    sock_file=Path(sock_path)
    sock_file.unlink(missing_ok=True)
    srv=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
    srv.bind(str(sock_file))
    srv.listen(16)
    try:
        runtime=_prepare_runtime(target)
        print(json.dumps(dict(ready=True,target=target,socket=str(sock_file))),flush=True)
        while True:
            conn,_=srv.accept()
            try:
                with conn,conn.makefile('rw',encoding='utf-8') as f:
                    line=f.readline()
                    if not line:continue
                    req=json.loads(line)
                    if req.get('close'):
                        f.write(json.dumps(dict(closed=True))+'\n');f.flush()
                        break
                    if req.get('ping'):
                        f.write(json.dumps(dict(ready=True,target=target))+'\n');f.flush()
                        continue
                    captured=io.StringIO()
                    try:
                        with contextlib.redirect_stdout(captured),contextlib.redirect_stderr(captured):
                            code=main(req['argv'],runtime)
                    except Exception as exc:
                        code=2;captured.write(repr(exc))
                    f.write(json.dumps(dict(returncode=code,output=captured.getvalue()))+'\n');f.flush()
            except OSError:
                continue
    finally:
        srv.close()
        sock_file.unlink(missing_ok=True)


def _try_delegate_socket(argv):
    sock_path=os.environ.get('PIPER_VISION_WORKER_SOCK','')
    if not sock_path or not Path(sock_path).exists():
        return None
    try:
        with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as cli:
            cli.settimeout(60.)
            cli.connect(sock_path)
            with cli.makefile('rw',encoding='utf-8') as f:
                f.write(json.dumps(dict(argv=list(argv)))+'\n');f.flush()
                line=f.readline()
            if not line:return None
            resp=json.loads(line)
            if 'analysis worker target differs' in resp.get('output',''):
                return None
            out=resp.get('output','')
            if out:
                stream=sys.stdout if resp['returncode']==0 else sys.stderr
                print(out,end='' if out.endswith('\n') else '\n',file=stream,flush=True)
            return int(resp['returncode'])
    except OSError:
        return None


if __name__=='__main__':
    if len(sys.argv)==3 and sys.argv[1]=='--worker':
        worker(sys.argv[2])
    elif len(sys.argv)==4 and sys.argv[1]=='--daemon-socket':
        daemon_socket(sys.argv[2],sys.argv[3])
    else:
        delegated=_try_delegate_socket(sys.argv[1:])
        raise SystemExit(delegated if delegated is not None else main())
