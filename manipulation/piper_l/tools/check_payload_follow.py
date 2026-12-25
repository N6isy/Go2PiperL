#!/usr/bin/env python3
"""Wrist RGB reference / post-lift verification. NO CAN or SDK connection."""
import argparse,hashlib,io,itertools,json,sys,time,urllib.request
from urllib.error import HTTPError
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parents[1]/'vision'),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.payload_follow import assess
from piper_l_task.model import PiperLModel
from piper_l_task.height_calibration import hand_eye_for_report
from piper_l_task.object_grasp import body_from_report as cube_from_report
from piper_l_task.d1_perception import load_model_profile
from piper_l_task.rgbd_pair_policy import validate_snapshot_frame_timing


def timing(stage, started):
    print(json.dumps(dict(vision_stage=stage, elapsed_s=time.monotonic()-started)), flush=True)


def post_lift_snapshot(ref, pose_wall, after_stamp=None):
    """Read a new snapshot, keeping rejected timing samples out of the evidence."""
    for attempt in range(1, 4):
        metadata = {}
        try:
            with urllib.request.urlopen('http://127.0.0.1:8766/api/snapshot.npz?fresh=1', timeout=2) as response:
                payload = response.read(10_000_001)
            received = time.time()
        except HTTPError as exc:
            if exc.code != 503 or 'no fresh camera frame' not in str(exc.reason).lower():
                raise
            reason = 'camera server has no fresh frame'
        else:
            if len(payload) > 10_000_000:
                raise ValueError('unexpected RGB-D snapshot size')
            with np.load(io.BytesIO(payload), allow_pickle=False) as z:
                metadata = json.loads(str(z['metadata_json']))
                if metadata['serial'] != ref['camera_serial']:
                    raise ValueError('post-lift camera serial changed')
                if any(abs(metadata['intrinsics'][k]-ref['intrinsics'][k]) > .01
                       for k in ('fx','fy','cx','cy','width','height')):
                    raise ValueError('post-lift RGB intrinsics changed')
                try:
                    validate_snapshot_frame_timing(metadata, received, max_transfer_s=2.)
                    stamp = metadata['frame_stamp_s']
                    if not pose_wall-.2 <= stamp <= received:
                        raise ValueError('frame is before the post-lift pose or in the future')
                    if after_stamp is not None and stamp <= after_stamp:
                        raise ValueError('post-lift frame timestamp did not advance')
                except ValueError as exc:
                    reason = str(exc)
                else:
                    return z['color_bgr'].copy(), z['depth_u16'].copy(), metadata
        print(json.dumps(dict(vision_stage='snapshot_rejected', attempt=attempt, reason=reason,
                              frame_stamp_s=metadata.get('frame_stamp_s'), after_stamp_s=after_stamp)),
              flush=True)
    raise ValueError('no fresh distinct post-lift frame after 3 requests: '+reason)


def detect(color,raw,m,target='yellow_cube',expected_pixel=None,*,perception=None):
    from piper_l_task.d1_perception import D1Perception
    if perception is None:
        started=time.monotonic()
        perception=D1Perception(target)
        timing('model_initialized',started)
    k=m['intrinsics'];depth=raw.astype(np.float32)*m['depth_scale_m']
    started=time.monotonic()
    detections,selected,_=perception.process(color,depth,k,target,'fine')
    timing('inference',started)
    # RGB-only tracking after actual grip: close-range depth may be invalid.
    # Never feed these partial-mask data back into the descent planner.
    if expected_pixel is not None:
        from d1_perception_adapter.core import select_class_mask_near_pixel
        eligible = [d for d in detections if d.confidence >= .65 and d.mask_pixels >= 200]
        selected = select_class_mask_near_pixel(eligible, target, expected_pixel)
    elif selected is not None and (selected.confidence < .65 or selected.mask_pixels < 200):
        selected = None
    if selected is None and expected_pixel is not None and target in ('yellow_cube','zucchini'):
        from piper_l_task.d1_held_color import component
        result=component(color,expected_pixel,target)
        if result['accepted']:return list(map(float,result['bbox']))
    if selected is None:raise ValueError(f'no valid held RGB evidence for {target}; hold, do not carry')
    return list(map(float,selected.bbox_xyxy))


def projection(cube,camera,k):
    dims=np.asarray(cube['dimensions_m']);pose=np.asarray(cube['pose_base'])
    corners=np.array(list(itertools.product(*[(-x/2,x/2) for x in dims])))
    world=corners@pose[:3,:3].T+pose[:3,3]
    inv=np.linalg.inv(camera);pc=world@inv[:3,:3].T+inv[:3,3]
    if np.min(pc[:,2])<.02:raise ValueError('payload projection behind/too close to camera')
    u=k['fx']*pc[:,0]/pc[:,2]+k['cx'];v=k['fy']*pc[:,1]/pc[:,2]+k['cy']
    return np.array([u.min(),v.min(),u.max(),v.max()])


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('reference','verify'))
    for name in ('output','observation','object-report','contact-log','reference','pose'):
        p.add_argument('--'+name,type=Path)
    p.add_argument('--allow-recorded',action='store_true',help='offline reference diagnostic only, never execution evidence')
    p.add_argument('--preload-ready',type=Path,help='verify only: load the model before waiting for the lift pose')
    a=p.parse_args()
    if a.output is None:p.error('--output required')
    if a.preload_ready and a.mode!='verify':p.error('--preload-ready requires verify')
    if a.output.exists():raise FileExistsError(a.output)
    report=dict(hardware_control_sent=False,object_follow_verified=False)
    try:
        tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
        model=PiperLModel(flange_from_tcp=tcp);flange=PiperLModel(flange_from_tcp=np.eye(4))
        if a.mode=='reference':
            if not all((a.observation,a.object_report,a.contact_log)):p.error('reference requires observation/object-report/contact-log')
            obs=a.observation;s=json.loads((obs/'sample.json').read_text());m=json.loads((obs/'metadata.json').read_text())
            if not a.allow_recorded and not 0<=time.time()-s['camera_stamp_s']<=120:raise ValueError('fresh held observation required')
            with np.load(obs/'rgbd.npz',allow_pickle=False) as z:color=z['color_bgr'];raw=z['depth_u16']
            obj=json.loads(a.object_report.read_text());target=obj['target_class'];hand,_=hand_eye_for_report(obj,ROOT)
            h=hand['flange_from_camera_optical'];camera=flange.fk(s['joints_rad'])@np.asarray(h)
            body=cube_from_report(obj)
            expected=projection(body,camera,m['intrinsics'])
            bbox=detect(color,raw,m,target,(expected[:2]+expected[2:])/2)
            report.update(kind='AUTOMATIC_HELD_CUBE_RGB_REFERENCE',created_wall_s=time.time(),
                selected_model_profile=load_model_profile(target),
                recorded_replay=bool(a.allow_recorded),joints_rad=s['joints_rad'],bbox=bbox,
                rgb_target_verified=True,rgb_target_class=target,camera_frame_stamp_s=s['camera_stamp_s'],
                cube=body,intrinsics=m['intrinsics'],camera_serial=m['camera']['serial_number'],
                flange_from_camera_optical=h,base_from_camera=camera.tolist(),
                contact_log_sha256=hashlib.sha256(a.contact_log.read_bytes()).hexdigest(),
                physical_contact_confirmed_by_operator=False)
        else:
            if not a.reference or not a.pose:p.error('verify requires reference/pose')
            ref=json.loads(a.reference.read_text())
            if ref.get('selected_model_profile') and ref['selected_model_profile']!=load_model_profile(ref['rgb_target_class']):
                raise ValueError('object model changed after contact reference; do not carry')
            if ref.get('recorded_replay') is not False:raise ValueError('recorded reference cannot authorize actual carry')
            perception=None
            if a.preload_ready:
                started=time.monotonic()
                print(json.dumps(dict(vision_stage='model_initializing')),flush=True)
                from piper_l_task.d1_perception import D1Perception
                perception=D1Perception(ref['rgb_target_class'])
                timing('model_initialized',started)
                with a.preload_ready.open('x'):
                    pass
                if sys.stdin.readline().strip()!='verify':
                    raise ValueError('missing post-lift verification request')
            pose=json.loads(a.pose.read_text())
            if not 0<=time.time()-pose['wall_s']<=5:raise ValueError('fresh held post-lift pose required')
            camera=flange.fk(pose['joints_rad'])@np.array(ref['flange_from_camera_optical'])
            n=np.array(ref['cube']['normal']);rise=float((model.fk(pose['joints_rad'])[:3,3]-model.fk(ref['joints_rad'])[:3,3])@n)
            if not .08<=rise<=.12:raise ValueError('actual lift displacement not established')
            started=time.monotonic()
            print(json.dumps(dict(vision_stage='snapshot_requested')),flush=True)
            color,raw,m=post_lift_snapshot(ref,pose['wall_s'])
            timing('snapshot_validated',started)
            k=m['intrinsics']
            static0=projection(ref['cube'],np.array(ref['base_from_camera']),k);static1=projection(ref['cube'],camera,k)
            b=np.array(ref['bbox']);scale=(static1[2:]-static1[:2])/(static0[2:]-static0[:2])
            center=(static1[:2]+static1[2:])/2+((b[:2]+b[2:])/2-(static0[:2]+static0[2:])/2)*scale
            size=(b[2:]-b[:2])*scale;static=np.r_[center-size/2,center+size/2]
            expected_pixel=(np.array(ref['bbox'][:2])+ref['bbox'][2:])/2
            print(json.dumps(dict(vision_stage='inference_started')),flush=True)
            observed=detect(color,raw,m,ref['rgb_target_class'],expected_pixel,perception=perception)
            report.update(assess(ref['bbox'],observed,static),lift_distance_m=rise,observed_bbox=observed,
                static_prediction_bbox=static.tolist(),reference_sha256=hashlib.sha256(a.reference.read_bytes()).hexdigest())
            if not report['object_follow_verified']:raise ValueError(report['reason'])
            if ref['rgb_target_class'] in ('yellow_cube','zucchini'):
                started=time.monotonic()
                print(json.dumps(dict(vision_stage='three_frame_check_started')),flush=True)
                from piper_l_task.d1_held_color import component
                evidence=[component(color,expected_pixel,ref['rgb_target_class'])];last=m['frame_stamp_s']
                for _ in range(2):
                    image,_,meta=post_lift_snapshot(ref,pose['wall_s'],after_stamp=last)
                    evidence.append(component(image,expected_pixel,ref['rgb_target_class']));last=meta['frame_stamp_s']
                report['d1_held_color_frames']=evidence
                if not all(x['accepted'] for x in evidence):raise ValueError('D1 three-frame held-color verification failed')
                timing('three_frame_check_complete',started)
        code=0
    except Exception as e:report.update(reason=str(e),object_follow_verified=False);code=2
    with a.output.open('x') as f:json.dump(report,f,indent=2)
    print(json.dumps(report));return code


if __name__=='__main__':raise SystemExit(main())
