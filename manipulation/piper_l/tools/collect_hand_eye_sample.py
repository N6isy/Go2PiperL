#!/usr/bin/env python3
"""One stationary eye-in-hand observation, camera HTTP + passive CAN only.

PiPER-L SDK math-only flange FK, explicit board profile. No SDK connection/control.
"""
import argparse
from collections import deque
import fcntl
import io
import json
import math
from pathlib import Path
import sys
import threading
import time
import urllib.request
import urllib.error
from scipy.spatial.transform import Rotation

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from piper_l_task.feedback import FeedbackStore,SOURCE_IDS,GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.sdk_geometry import flange_matrix
from piper_l_task.bench_home import healthy
from monitor_feedback import receive_loop
from piper_l_task.chessboard_geometry import load as load_board,object_points
from piper_l_task.rgbd_pair_policy import stationary_history_span,validate_snapshot_frame_timing,exposure_motion


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--reference-sample',type=Path)
    p.add_argument('--rgbd-only',action='store_true',help='stationary task observation; no checkerboard required')
    p.add_argument('--board-profile',type=Path,help='explicit board geometry; default preserves11x8 corners/6mm')
    a=p.parse_args()
    board=load_board(a.board_profile)
    pattern=(board['inner_columns'],board['inner_rows'])
    if a.reference_sample and json.loads(a.reference_sample.read_text())['board']!=board:
        raise ValueError('reference and requested chessboard geometry differ')
    a.output.mkdir(parents=True,exist_ok=False)
    import can
    lock=open('/tmp/piper_l_bench_home_can0.lock','a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    done=threading.Event()
    history,raw=deque(maxlen=600),deque(maxlen=20000)
    history_lock,raw_lock=threading.Lock(),threading.Lock()
    bus=reader=sampler=None
    try:
        try:
            with urllib.request.urlopen('http://127.0.0.1:8766/api/status',timeout=1)as response:camera_status=json.load(response)
        except (OSError,ValueError):camera_status={}
        history_span=stationary_history_span(camera_status)
        bus,store=open_feedback_capture(can.Bus,interface='socketcan',channel='can0',
            can_filters=[dict(can_id=i,can_mask=0x7FF,extended=False) for i in SOURCE_IDS+(GRIPPER_ID,)])
        wall,mono=store.wall_anchor,store.started
        reader=threading.Thread(target=receive_loop,args=(bus,store,done,raw,raw_lock),daemon=True)
        reader.start()
        def sample():
            while not done.wait(.005):
                health=store.view()[1]
                if health['fault']: return
                if health['missing'] or health['stale']:
                    if time.monotonic()-mono>3.: store.fail('stationary capture feedback lost')
                    continue
                try:
                    s=store.snapshot()
                    healthy(s)
                    if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):
                        raise RuntimeError('calibration requires enabled CAN/J and no teaching')
                    with history_lock: history.append(s)
                except Exception as exc:
                    store.fail(str(exc)); return
        sampler=threading.Thread(target=sample,daemon=True); sampler.start()
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline:
            if store.fault: raise RuntimeError(store.fault)
            with history_lock:
                enough=(len(history)>80 and history[-1].source_times[1]-history[0].source_times[1]>=history_span)
            if enough: break
            time.sleep(.02)
        else: raise TimeoutError('no stationary arm history')
        # A single delayed USB2 frame must not invalidate a completed fine-tune
        # history.  Reject it, then acquire a NEW fresh frame while the arm
        # remains stationary; never accept an over-age or mismatched timestamp.
        # No actuator commands are sent here.  Persistent failures still abort.
        rejected_timing=[]
        http_503_rejections=[]
        rejected_exposures=[]
        rejected_stamp=None
        max_camera_attempts=6
        for camera_attempt in range(max_camera_attempts):
            try:
                with urllib.request.urlopen('http://127.0.0.1:8766/api/snapshot.npz?fresh=1',timeout=5.) as response:
                    payload=response.read(10_000_001)
                image_received_wall=time.time()
            except urllib.error.HTTPError as exc:
                # HTTP 503 means that the server has no frame meeting its original
                # 200 ms freshness condition. Do not weaken that condition or
                # accept cached pictures: retry a NEW snapshot request within
                # the bounded timing retry budget.
                if exc.code != 503 or 'no fresh camera frame' not in str(exc.reason).lower():
                    raise RuntimeError('腕相机快照 HTTP 错误 '+str(exc.code)+': '+str(exc.reason)) from None
                rejection=dict(phase="CAMERA_SNAPSHOT_HTTP503_RETRY",attempt=camera_attempt+1,
                    maximum_attempts=max_camera_attempts,http_code=503,reason=str(exc.reason))
                http_503_rejections.append(rejection)
                (a.output/'camera_http_503_rejections.json').write_text(
                    json.dumps(http_503_rejections,ensure_ascii=False,indent=2)+'\n')
                print(json.dumps(rejection,ensure_ascii=False),flush=True)
                if store.fault:
                    raise RuntimeError(store.fault)
                if camera_attempt==max_camera_attempts-1:
                    raise RuntimeError(f'腕相机连续{max_camera_attempts}次返回503 no fresh camera frame；未取得有效新图像，不继续规划') from None
                time.sleep(.25)
                continue
            except urllib.error.URLError as exc:
                raise RuntimeError('腕相机服务不可用，未取得新图像；请在另一终端运行 '
                    '`bash run_desktop.sh camera` 并保持运行，确认 http://127.0.0.1:8766 '
                    '有实时画面后再启动任务。原始错误：'+str(exc.reason)) from None
            if len(payload)>10_000_000: raise RuntimeError('unexpected snapshot size')
            with np.load(io.BytesIO(payload),allow_pickle=False) as recording:
                color=recording['color_bgr'].copy()
                metadata=json.loads(str(recording['metadata_json']))
            if metadata['serial']!='233622079350' or metadata['timestamp_domain']!='timestamp_domain.global_time':
                raise ValueError('unverified camera or timestamp domain')
            if any(metadata['distortion_coefficients']):
                raise ValueError('nonzero distortion needs an explicit matching camera model')
            if rejected_stamp is not None and metadata['frame_stamp_s']<=rejected_stamp:
                raise ValueError('camera freshness retry did not advance source timestamp')
            try:
                timing=validate_snapshot_frame_timing(metadata,image_received_wall)
            except ValueError as exc:
                if not str(exc).startswith('camera frame timestamp is stale or not host-synchronized:'):
                    raise
                rejected_stamp=metadata['frame_stamp_s']
                rejection=dict(attempt=camera_attempt+1,frame_stamp_s=rejected_stamp,
                    frame_received_wall_s=metadata['frame_received_wall_s'],error=str(exc))
                rejected_timing.append(rejection)
                (a.output/'camera_timing_rejections.json').write_text(
                    json.dumps(rejected_timing,ensure_ascii=False,indent=2)+'\n')
                print(json.dumps(dict(phase="CAMERA_TIMING_RETRY_REJECTED_FRAME",**rejection)),flush=True)
                if camera_attempt==max_camera_attempts-1: raise
                if store.fault: raise RuntimeError(store.fault)
                time.sleep(.5)
                continue
            frame_mono=mono+metadata['frame_stamp_s']-wall
            time.sleep(.1)
            if store.fault: raise RuntimeError(store.fault)
            with history_lock: observations=list(history)
            selected=min(observations,key=lambda s:max(abs(t-frame_mono) for t in s.source_times[1:4]))
            delta=max(abs(t-frame_mono) for t in selected.source_times[1:4])
            steady=[s for s in observations if frame_mono-.5<=s.source_times[1]<=frame_mono+.1]
            ranges=None
            if delta>.03:
                rejection_reason='camera and six joint-pair source timestamps differ >30ms'
                issue='frame_joint_time_mismatch'
            elif len(steady)<50 or steady[-1].source_times[1]-steady[0].source_times[1]<.4:
                rejection_reason='insufficient stationary history around image'
                issue='stationary_history_incomplete'
            else:
                issue,ranges=exposure_motion([s.joints+s.motors for s in steady])
                rejection_reason='arm moved during stationary exposure'
            if issue:
                retry=(a.rgbd_only and issue!='joint_range_exceeded' and camera_attempt<max_camera_attempts-1)
                rejected_stamp=metadata['frame_stamp_s']
                rejection=dict(attempt=camera_attempt+1,frame_stamp_s=rejected_stamp,
                    reason=issue,retry=retry,limit_deg=.15,motor_limit_deg=.25,joint_camera_max_delta_s=delta)
                if ranges is not None:
                    rejection.update(joint_ranges_deg=np.degrees(ranges[:6]).tolist(),
                                     motor_ranges_deg=np.degrees(ranges[6:]).tolist())
                rejected_exposures.append(rejection)
                (a.output/'stationary_exposure_rejections.json').write_text(json.dumps(rejected_exposures,indent=2)+'\n')
                print(json.dumps(dict(phase='STATIONARY_EXPOSURE_REJECTED',**rejection)),flush=True)
                (a.output/f'camera_stationary_rejected_{camera_attempt+1}.npz').write_bytes(payload)
                if not retry:
                    raise ValueError(rejection_reason)
                # Use a new exposure window, keeping the same arm/encoder checks.
                time.sleep(.6)
                if store.fault: raise RuntimeError(store.fault)
                continue
            break
        (a.output/'camera_snapshot.npz').write_bytes(payload)
        (a.output/'camera_metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
        cv2.imwrite(str(a.output/'color.png'),color)
        (a.output/'camera_timing.json').write_text(json.dumps(timing,indent=2)+'\n')
        if a.rgbd_only:
            with np.load(io.BytesIO(payload),allow_pickle=False) as recording:
                depth=recording['depth_u16'].copy()
            np.savez_compressed(a.output/'rgbd.npz',color_bgr=color,depth_u16=depth)
            k=dict(metadata['intrinsics'],distortion_model='none_rectified')
            rgbd_metadata=dict(schema_version=1,aligned_to='color',depth_encoding='uint16',
                frame_id='piper_l_camera_color_optical_frame',depth_scale_m=metadata['depth_scale_m'],
                color_stamp_s=metadata['frame_stamp_s'],depth_stamp_s=metadata['depth_stamp_s'],
                timestamp_domain=metadata['timestamp_domain'],
                camera=dict(serial_number=metadata['serial']),intrinsics=k,
                original_distortion_coefficients=metadata['distortion_coefficients'])
            from piper_l_task.rgbd_record import validate_record
            validate_record(a.output/'rgbd.npz',rgbd_metadata)
            (a.output/'metadata.json').write_text(json.dumps(rgbd_metadata,indent=2)+'\n')
            report=dict(schema_version=1,kind='STATIONARY_TABLETOP_RGBD',units='m_rad',
                joints_rad=list(selected.joints),motor_positions_rad=list(selected.motors),
                gripper_width_m=store.view()[0][GRIPPER_ID].values[1],
                camera_stamp_s=metadata['frame_stamp_s'],joint_camera_max_delta_s=delta,
                stationary_span_s=steady[-1].source_times[1]-steady[0].source_times[1],
                max_stationary_range_deg=math.degrees(float(np.max(ranges))),
                base_from_flange=flange_matrix(selected.joints).tolist(),
                hardware_execution_permitted=False)
            (a.output/'sample.json').write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(dict(output=str(a.output),**report)),flush=True)
            return
        found,corners=cv2.findChessboardCornersSB(cv2.cvtColor(color,cv2.COLOR_BGR2GRAY),pattern,cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found: raise ValueError('full 11x8 inner-corner board not visible')
        k=metadata['intrinsics']
        camera=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1]],float)
        obj=object_points(board).astype(np.float32)
        candidates=[]
        for reverse in (False,True) if a.reference_sample else (False,):
            ordered=corners[::-1].copy() if reverse else corners
            success,r,t=cv2.solvePnP(obj,ordered,camera,np.zeros(5),flags=cv2.SOLVEPNP_ITERATIVE)
            if not success or t[2,0]<=0: continue
            distance=0.
            if a.reference_sample:
                reference=np.asarray(json.loads(a.reference_sample.read_text())['camera_optical_from_board'])
                distance=float(np.degrees(Rotation.from_matrix(reference[:3,:3].T@cv2.Rodrigues(r)[0]).magnitude()))
            candidates.append((distance,reverse,ordered,r,t))
        if not candidates: raise ValueError('board pose solution failed')
        orientation_delta,reversed_order,corners,rvec,tvec=min(candidates,key=lambda item:item[0])
        if orientation_delta>35.: raise ValueError('board orientation left small-motion envelope; board moved or origin ambiguous')
        reprojection,_=cv2.projectPoints(obj,rvec,tvec,camera,np.zeros(5))
        rms=float(np.sqrt(np.mean(np.sum((reprojection.reshape(-1,2)-corners.reshape(-1,2))**2,axis=1))))
        if rms>.8: raise ValueError('board reprojection RMS >0.8pixel')
        camera_from_board=np.eye(4)
        camera_from_board[:3,:3]=cv2.Rodrigues(rvec)[0]
        camera_from_board[:3,3]=tvec[:,0]
        base_from_flange=flange_matrix(selected.joints)
        angle_invariant_error=None
        if a.reference_sample:
            reference_sample=json.loads(a.reference_sample.read_text())
            a0=np.asarray(reference_sample['base_from_flange'])
            b0=np.asarray(reference_sample['camera_optical_from_board'])
            arm_angle=float(np.degrees(Rotation.from_matrix(a0[:3,:3].T@base_from_flange[:3,:3]).magnitude()))
            image_angle=float(np.degrees(Rotation.from_matrix(b0[:3,:3]@camera_from_board[:3,:3].T).magnitude()))
            angle_invariant_error=abs(arm_angle-image_angle)
            if angle_invariant_error>1.:
                raise ValueError('image-observed rotation disagrees with joint rotation >1deg; no next pose')
        report=dict(schema_version=1,units='m_rad',board=board,
            camera_stamp_s=metadata['frame_stamp_s'],joint_camera_max_delta_s=delta,
            stationary_span_s=steady[-1].source_times[1]-steady[0].source_times[1],
            max_stationary_range_deg=math.degrees(float(np.max(ranges))),
            joints_rad=list(selected.joints),motor_positions_rad=list(selected.motors),
            joint_pair_source_times_mono=list(selected.source_times[1:4]),
            base_from_flange=base_from_flange.tolist(),camera_optical_from_board=camera_from_board.tolist(),
            flange_pose_source='pinned official PiPER-L URDF FK of actual joint feedback; no TCP offset',
            image_corners=corners.reshape(-1,2).tolist(),reprojection_rms_px=rms,
            corner_order_reversed=reversed_order,reference_rotation_delta_deg=orientation_delta,
            arm_image_rotation_invariant_error_deg=angle_invariant_error,
            corner_origin_policy='small wrist motion continuity relative to first sample' if a.reference_sample else 'first sample origin',
            board_origin_consistency_verified=False,hand_eye_solved=False,hardware_execution_permitted=False)
        (a.output/'sample.json').write_text(json.dumps(report,indent=2)+'\n')
        overlay=color.copy(); cv2.drawChessboardCorners(overlay,pattern,corners,True)
        cv2.circle(overlay,tuple(np.rint(corners[0,0]).astype(int)),10,(0,230,255),2)
        cv2.drawFrameAxes(overlay,camera,np.zeros(5),rvec,tvec,.03)
        cv2.imwrite(str(a.output/'corners.png'),overlay)
        print(json.dumps(dict(output=str(a.output),corners=len(obj),reprojection_rms_px=rms,
            joint_camera_max_delta_s=delta,joints_deg=[math.degrees(q) for q in selected.joints],
            board_distance_m=float(tvec[2,0]),hand_eye_solved=False)),flush=True)
    finally:
        done.set()
        for thread in (reader,sampler):
            if thread is not None: thread.join(.2)
        if bus is not None and (reader is None or not reader.is_alive()): bus.shutdown()
        with raw_lock:
            with (a.output/'raw_can.jsonl').open('w') as log:
                for row in raw: log.write(json.dumps(row)+'\n')
        lock.close()


if __name__=='__main__': main()
