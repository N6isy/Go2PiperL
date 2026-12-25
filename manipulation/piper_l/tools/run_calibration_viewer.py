#!/usr/bin/env python3
"""Loopback-only wrist camera + checkerboard preview. No CAN or arm SDK."""
import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import io
from pathlib import Path
import signal
import sys
import threading
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT.parents[1]/'vision'))
from perception_runtime.realsense_source import RealSenseSource
from perception_runtime.models import CameraIntrinsics
from piper_l_task.rgbd_pair_policy import PairingGuard,D1CapturePairing,SavedCameraFrame


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--serial',required=True)
    p.add_argument('--port',type=int,default=8766)
    p.add_argument('--mode',choices=('board','tabletop'),default='board')
    p.add_argument('--stream-profile',type=Path)
    a=p.parse_args()
    stream=dict(serial=a.serial,color_width=1280,color_height=720,depth_width=848,depth_height=480,fps=30,warmup_frames=20)
    if a.stream_profile:
        configured=json.loads(a.stream_profile.read_text())
        if configured.get('serial')!=a.serial:raise ValueError('capture profile camera serial differs')
        for key in stream:stream[key]=configured[key]
    state=dict(jpeg=None,generation=0,frame_at=None,fps=0.,error=None,
        latest_color=None,latest_depth=None,intrinsics=None,corners=None,board_at=0.,snapshot_metadata=None,
        rejected_pairs=0,usb=None,board=dict(found=False,distance_m=None))
    cond=threading.Condition()
    done=threading.Event()

    def camera():
        source=RealSenseSource(stream)
        try:
            source.start()
            with cond:state['usb']=source.profile.get_device().get_info(source.rs.camera_info.usb_type_descriptor)
            pairs=PairingGuard(time.monotonic())
            if a.stream_profile:
                sys.path.insert(0,str(ROOT.parent/'src/d1_manipulation/python'))
                import yaml
                params=yaml.safe_load((ROOT.parent/'src/d1_manipulation/config/perception_adapter.yaml').read_text())['d1_detect_target']['ros__parameters']
                pairs=D1CapturePairing(time.monotonic(),params)
            arrivals=deque(maxlen=60)
            last_jpeg=0.
            while not done.is_set():
                aligned=source.align.process(source.pipeline.wait_for_frames(2000))
                color_frame=aligned.get_color_frame()
                depth_frame=aligned.get_depth_frame()
                if not color_frame or not depth_frame: raise RuntimeError('missing aligned RGB-D frame')
                if isinstance(pairs,D1CapturePairing):
                    selected=pairs.select(SavedCameraFrame(color_frame),SavedCameraFrame(depth_frame),time.monotonic());accepted=selected is not None
                    if accepted:color_frame,depth_frame=selected
                else:
                    accepted=pairs.accept(color_frame.get_timestamp()*.001,depth_frame.get_timestamp()*.001,
                        str(color_frame.get_frame_timestamp_domain()),str(depth_frame.get_frame_timestamp_domain()),time.monotonic())
                with cond:state['rejected_pairs']=pairs.rejected
                if not accepted:continue
                color=np.asanyarray(color_frame.get_data()).copy()
                depth=np.asanyarray(depth_frame.get_data()).copy()
                raw_intr=color_frame.profile.as_video_stream_profile().intrinsics
                intr=CameraIntrinsics(raw_intr.fx,raw_intr.fy,raw_intr.ppx,raw_intr.ppy,raw_intr.width,raw_intr.height)
                metadata=dict(serial=a.serial,frame_stamp_s=color_frame.get_timestamp()*.001,frame_received_wall_s=time.time(),
                    depth_stamp_s=depth_frame.get_timestamp()*.001,depth_scale_m=source.depth_scale_m,
                    timestamp_domain=str(color_frame.get_frame_timestamp_domain()),
                    intrinsics=dict(fx=intr.fx,fy=intr.fy,cx=intr.cx,cy=intr.cy,width=intr.width,height=intr.height),
                    distortion_coefficients=list(raw_intr.coeffs),distortion_model=str(raw_intr.model),
                    hardware_execution_permitted=False)
                if isinstance(pairs,D1CapturePairing):metadata['camera_pairing']=pairs.evidence
                now=time.monotonic(); arrivals.append(now)
                with cond:
                    state['latest_color']=color
                    state['latest_depth']=depth
                    state['intrinsics']=intr
                    state['snapshot_metadata']=metadata
                    state['frame_at']=now
                    state['fps']=(len(arrivals)-1)/(arrivals[-1]-arrivals[0]) if len(arrivals)>1 else 0.
                    corners=state['corners'].copy() if state['corners'] is not None and now-state['board_at']<2.5 else None
                if now-last_jpeg<.09:
                    continue
                shown=color.copy()
                if corners is not None:
                    cv2.drawChessboardCorners(shown,(11,8),corners,True)
                    origin=tuple(np.rint(corners[0,0]).astype(int))
                    cv2.circle(shown,origin,9,(0,230,255),2)
                    cv2.putText(shown,'0',origin,cv2.FONT_HERSHEY_SIMPLEX,.7,(0,230,255),2)
                ok,jpeg=cv2.imencode('.jpg',shown,[cv2.IMWRITE_JPEG_QUALITY,85])
                if not ok: raise RuntimeError('JPEG encoding failed')
                with cond:
                    state['jpeg']=jpeg.tobytes(); state['generation']+=1
                    cond.notify_all()
                last_jpeg=now
        except Exception as exc:
            with cond:
                state['error']='相机采集停止：'+str(exc); cond.notify_all()
        finally:
            source.stop()

    def detector():
        if a.mode!='board':return
        obj=np.zeros((11*8,3),np.float32)
        obj[:,:2]=np.mgrid[0:11,0:8].T.reshape(-1,2)*.006
        while not done.wait(.3):
            with cond:
                color=None if state['latest_color'] is None else state['latest_color'].copy()
                intr=state['intrinsics']
            if color is None: continue
            try:
                found,corners=cv2.findChessboardCornersSB(cv2.cvtColor(color,cv2.COLOR_BGR2GRAY),
                    (11,8),cv2.CALIB_CB_NORMALIZE_IMAGE)
                distance=None
                if found:
                    k=np.array([[intr.fx,0,intr.cx],[0,intr.fy,intr.cy],[0,0,1]],float)
                    ok,_,t=cv2.solvePnP(obj,corners,k,np.zeros(5),flags=cv2.SOLVEPNP_ITERATIVE)
                    if ok and t[2,0]>0: distance=float(t[2,0])
                with cond:
                    state['corners']=corners if found else None
                    state['board_at']=time.monotonic()
                    state['board']=dict(found=bool(found),distance_m=distance)
            except Exception:
                with cond:
                    state['corners']=None
                    state['board']=dict(found=False,distance_m=None)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*_): pass
        def do_GET(self):
            path=self.path.split('?')[0]
            if path=='/':
                payload=(ROOT/('web/tabletop_view.html' if a.mode=='tabletop' else 'web/calibration_view.html')).read_bytes()
                self.send_response(200); self.send_header('Content-Type','text/html; charset=utf-8')
                self.send_header('Content-Length',str(len(payload))); self.end_headers(); self.wfile.write(payload)
            elif path=='/api/status':
                with cond:
                    age=None if state['frame_at'] is None else time.monotonic()-state['frame_at']
                    board=state['board'].copy()
                    if time.monotonic()-state['board_at']>2.5: board=dict(found=False,distance_m=None)
                    payload=json.dumps(dict(serial=a.serial,usb=state['usb'],stream=stream,frame_age_s=age,fps=state['fps'],error=state['error'],board=board,
                        rejected_pairs=state['rejected_pairs'])).encode()
                self.send_response(200); self.send_header('Content-Type','application/json')
                self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(payload)))
                self.end_headers(); self.wfile.write(payload)
            elif path=='/api/snapshot.npz':
                with cond:
                    if self.path.endswith('?fresh=1'):
                        generation=state['generation']
                        cond.wait_for(lambda:state['generation']!=generation or state['error']or done.is_set(),timeout=1.)
                    if state['frame_at'] is None or time.monotonic()-state['frame_at']>.2 or state['error']:
                        self.send_error(503,'no fresh camera frame'); return
                    color=state['latest_color'].copy()
                    depth=state['latest_depth'].copy()
                    metadata=state['snapshot_metadata'].copy()
                buffer=io.BytesIO()
                # Board-local consumers use loopback. DEFLATE at1280x720
                # exceeded the existing freshness budget on ARM; NPZ remains
                # lossless and uses the same keys/dtypes without compression.
                np.savez(buffer,color_bgr=color,depth_u16=depth,metadata_json=np.asarray(json.dumps(metadata)))
                payload=buffer.getvalue()
                self.send_response(200); self.send_header('Content-Type','application/octet-stream')
                self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(payload)))
                self.end_headers(); self.wfile.write(payload)
            elif path=='/stream.mjpg':
                self.send_response(200); self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control','no-store'); self.end_headers()
                generation=-1
                try:
                    while not done.is_set():
                        with cond:
                            cond.wait_for(lambda:state['generation']!=generation or done.is_set(),timeout=2.)
                            if done.is_set(): break
                            if state['jpeg'] is None or state['generation']==generation: continue
                            jpeg=state['jpeg']; generation=state['generation']
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(jpeg)).encode()+b'\r\n\r\n'+jpeg+b'\r\n')
                        self.wfile.flush()
                except (BrokenPipeError,ConnectionResetError): pass
            else:
                self.send_error(404)

    server=ThreadingHTTPServer(('127.0.0.1',a.port),Handler)
    server.daemon_threads=True
    threads=[threading.Thread(target=target,daemon=True) for target in ((camera,detector) if a.mode=='board' else (camera,))]
    for thread in threads: thread.start()
    def interrupt(*_): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupt)
    print(f'CALIBRATION VIEW: http://127.0.0.1:{a.port}; camera-only, no arm control',flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt: pass
    finally:
        done.set()
        with cond: cond.notify_all()
        server.server_close()
        for thread in threads: thread.join(3.)


if __name__=='__main__': main()
