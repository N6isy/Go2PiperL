#!/usr/bin/env python3
"""Local live camera/depth/CAN/task monitor. GET only; NEVER sends CAN commands."""
import argparse,io,json,math,sys,threading,time,urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parents[1]/'vision'),str(ROOT.parent/'src/d1_manipulation/python'),str(ROOT/'tools')]
from piper_l_task.feedback import SOURCE_IDS,GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.height_calibration import read_profile,refine_hand_eye,apply_near_depth
from piper_l_task.tabletop import table_plane
from piper_l_task.sensor_geometry import require_live_profile,qualification
from piper_l_task.live_monitor import probe_depth,model_clearances
from piper_l_task.model import PiperLModel
from perception_runtime.models import CameraIntrinsics


def optional_status_json(path):
    """Transient or legacy empty task state cannot bring down the monitor API."""
    try:
        return json.loads(Path(path).read_text())
    except (OSError,ValueError,TypeError):
        return None


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=int,default=8768)
    p.add_argument('--profile',type=Path,default=ROOT/'config/grasp_sensor_calibration.json')
    p.add_argument('--task-root',type=Path,help='otherwise follow the latest D1 cube task')
    p.add_argument('--sdk-site',type=Path,default=Path('/home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages'))
    p.add_argument('--raw-preview',action='store_true',help='display camera/CAN without a duplicate detector competing with the task')
    a=p.parse_args()
    profile=read_profile(a.profile,ROOT);require_live_profile(profile);sensor_validation=qualification(profile,ROOT)
    hand=refine_hand_eye(json.loads((ROOT/'config/hand_eye_20261024.json').read_text()),profile)
    H=np.asarray(hand['flange_from_camera_optical']);model=PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    flange=PiperLModel(flange_from_tcp=np.eye(4));done=threading.Event();lock=threading.Lock()
    shared=dict(vision={'error':'相机连接中'},jpeg=None,depth_jpeg=None,raw=None,meta=None,history=deque(maxlen=180),selected=None)
    # Reuse python-can from the already installed SDK environment, keeping
    # the vision environment's numpy/OpenCV first in the search order.
    sys.path.append(str(a.sdk_site))
    import can
    bus,store=open_feedback_capture(can.Bus,interface='socketcan',channel='can0',receive_own_messages=False,
        can_filters=[dict(can_id=i,can_mask=0x7ff,extended=False) for i in SOURCE_IDS+(GRIPPER_ID,)])
    # This is a passive display. Discard only the initial socket backlog
    # accumulated during python-can construction, before any live ingestion.
    # The actual robot executor retains its own unmodified feedback checks.
    for _ in range(5000):
        if bus.recv(timeout=0)is None:break
    else:raise RuntimeError('passive monitor startup CAN queue did not drain')
    def receive():
        try:
            while not done.is_set():
                msg=bus.recv(timeout=.05)
                if msg is not None:
                    store.ingest(msg.arbitration_id,msg.data,kernel_wall=msg.timestamp,
                        now_mono=time.monotonic(),now_wall=time.time(),extended=msg.is_extended_id,
                        remote=msg.is_remote_frame,error=msg.is_error_frame,fd=msg.is_fd,received=msg.is_rx)
        except Exception as e:store.fail('monitor receive: '+str(e))
    threading.Thread(target=receive,daemon=True).start()
    poses=deque(maxlen=250)
    def telemetry():
        while not done.wait(.01):
            try:poses.append(store.snapshot())
            except ValueError:pass
    threading.Thread(target=telemetry,daemon=True).start()
    def vision():
        runtime=None
        while not done.is_set():
            at=time.monotonic()
            try:
                with urllib.request.urlopen('http://127.0.0.1:8766/api/snapshot.npz',timeout=2) as f:payload=f.read(10_000_001)
                if len(payload)>10_000_000:raise ValueError('unexpected frame size')
                with np.load(io.BytesIO(payload),allow_pickle=False) as z:
                    color=z['color_bgr'].copy();raw=z['depth_u16'].copy();m=json.loads(str(z['metadata_json']))
                if m['serial']!=profile['camera_serial']:raise ValueError('相机序列号不符')
                k=m['intrinsics']
                intrinsics_match=all(abs(k[x]-profile['color_intrinsics'][x])<=.01 for x in ('width','height','fx','fy','cx','cy'))
                if a.raw_preview or not intrinsics_match:
                    if time.time()-m.get('frame_received_wall_s',m['frame_stamp_s'])>.5:raise ValueError('相机画面已过期')
                    # A real current image is still useful. Do not invent a
                    # calibration transfer or display corrected distances.
                    depth=raw.astype(np.float32)*m['depth_scale_m']
                    heat=cv2.applyColorMap(np.clip((depth-.15)/.85*255,0,255).astype(np.uint8),cv2.COLORMAP_TURBO);heat[raw==0]=0
                    _,rgb=cv2.imencode('.jpg',color);_,dj=cv2.imencode('.jpg',heat)
                    with lock:shared.update(vision=dict(error=None,frame_stamp_s=m['frame_stamp_s'],preview_received_wall_s=m.get('frame_received_wall_s'),target=None,support_plane=None,
                        calibration_warning=None if intrinsics_match else '当前相机内参与PiPER标定不匹配，仅显示原始深度',
                        corrected_geometry_available=bool(intrinsics_match and abs(m['depth_scale_m']-profile['factory_depth_scale_m'])<=1e-10),
                        sensor_validation_status=sensor_validation['status']),jpeg=rgb.tobytes(),depth_jpeg=dj.tobytes(),raw=raw,meta=m)
                    done.wait(.5);continue
                if time.time()-m['frame_stamp_s']>.5:raise ValueError('相机画面已过期')
                if runtime is None:
                    from perception_runtime.runtime import PerceptionRuntime
                    runtime=PerceptionRuntime(ROOT.parents[1]/'vision/configs/runtime.yaml',profile='arm')
                depth=raw.astype(np.float32)*m['depth_scale_m'];detections=runtime.process(color,depth,CameraIntrinsics(**{x:k[x] for x in ('fx','fy','cx','cy','width','height')}))
                cubes=[d for d in detections if d.class_name=='yellow_cube' and d.confidence>=.6]
                cubes.sort(key=lambda d:d.confidence,reverse=True)
                result=dict(error=None,frame_stamp_s=m['frame_stamp_s'],target=None,support_plane=None,
                    sensor_validation_status=sensor_validation['status'],
                    calibration_range_mm=[x*1000 for x in profile['valid_raw_depth_m']],inference_s=time.monotonic()-at)
                nearest=None;sync=None
                if poses:
                    target_mono=store.started+m['frame_stamp_s']-store.wall_anchor
                    nearest=min(list(poses),key=lambda s:max(abs(t-target_mono) for t in s.source_times[1:4]))
                    sync=max(abs(t-target_mono) for t in nearest.source_times[1:4])
                result['joint_camera_delta_ms']=sync*1000 if sync is not None else None
                if cubes:
                    d=cubes[0];x0,y0,x1,y1=map(int,d.bbox_xyxy);u,v=map(int,d.center_pixel)
                    # Probe is optical-Z at the indicated patch, not fingertip clearance.
                    pr=probe_depth(raw,u,v,m['depth_scale_m'],profile)
                    target=dict(bbox=[x0,y0,x1,y1],center=[u,v],confidence=float(d.confidence),depth=pr,base_center_mm=None,tip_to_top_mm=None)
                    if nearest and sync<=.03 and pr['calibrated'] and max(abs(x) for x in nearest.velocities)<math.radians(1):
                        C=flange.fk(nearest.joints)@H;z=pr['corrected_mm']*.001
                        pc=np.array([(u-k['cx'])*z/k['fx'],(v-k['cy'])*z/k['fy'],z,1]);pb=(C@pc)[:3]
                        geo=model_clearances(model,nearest.joints,None)
                        if geo['tool_tilt_deg']<=profile['maximum_tool_tilt_deg']:
                            metadata=dict(camera=dict(serial_number=m['serial']),intrinsics=k,depth_scale_m=m['depth_scale_m'])
                            corrected=apply_near_depth(raw,metadata,dict(joints_rad=nearest.joints),profile)
                            vv,uu=np.indices(raw.shape)
                            support=(uu>=x0-80)&(uu<=x1+80)&(vv>=y0-80)&(vv<=y1+80)
                            support&=~((uu>=x0-20)&(uu<=x1+20)&(vv>=y0-20)&(vv<=y1+20))
                            exclude=np.zeros(raw.shape,bool)
                            for detection in detections:exclude|=detection.mask.astype(bool)
                            plane=table_plane(corrected,k,C,exclude,support_mask=support,legacy_desktop_roi=False)
                            result['support_plane']=dict(plane=plane,joints=list(nearest.joints))
                            n=np.array(plane['normal']);gap=(model.fk(nearest.joints)[:3,3]-pb)@n
                            target['base_center_mm']=(pb*1000).tolist();target['tip_to_top_mm']=float(gap*1000)
                    result['target']=target
                    cv2.rectangle(color,(x0,y0),(x1,y1),(0,215,255),2);cv2.drawMarker(color,(u,v),(0,215,255),cv2.MARKER_CROSS,20,2)
                # Heat map is raw optical depth, same aligned RGB pixel grid.
                heat=cv2.applyColorMap(np.clip((depth-.15)/.25*255,0,255).astype(np.uint8),cv2.COLORMAP_TURBO);heat[raw==0]=0
                if cubes:cv2.rectangle(heat,(x0,y0),(x1,y1),(255,255,255),2);cv2.drawMarker(heat,(u,v),(255,255,255),cv2.MARKER_CROSS,20,2)
                _,rgb=cv2.imencode('.jpg',color,[cv2.IMWRITE_JPEG_QUALITY,82]);_,dj=cv2.imencode('.jpg',heat,[cv2.IMWRITE_JPEG_QUALITY,80])
                with lock:
                    shared.update(vision=result,jpeg=rgb.tobytes(),depth_jpeg=dj.tobytes(),raw=raw,meta=m)
                    shared['history'].append(dict(t=time.time(),raw_mm=result['target']['depth']['raw_mm'] if result['target'] else None,corrected_mm=result['target']['depth']['corrected_mm'] if result['target'] else None,tip_mm=result['target']['tip_to_top_mm'] if result['target'] else None))
            except Exception as e:
                with lock:shared['vision']=dict(error=str(e),frame_stamp_s=0)
            done.wait(max(.02,.5-(time.monotonic()-at)))
    threading.Thread(target=vision,daemon=True).start()
    def task():
        # Only watch the explicitly selected task directory, not unrelated experiments.
        root=a.task_root
        if root is None:
            pointer=ROOT/'output/desktop_latest.json'
            if pointer.exists():
                latest=optional_status_json(pointer)
                root=Path(latest['directory']).resolve() if isinstance(latest,dict) and latest.get('directory') else None
                if root is not None:root.relative_to(ROOT/'output')
            else:
                choices=list((ROOT/'output').glob('d1_cube_no_contact_*'))
                root=max(choices,key=lambda p:p.stat().st_mtime) if choices else None
        if root is None:return dict(root='暂无抓取任务',last_event=None,blocked=False,reason=None,stage=0)
        logs=list(root.rglob('*execute.jsonl'));latest=max(logs,key=lambda p:p.stat().st_mtime) if logs else None
        event=None
        if latest:
            with latest.open('rb') as f:
                f.seek(max(0,latest.stat().st_size-32768));lines=f.read().decode(errors='replace').splitlines()
            for l in reversed(lines):
                try:
                    row=json.loads(l)
                    if row.get('phase'):event=dict(phase=row['phase'],at=latest.stat().st_mtime);break
                except ValueError:pass
        fail=root/'failure.json'
        fine=root/'finetune/failure.json'
        fine_state=optional_status_json(fine)
        failure_state=optional_status_json(fail)
        blocked=(fine_state or failure_state or {}).get('reason')
        progress=root/'monitor_progress.json'
        if progress.exists() and (root.name.startswith('desktop_run_') or latest is None or progress.stat().st_mtime>=latest.stat().st_mtime):
            summary=optional_status_json(progress)
            if not isinstance(summary,dict):summary={}
            return dict(root=root.name,last_event=event,blocked=bool(summary.get('blocked')),
                stage=int(summary['stage']),reason=summary['message'],updated_wall_s=progress.stat().st_mtime)
        stage=2 if (root/'finetune').exists() else (1 if (root/'coarse').exists() else 0)
        return dict(root=root.name,last_event=event,blocked=bool(blocked),stage=stage,
            reason=('近距离视觉数据未通过检查，已暂停；尚未下降或闭爪' if stage==2 else '当前阶段检查未通过，任务暂停') if blocked else None)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_GET(self):
            from urllib.parse import urlparse,parse_qs
            url=urlparse(self.path)
            try:
                if url.path=='/':body=(ROOT/'web/grasp_monitor.html').read_bytes();ctype='text/html; charset=utf-8'
                elif url.path in ('/rgb.jpg','/depth.jpg'):
                    with lock:body=shared['jpeg' if url.path=='/rgb.jpg' else 'depth_jpeg']
                    if not body:self.send_error(503);return
                    ctype='image/jpeg'
                elif url.path=='/api/probe':
                    q=parse_qs(url.query);u=int(q['u'][0]);v=int(q['v'][0])
                    with lock:
                        if shared['raw'] is None:raise ValueError('frame unavailable')
                        if time.time()-shared['meta']['frame_stamp_s']>2:raise ValueError('frame expired')
                        data=probe_depth(shared['raw'],u,v,shared['meta']['depth_scale_m'],profile);data['pixel']=[u,v];data['frame_stamp_s']=shared['meta']['frame_stamp_s']
                        if shared['vision'].get('corrected_geometry_available')is False or time.time()-shared['meta']['frame_stamp_s']>.5:
                            data.update(calibrated=False,corrected_mm=None,reason=shared['vision'].get('calibration_warning')or '源帧过期，不输出校正距离')
                    body=json.dumps(data,allow_nan=False).encode();ctype='application/json'
                elif url.path=='/api/state':
                    with lock:data=dict(vision=dict(shared['vision']),history=list(shared['history']))
                    _,health=store.view();data['can']=dict(connected=not(health['missing'] or health['stale'] or health['fault']),fault=health['fault'],stale=health['stale'])
                    try:
                        s=store.snapshot();reference=data['vision'].get('support_plane');plane=None
                        if (reference and time.time()-data['vision']['frame_stamp_s']<=1
                                and max(abs(a-b) for a,b in zip(s.joints,reference['joints']))<=math.radians(.15)):
                            plane=reference['plane']
                        try:geo=model_clearances(model,s.joints,plane)
                        except ValueError as exc:geo=dict(tip_to_table_mm=None,tcp_base_mm=None,tool_tilt_deg=None,geometry_error=str(exc))
                        grip=store.view()[0].get(GRIPPER_ID)
                        data['robot']=dict(q_deg=np.degrees(s.joints).tolist(),motors_deg=np.degrees(s.motors).tolist(),vel_deg_s=np.degrees(s.velocities).tolist(),enabled=list(s.enabled),ctrl=s.ctrl_mode,status=s.arm_status,mode=s.motion_mode,**geo,gripper_width_mm=grip.values[1]*1000 if grip else None)
                    except ValueError:data['robot']=None
                    data.update(server_wall_s=time.time(),task=task(),actuator_control=False)
                    body=json.dumps(data,ensure_ascii=False,allow_nan=False).encode();ctype='application/json; charset=utf-8'
                else:self.send_error(404);return
                self.send_response(200);self.send_header('Content-Type',ctype);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
            except (ValueError,KeyError) as e:self.send_error(400,str(e))
            except (BrokenPipeError,ConnectionResetError):pass
        def do_POST(self):self.send_error(405,'read-only monitor')
    server=ThreadingHTTPServer(('127.0.0.1',a.port),Handler)
    print(f'READONLY GRASP MONITOR http://127.0.0.1:{a.port} | CAN transmit disabled',flush=True)
    try:server.serve_forever()
    finally:done.set();server.server_close();bus.shutdown()

if __name__=='__main__':main()
