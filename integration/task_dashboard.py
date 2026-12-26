#!/usr/bin/env python3
"""Read-only task page and lossless local fan-out of the single-client RGB-D.

No Sport publisher, actions, camera initialization or physical control here.
"""
import argparse
import json
import math
import socketserver
import signal
import shlex
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from network_rgbd_source import TcpRgbdSource
from dashboard_state import human_view
from piper_return_guard import (
    evaluate_piper_carry_state,
    fetch_piper_monitor_state,
    summarize_go2_thermal,
)

ASSETS = Path(__file__).with_name('dashboard')

# Read-only helper lease: docker exec children do not reliably die with SSH.
# Exit even if JPEG output blocks, so an abandoned viewer cannot consume CPU.
WRIST_READER_LEASE = r'''
import os,sys,time,threading
lease_at=time.monotonic()
lease_closed=threading.Event()
def heartbeat_input():
 global lease_at
 try:
  while sys.stdin.buffer.readline():lease_at=time.monotonic()
 finally:lease_closed.set()
def lease_guard():
 while not lease_closed.wait(0.2):
  if time.monotonic()-lease_at>6:break
 os._exit(0)
threading.Thread(target=heartbeat_input,daemon=True).start()
threading.Thread(target=lease_guard,daemon=True).start()
'''

# Run inside the already-active D1 container, not a second camera driver.
WRIST_READER = WRIST_READER_LEASE + r'''
import fcntl
reader_lock=open('/tmp/go2_dashboard_wrist_reader.lock','a')
try:fcntl.flock(reader_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
except BlockingIOError:sys.exit(0)
import sys,time,struct
import cv2,numpy as np,rclpy
cv2.setNumThreads(1)
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n=rclpy.create_node('task_page_wrist_reader'); last=0.0; debug_at=0.0
def image(msg):
 global last
 if time.monotonic()-debug_at<0.5:return
 encode(msg)
def debug(msg):
 global debug_at
 age=(n.get_clock().now().nanoseconds-msg.header.stamp.sec*1000000000-msg.header.stamp.nanosec)/1e9
 if not -0.5<=age<=1:return
 debug_at=time.monotonic();encode(msg,True)
def encode(msg,force=False):
 global last
 if not force and time.monotonic()-last<0.125:return
 if msg.encoding not in ('rgb8','bgr8'):return
 a=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
 if msg.encoding=='rgb8':a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
 if a.shape[1]>640:a=cv2.resize(a,(640,round(a.shape[0]*640/a.shape[1])))
 ok,jpg=cv2.imencode('.jpg',a,[cv2.IMWRITE_JPEG_QUALITY,75])
 if ok:
  data=jpg.tobytes();sys.stdout.buffer.write(struct.pack('!I',len(data))+data);sys.stdout.buffer.flush();last=time.monotonic()
n.create_subscription(Image,'/wrist_camera/color/image_raw',image,qos_profile_sensor_data)
n.create_subscription(Image,'/arm/perception/debug/overlay',debug,qos_profile_sensor_data)
deadline=time.monotonic()+3600
try:
 while rclpy.ok() and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=0.2)
except (BrokenPipeError,KeyboardInterrupt):pass
finally:n.destroy_node();rclpy.shutdown()
'''


def _light_placeholder(name: str) -> bytes:
    """Render a clean daylight-themed placeholder frame when a stream is offline."""
    canvas = np.full((360, 640, 3), (250, 247, 244), np.uint8)
    cv2.rectangle(canvas, (16, 16), (624, 344), (235, 226, 216), 1)
    cv2.putText(
        canvas,
        f"{name.upper()} STREAM OFFLINE / WAITING",
        (135, 182),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.68,
        (158, 128, 102),
        2,
        cv2.LINE_AA,
    )
    return cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 82])[1].tobytes()


class Feeds:
    def __init__(self):
        self.condition = threading.Condition()
        self.packet = None
        self.packet_at = 0.0
        self.sequence = 0
        self.images = {}
        self.stamps = {}
        self.errors = {}
        self.arm = {}
        self.piper_arm = {}
        self.go2_thermal = {'available': False, 'level': 'unknown', 'summary': '等待 Go2 电机温度遥测…', 'legs': []}
        self.route = []
        self.pose = None
        self.trail = deque(maxlen=180)
        self.closed = threading.Event()
        self.wrist_process = None
        self.arrivals = {name: deque(maxlen=90) for name in ('front', 'wrist', 'map')}
        self.perception = {}
        self.perception_at = 0.0
        self.control_perception_at = 0.0
        self.timeline = []
        self.mission_key = None
        self.stage = None
        self.stage_at = 0.0
        self.task_phase = {}

    def image(self, name, canvas):
        ok, encoded = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, 82])
        if ok:
            with self.condition:
                self.images[name] = encoded.tobytes()
                self.stamps[name] = time.monotonic()
                self.arrivals[name].append(self.stamps[name])
                self.condition.notify_all()

    def front_loop(self, host, port):
        from basket_rgbd_detector import YellowBasketDetector
        detector = YellowBasketDetector()
        while not self.closed.is_set():
            source = TcpRgbdSource(host=host, port=port, timeout_s=3,
                                   allow_relay=False, retain_packet=True)
            try:
                source.start()
                print(f'RGBD_UPSTREAM_CONNECTED endpoint={host}:{port}', flush=True)
                report_at = time.monotonic()
                frame_count = 0
                while not self.closed.is_set():
                    read_start = time.monotonic()
                    frame = source.read()
                    read_duration = time.monotonic() - read_start
                    frame_count += 1
                    with self.condition:
                        self.packet = source.last_packet
                        self.packet_at = time.monotonic()
                        self.sequence += 1
                        self.errors.pop('front', None)
                        self.condition.notify_all()
                    self.image('front', frame.color_bgr)
                    if time.monotonic()-self.control_perception_at > 2:
                        observation = detector.detect(frame.color_bgr, frame.aligned_depth_m, frame.intrinsics)
                        record = {'kind': 'basket', 'source': 'observe_only',
                            'width': frame.color_bgr.shape[1], 'height': frame.color_bgr.shape[0],
                            'state': 'hold', 'detections': ([{
                                'class_name': 'yellow_basket', 'bbox_xyxy': list(observation.bbox_xyxy),
                                'confidence': float(observation.confidence),
                                'distance_m': float(observation.near_depth_m),
                                'bearing_deg': float(observation.bearing_deg),
                                'accepted': not observation.narrow_side_fragment,
                            }] if observation else [])}
                        with self.condition:
                            self.perception, self.perception_at = record, time.monotonic()
                    if time.monotonic() - report_at >= 5:
                        print(f'RGBD_UPSTREAM frames={frame_count} frame_id={frame.frame_id} '
                              f'read_s={read_duration:.3f} '
                              f'postprocess_s={time.monotonic()-read_start-read_duration:.3f}', flush=True)
                        report_at = time.monotonic()
            except Exception as error:
                print(f'RGBD_UPSTREAM_ERROR endpoint={host}:{port} '
                      f'type={type(error).__name__} detail={error}', flush=True)
                with self.condition:
                    self.packet = None  # Never give stale frames to control.
                    self.errors['front'] = str(error)
                    self.condition.notify_all()
            finally:
                source.stop()
            self.closed.wait(.2)

    def wrist_loop(self, board):
        import struct
        while not self.closed.is_set():
            command = shlex.join([
                'docker', 'exec', '-i', 'unitree-d1-manipulation-arm64',
                '/usr/local/bin/d1-docker-entrypoint', 'env',
                'OPENBLAS_NUM_THREADS=1', 'OMP_NUM_THREADS=1',
                'python', '-u', '-c', WRIST_READER,
                '--go2-dashboard-wrist-reader'])
            process = subprocess.Popen([
                'ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', board,
                command],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            self.wrist_process = process
            def keepalive():
                try:
                    while not self.closed.is_set() and process.poll() is None:
                        process.stdin.write(b'heartbeat\n')
                        process.stdin.flush()
                        if self.closed.wait(1):
                            break
                except (OSError, ValueError):
                    pass
                finally:
                    try:
                        process.stdin.close()
                    except (OSError, ValueError):
                        pass
            heartbeat = threading.Thread(target=keepalive, daemon=True)
            heartbeat.start()
            try:
                def exact(count):
                    data = bytearray()
                    while len(data) < count:
                        part = process.stdout.read(count-len(data))
                        if not part:
                            raise EOFError('D1 wrist reader stopped; check active stack/topic')
                        data.extend(part)
                    return bytes(data)
                while not self.closed.is_set():
                    size = struct.unpack('!I', exact(4))[0]
                    if not 100 <= size <= 4_000_000:
                        raise ValueError('invalid wrist JPEG framing')
                    jpg = exact(size)
                    with self.condition:
                        self.images['wrist'] = jpg
                        self.stamps['wrist'] = time.monotonic()
                        self.arrivals['wrist'].append(self.stamps['wrist'])
                        self.errors.pop('wrist', None)
                        self.condition.notify_all()
            except Exception as error:
                with self.condition:
                    self.errors['wrist'] = str(error)
            finally:
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                heartbeat.join(timeout=2)
            self.closed.wait(5)

    def wrist_mjpeg_loop(self, url):
        """Read-only consumer of PiPER-L's local forwarded MJPEG wrist preview."""
        import urllib.request
        while not self.closed.is_set():
            try:
                with urllib.request.urlopen(url, timeout=3) as response:
                    read_chunk = getattr(response, 'read1', response.read)
                    buf = bytearray()
                    while not self.closed.is_set():
                        chunk = read_chunk(16384)
                        if not chunk:
                            raise EOFError('PiPER-L wrist MJPEG stream closed')
                        buf.extend(chunk)
                        if len(buf) > 4_000_000:
                            buf.clear()
                            continue
                        while True:
                            start = buf.find(b'\xff\xd8')
                            if start < 0:
                                del buf[:-1]
                                break
                            end = buf.find(b'\xff\xd9', start + 2)
                            if end < 0:
                                if start > 0:
                                    del buf[:start]
                                break
                            jpg = bytes(buf[start:end + 2])
                            del buf[:end + 2]
                            with self.condition:
                                self.images['wrist'] = jpg
                                self.stamps['wrist'] = time.monotonic()
                                self.arrivals['wrist'].append(self.stamps['wrist'])
                                self.errors.pop('wrist', None)
                                self.condition.notify_all()
            except Exception as error:
                with self.condition:
                    self.errors['wrist'] = str(error)
            self.closed.wait(1.0)

    def piper_monitor_loop(self, monitor_url: str):
        """Read-only poller for PiPER-L live CAN joints/gripper state (0 CAN TX)."""
        if not monitor_url:
            return
        while not self.closed.is_set():
            data = fetch_piper_monitor_state(monitor_url, timeout_s=0.8)
            if data is not None:
                ok, detail, info = evaluate_piper_carry_state(data, require_payload=False)
                task_info = data.get('task') or {}
                record = {
                    'connected': bool(info.get('can_connected')),
                    'ok': ok,
                    'detail': detail,
                    'task_reason': task_info.get('reason'),
                    **info,
                }
                with self.condition:
                    self.piper_arm = record
                    self.stamps['piper_arm'] = time.monotonic()
            else:
                with self.condition:
                    if 'piper_arm' in self.stamps and time.monotonic() - self.stamps['piper_arm'] > 3.0:
                        self.piper_arm = {'connected': False}
            self.closed.wait(0.6)

    @staticmethod
    def _read_open_trash_state():
        """读取最新开放世界多目标任务的账本与空间记忆（纯只读）。"""
        logs_root = Path(__file__).parent / 'logs'
        if not logs_root.is_dir():
            return None
        ledgers = list(logs_root.glob('open_trash_*/mission_ledger.json'))
        if not ledgers:
            return None
        try:
            newest = max(ledgers, key=lambda p: p.stat().st_mtime)
            run_dir = newest.parent
            ledger = json.loads(newest.read_text(encoding='utf-8'))
            mem_path = run_dir / 'trash_memory.json'
            entries = []
            if mem_path.is_file():
                try:
                    entries = list((json.loads(mem_path.read_text(encoding='utf-8')) or {}).get('entries') or [])
                except Exception:
                    entries = []
            status_val = str(ledger.get('status') or '').strip().lower()
            if not status_val:
                stop_r = ledger.get('stop_reason')
                if stop_r == 'TARGET_COUNT_REACHED':
                    status_val = 'completed'
                elif stop_r:
                    status_val = 'stopped'
                else:
                    status_val = 'running'
            pid = ledger.get('pid')
            if status_val == 'running' and isinstance(pid, int) and pid > 1:
                try:
                    os.kill(pid, 0)
                except OSError:
                    status_val = 'stopped'
                    if not ledger.get('stop_reason'):
                        ledger['stop_reason'] = 'PROCESS_EXITED'
            return {
                'run_id': ledger.get('run_id') or run_dir.name,
                'status': status_val,
                'pid': pid,
                'mode': ledger.get('mode', 'quota'),
                'target_count': int(ledger.get('target_count', 0) or 0),
                'collected_count': int(ledger.get('collected_count', 0) or 0),
                'remaining_quota': ledger.get('remaining_quota'),
                'total_attempts': int(ledger.get('total_attempts', 0) or 0),
                'started_at': ledger.get('started_at'),
                'cycle_started_at': ledger.get('cycle_started_at'),
                'finished_at': ledger.get('finished_at'),
                'phase': ledger.get('phase'),
                'phase_label': ledger.get('phase_label'),
                'phase_note': ledger.get('phase_note'),
                'phase_started_at': ledger.get('phase_started_at'),
                'current_target': ledger.get('current_target'),
                'stop_reason': ledger.get('stop_reason'),
                'collected_items': list(ledger.get('collected_items') or []),
                'memory_entries': entries,
                'updated_at': newest.stat().st_mtime,
            }
        except (OSError, ValueError):
            return None

    @staticmethod
    def _read_rl_bridge_state():
        """只读读取本机 RL 运控桥接状态文件 (/tmp/go2_rl_bridge_state.json)。"""
        p = Path('/tmp/go2_rl_bridge_state.json')
        if not p.is_file():
            return {'available': False, 'fresh': False}
        try:
            data = json.loads(p.read_text(encoding='utf-8'))
            age_s = max(0.0, time.time() - float(data.get('wall_ts', 0.0)))
            fresh = bool(data.get('tel_fresh')) and age_s <= 2.0
            return {
                'available': True,
                'fresh': fresh,
                'age_s': round(age_s, 2),
                'fsm': data.get('fsm'),
                'fsm_name': data.get('fsm_name', 'UNKNOWN'),
                'soc': data.get('soc'),
                'power_v': data.get('power_v'),
                'max_temp': data.get('max_temp'),
                'tilt_deg': data.get('tilt_deg'),
                'odom_vx': data.get('odom_vx'),
                'odom_vy': data.get('odom_vy'),
                'prone_verified': bool(data.get('prone_verified', False)),
            }
        except Exception:
            return {'available': False, 'fresh': False}

    def status(self):
        mission = None
        paths = list((Path(__file__).parent/'output'/'three_object_mission').glob('*/mission_state.json'))
        if paths:
            try:
                newest = max(paths, key=lambda p: p.stat().st_mtime)
                mission = json.loads(newest.read_text())
                mission['record_path'] = str(newest)
                mission['_mtime'] = newest.stat().st_mtime
            except (OSError, ValueError):
                pass
        open_trash = self._read_open_trash_state()
        rl_bridge = self._read_rl_bridge_state()
        with self.condition:
            thermal_age = (
                time.monotonic() - self.stamps['thermal']
                if 'thermal' in self.stamps
                else None
            )
            thermal_out = dict(self.go2_thermal)
            thermal_out['age_s'] = thermal_age
            thermal_out['fresh'] = bool(thermal_out.get('available') and thermal_age is not None and thermal_age < 3.5)
            result = {**{name+'_age_s': (time.monotonic()-self.stamps[name]
                    if name in self.stamps else None) for name in ('front', 'wrist', 'map')},
                    'errors': dict(self.errors), 'arm': self.arm,
                    'piper_arm': dict(self.piper_arm),
                    'go2_thermal': thermal_out,
                    'rl_bridge': rl_bridge,
                    'open_trash': open_trash,
                    'map_pose': self.pose,
                    'arm_age_s': (time.monotonic()-self.stamps['arm'] if 'arm' in self.stamps else None),
                    'mission': mission, 'task_phase': dict(self.task_phase),
                    'read_only': True, 'service': 'go2_task_dashboard'}
            for name, arrivals in self.arrivals.items():
                recent = [t for t in arrivals if time.monotonic()-t < 3]
                result[name+'_fps'] = ((len(recent)-1)/(recent[-1]-recent[0])
                                      if len(recent)>1 and recent[-1]>recent[0] else 0.0)
                if name == 'front':
                    result['front_sequence'] = self.sequence
                    result['front_recent_frames'] = len(recent)
                    result['front_recent_span_s'] = recent[-1]-recent[0] if len(recent)>1 else 0.0
                    result['front_max_gap_s'] = max((b-a for a,b in zip(recent, recent[1:])), default=0.0)
            result['perception'] = {**self.perception,
                'fresh': (bool(self.perception) and time.monotonic()-self.perception_at < 1.5
                          and time.monotonic()-self.stamps.get('front', 0) < 2
                          and not self.errors.get('front'))}
            now = time.time()
            view = human_view(result, now)
            use_ot = bool(open_trash and (not mission or float(open_trash.get('updated_at') or 0) >= float((mission or {}).get('_mtime') or 0)))
            key = (open_trash.get('run_id') if use_ot else (mission or {}).get('started_at'))
            if key != self.mission_key:
                self.timeline, self.stage = [], None
                self.mission_key = key
            if view['stage'] != self.stage:
                if self.stage is not None:
                    self.timeline.append({'label': self.stage, 'duration_s': max(0, now-self.stage_at), 'active': False})
                    self.timeline = self.timeline[-40:]
                self.stage, self.stage_at = view['stage'], now
            if not view.get('stage_elapsed_s'):
                view['stage_elapsed_s'] = max(0, now-self.stage_at) if view['timer_running'] else 0
            result['view'] = view
            result['timeline'] = self.timeline + ([{'label': self.stage,
                'duration_s': view['stage_elapsed_s'], 'active': True}] if view['timer_running'] else [])
            return result

    def set_perception(self, record):
        if not isinstance(record, dict) or record.get('kind') not in ('trash', 'basket'):
            raise ValueError('invalid perception metadata')
        if not (1 <= int(record.get('width', 0)) <= 4096 and
                1 <= int(record.get('height', 0)) <= 2160):
            raise ValueError('invalid perception dimensions')
        if not isinstance(record.get('detections', []), list) or len(record.get('detections', [])) > 100:
            raise ValueError('too many annotations')
        for detection in record.get('detections', []):
            if not isinstance(detection, dict):
                raise ValueError('invalid detection record')
            box = detection.get('bbox_xyxy')
            if (not isinstance(box, list) or len(box)!=4 or
                    not all(isinstance(v, (int, float)) and math.isfinite(v) for v in box)):
                raise ValueError('invalid annotation box')
        with self.condition:
            self.perception = record
            self.perception_at = time.monotonic()
            self.control_perception_at = self.perception_at


def render_map(message, route, pose, scan_points=()):
    w, h = message.info.width, message.info.height
    if w <= 0 or h <= 0 or w*h > 16_000_000:
        raise ValueError('invalid map dimensions')
    cells = np.asarray(message.data, dtype=np.int16).reshape(h, w)
    # Clean daylight map palette: unknown space soft ice-gray, free space crisp white, walls slate.
    gray = np.where(cells < 0, 226, 255-np.clip(cells, 0, 100)*2.15).astype(np.uint8)
    canvas = cv2.cvtColor(np.flipud(gray), cv2.COLOR_GRAY2BGR)
    unknown_mask = np.flipud(cells) < 0
    canvas[unknown_mask] = (238, 232, 225)
    origin = message.info.origin
    q = origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    def pixel(x, y):
        dx, dy = x-origin.position.x, y-origin.position.y
        return (int((math.cos(yaw)*dx+math.sin(yaw)*dy)/message.info.resolution),
                h-1-int((-math.sin(yaw)*dx+math.cos(yaw)*dy)/message.info.resolution))
    if len(route) > 1:
        cv2.polylines(canvas, [np.array([pixel(x, y) for x, y in route], np.int32)],
                      False, (20, 170, 20), 2)
    for x, y in scan_points:
        px, py = pixel(x, y)
        if 0 <= px < w and 0 <= py < h:
            canvas[py, px] = (220, 120, 20)
    if pose:
        x, y, angle = pose
        cv2.circle(canvas, pixel(x, y), 5, (30, 40, 240), -1)
        cv2.arrowedLine(canvas, pixel(x, y), pixel(x+.30*math.cos(angle), y+.30*math.sin(angle)),
                        (30, 40, 240), 2)
    known_y, known_x = np.where(np.flipud(cells) >= 0)
    if known_x.size:
        points = [pixel(x, y) for x, y in route]
        if pose:
            points.append(pixel(pose[0], pose[1]))
        points.extend(pixel(x, y) for x, y in scan_points)
        points = [(x, y) for x, y in points if 0 <= x < w and 0 <= y < h]
        xs = [int(known_x.min()), int(known_x.max())] + [p[0] for p in points]
        ys = [int(known_y.min()), int(known_y.max())] + [p[1] for p in points]
        margin = max(8, int(.35 / message.info.resolution))
        canvas = canvas[max(0, min(ys)-margin):min(h, max(ys)+margin+1),
                        max(0, min(xs)-margin):min(w, max(xs)+margin+1)]
    return canvas


def render_tactical_map(
    message,
    route,
    pose,
    scan_points=(),
    *,
    trail=(),
    patrol_polygon=(),
    basket_center_xy=(1.849, -0.216),
    basket_ignore_radius_m=0.48,
    trash_entries=(),
    scale: int = 4,
):
    """2D 游戏风清爽战术小地图渲染器（抗锯齿放大、柔化墙体、网格标尺、巡检区、黄篮光环、视野锥与目标气泡）。"""
    w, h = message.info.width, message.info.height
    if w <= 0 or h <= 0 or w * h > 16_000_000:
        raise ValueError('invalid map dimensions')
    res = float(message.info.resolution)
    cells = np.flipud(np.asarray(message.data, dtype=np.int16).reshape(h, w))

    origin = message.info.origin
    q = origin.orientation
    map_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    c_my, s_my = math.cos(map_yaw), math.sin(map_yaw)

    def world_to_cell(wx, wy):
        dx, dy = float(wx) - origin.position.x, float(wy) - origin.position.y
        return ((c_my * dx + s_my * dy) / res, (h - 1) - (-s_my * dx + c_my * dy) / res)

    # 先裁剪至有效房间边界 + 余量，让地图始终充满画幅且清晰可读
    known_y, known_x = np.where(cells >= 0)
    x0, x1, y0, y1 = 0, w, 0, h
    if known_x.size:
        pts_c = [world_to_cell(x, y) for x, y in list(route) + list(trail) + list(patrol_polygon)]
        if pose:
            pts_c.append(world_to_cell(pose[0], pose[1]))
        if basket_center_xy:
            pts_c.append(world_to_cell(basket_center_xy[0], basket_center_xy[1]))
        pts_c = [(int(px), int(py)) for px, py in pts_c if 0 <= px < w and 0 <= py < h]
        xs = [int(known_x.min()), int(known_x.max())] + [p[0] for p in pts_c]
        ys = [int(known_y.min()), int(known_y.max())] + [p[1] for p in pts_c]
        pad = max(8, int(0.45 / max(res, 1e-4)))
        x0, x1 = max(0, min(xs) - pad), min(w, max(xs) + pad + 1)
        y0, y1 = max(0, min(ys) - pad), min(h, max(ys) + pad + 1)

    sub = cells[y0:y1, x0:x1]
    sh, sw = sub.shape
    sc = max(2, int(scale))
    cw, ch = sw * sc, sh * sc

    # 游戏风浅色战术配色（BGR）：未探索柔和冰蓝灰、可行走干净浅白青、墙体立体深石板蓝
    unknown_mask = cv2.resize((sub < 0).astype(np.uint8), (cw, ch), interpolation=cv2.INTER_NEAREST) > 0
    wall_raw = ((sub >= 55).astype(np.uint8)) * 255
    wall_up = cv2.resize(wall_raw, (cw, ch), interpolation=cv2.INTER_LINEAR)
    wall_smooth = cv2.GaussianBlur(wall_up, (3, 3), 0)
    wall_mask = wall_smooth >= 110
    wall_edge = cv2.dilate(wall_mask.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=1).astype(bool) & (~wall_mask)

    canvas = np.full((ch, cw, 3), (251, 249, 245), dtype=np.uint8)
    canvas[unknown_mask] = (239, 234, 228)

    # 1) 0.5m 战术网格标尺（仅绘制在自由空间内）
    grid_step_px = max(8, int(round(0.50 / max(res, 1e-4) * sc)))
    grid_layer = canvas.copy()
    for gx in range(0, cw, grid_step_px):
        cv2.line(grid_layer, (gx, 0), (gx, ch - 1), (235, 229, 221), 1, cv2.LINE_AA)
    for gy in range(0, ch, grid_step_px):
        cv2.line(grid_layer, (0, gy), (cw - 1, gy), (235, 229, 221), 1, cv2.LINE_AA)
    canvas = np.where(unknown_mask[:, :, None], canvas, grid_layer)

    # 2) 绘制圆润深石板墙体与柔和外阴影描边
    canvas[wall_edge] = (176, 166, 154)
    canvas[wall_mask] = (86, 68, 52)

    def px(wx, wy):
        cx_f, cy_f = world_to_cell(wx, wy)
        return (int(round((cx_f - x0) * sc)), int(round((cy_f - y0) * sc)))

    # 3) 巡检边界区（半透明淡青色填充 + 清晰实线边框）
    if len(patrol_polygon) >= 3:
        poly_pts = np.array([px(x, y) for x, y in patrol_polygon], dtype=np.int32)
        overlay = canvas.copy()
        cv2.fillPoly(overlay, [poly_pts], (244, 250, 232))
        canvas = cv2.addWeighted(overlay, 0.35, canvas, 0.65, 0)
        cv2.polylines(canvas, [poly_pts], True, (158, 188, 72), 2, cv2.LINE_AA)

    # 4) 黄篮投放区（琥珀金图标 + 禁区虚光圈）
    if basket_center_xy and len(basket_center_xy) >= 2:
        bx, by = px(basket_center_xy[0], basket_center_xy[1])
        r_px = max(8, int(round(float(basket_ignore_radius_m) / max(res, 1e-4) * sc)))
        ov = canvas.copy()
        cv2.circle(ov, (bx, by), r_px, (180, 232, 254), -1, cv2.LINE_AA)
        canvas = cv2.addWeighted(ov, 0.32, canvas, 0.68, 0)
        cv2.circle(canvas, (bx, by), r_px, (32, 165, 245), 2, cv2.LINE_AA)
        box_r = max(6, int(round(0.16 / max(res, 1e-4) * sc)))
        cv2.rectangle(canvas, (bx - box_r, by - box_r), (bx + box_r, by + box_r), (18, 178, 245), -1, cv2.LINE_AA)
        cv2.rectangle(canvas, (bx - box_r, by - box_r), (bx + box_r, by + box_r), (14, 118, 196), 2, cv2.LINE_AA)
        cv2.putText(canvas, 'BASKET', (bx - 24, by - box_r - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (16, 102, 180), 1, cv2.LINE_AA)

    # 5) 历史运动轨迹尾迹 + 当前全局规划路径
    if len(trail) > 1:
        t_pts = np.array([px(x, y) for x, y in trail], dtype=np.int32)
        cv2.polylines(canvas, [t_pts], False, (224, 196, 128), 2, cv2.LINE_AA)
    if len(route) > 1:
        r_pts = np.array([px(x, y) for x, y in route], dtype=np.int32)
        cv2.polylines(canvas, [r_pts], False, (129, 185, 16), 3, cv2.LINE_AA)

    # 6) 实时激光轮廓点（青蓝圆点）
    for sx, sy in scan_points:
        p = px(sx, sy)
        if 0 <= p[0] < cw and 0 <= p[1] < ch:
            cv2.circle(canvas, p, 2, (235, 165, 30), -1, cv2.LINE_AA)

    # 7) 开放世界垃圾目标气泡（按状态区分颜色）
    status_colors = {
        'COLLECTED': ((129, 185, 16), (92, 148, 10)),
        'IN_PROGRESS': ((246, 130, 59), (210, 92, 24)),
        'PICKED_IN_TRANSIT': ((246, 130, 59), (210, 92, 24)),
        'CONFIRMED': ((22, 115, 249), (12, 82, 200)),
        'HINT': ((160, 148, 138), (110, 98, 88)),
        'SKIP_TEMP': ((180, 175, 170), (120, 115, 110)),
    }
    for ent in (trash_entries or []):
        st_name = str(ent.get('status') or '')
        if st_name == 'GONE':
            continue
        mx, my = ent.get('map_x'), ent.get('map_y')
        if mx is None or my is None:
            continue
        tp = px(mx, my)
        fill_c, edge_c = status_colors.get(st_name, ((22, 115, 249), (12, 82, 200)))
        cv2.circle(canvas, tp, 7, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(canvas, tp, 5, fill_c, -1, cv2.LINE_AA)
        cv2.circle(canvas, tp, 7, edge_c, 1, cv2.LINE_AA)
        tid = str(ent.get('id') or '')
        if tid:
            cv2.putText(canvas, tid, (tp[0] + 9, tp[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, edge_c, 1, cv2.LINE_AA)

    # 8) Go2 机器人玩家风三角图标 + 半透明 68° 前视视野扇形锥
    if pose:
        rx, ry, ang = float(pose[0]), float(pose[1]), float(pose[2])
        rp = px(rx, ry)
        fov_len = 0.85
        fov_pts = [rp]
        for deg in (-34, -17, 0, 17, 34):
            a = ang + math.radians(deg)
            fov_pts.append(px(rx + fov_len * math.cos(a), ry + fov_len * math.sin(a)))
        ov = canvas.copy()
        cv2.fillPoly(ov, [np.array(fov_pts, dtype=np.int32)], (250, 215, 165))
        canvas = cv2.addWeighted(ov, 0.28, canvas, 0.72, 0)

        # 玩家方向三角（红白双圈高辨识度）
        tip = px(rx + 0.24 * math.cos(ang), ry + 0.24 * math.sin(ang))
        left = px(rx - 0.14 * math.cos(ang) + 0.13 * math.sin(ang), ry - 0.14 * math.sin(ang) - 0.13 * math.cos(ang))
        right = px(rx - 0.14 * math.cos(ang) - 0.13 * math.sin(ang), ry - 0.14 * math.sin(ang) + 0.13 * math.cos(ang))
        tri = np.array([tip, left, right], dtype=np.int32)
        cv2.circle(canvas, rp, 11, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.fillPoly(canvas, [tri], (68, 68, 239), cv2.LINE_AA)
        cv2.polylines(canvas, [tri], True, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.circle(canvas, rp, 3, (255, 255, 255), -1, cv2.LINE_AA)

    # 左下角 1.0m 比例尺
    bar_px = max(16, int(round(1.0 / max(res, 1e-4) * sc)))
    bx0, by0 = 14, ch - 14
    if bx0 + bar_px + 48 < cw and by0 > 24:
        cv2.line(canvas, (bx0, by0), (bx0 + bar_px, by0), (71, 85, 105), 2, cv2.LINE_AA)
        cv2.line(canvas, (bx0, by0 - 4), (bx0, by0 + 4), (71, 85, 105), 2, cv2.LINE_AA)
        cv2.line(canvas, (bx0 + bar_px, by0 - 4), (bx0 + bar_px, by0 + 4), (71, 85, 105), 2, cv2.LINE_AA)
        cv2.putText(canvas, '1.0m', (bx0 + bar_px + 6, by0 + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (71, 85, 105), 1, cv2.LINE_AA)

    return canvas


def ros_loop(feeds):
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from nav_msgs.msg import OccupancyGrid, Path as NavPath
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('go2_task_dashboard_read_only')
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        latest = [None]
        last_rendered = 0.0
        scan = [None, 0.0]
        sport_holder = [None]
        last_thermal_parse = [0.0]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(OccupancyGrid, '/map', lambda msg: latest.__setitem__(0, msg), qos)
        node.create_subscription(NavPath, '/plan', lambda msg: setattr(feeds, 'route',
            [(p.pose.position.x, p.pose.position.y) for p in msg.poses]), 1)
        def on_scan(msg):
            scan[:] = [msg, time.monotonic()]
        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        try:
            from unitree_go.msg import LowState, SportModeState
            def on_sport(msg):
                sport_holder[0] = msg
            def on_lowstate(msg):
                now_m = time.monotonic()
                if now_m - last_thermal_parse[0] < 0.35:
                    return
                last_thermal_parse[0] = now_m
                summary = summarize_go2_thermal(msg, sport_holder[0])
                with feeds.condition:
                    feeds.go2_thermal = summary
                    feeds.stamps['thermal'] = now_m
            node.create_subscription(SportModeState, '/lf/sportmodestate', on_sport, qos_profile_sensor_data)
            for topic in ('/lf/lowstate', '/lowstate'):
                node.create_subscription(LowState, topic, on_lowstate, qos_profile_sensor_data)
        except ImportError:
            feeds.errors['thermal'] = 'unitree_go interfaces not sourced'
        try:
            from d1_interfaces.msg import ArmTaskStatus
            def on_arm(msg):
                with feeds.condition:
                    feeds.arm = {k: getattr(msg, k) for k in ('state', 'payload_state', 'canonical_pose', 'active_phase', 'detail', 'failure_code')}
                    feeds.stamps['arm'] = time.monotonic()
            node.create_subscription(ArmTaskStatus, '/arm/task_status', on_arm, qos)
        except ImportError:
            feeds.errors['arm'] = 'D1 interfaces not sourced'
        while not feeds.closed.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = buffer.lookup_transform('map', 'base', rclpy.time.Time())
                age = (node.get_clock().now().nanoseconds -
                    rclpy.time.Time.from_msg(transform.header.stamp).nanoseconds)/1e9
                if not -0.5 <= age <= 2:
                    raise ValueError('stale navigation TF')
                t = transform.transform
                q = t.rotation
                feeds.pose = (t.translation.x, t.translation.y,
                    math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
                if not feeds.trail or math.hypot(feeds.pose[0]-feeds.trail[-1][0], feeds.pose[1]-feeds.trail[-1][1]) >= 0.08:
                    feeds.trail.append((feeds.pose[0], feeds.pose[1]))
            except Exception:
                feeds.pose = None
            if latest[0] is not None and feeds.pose is not None and time.monotonic()-last_rendered > .4:
                last_rendered = time.monotonic()
                points = []
                if scan[0] is not None and time.monotonic()-scan[1] < 1:
                    try:
                        msg = scan[0]
                        t = buffer.lookup_transform('map', msg.header.frame_id, rclpy.time.Time()).transform
                        q = t.rotation
                        angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                        for i in range(0, len(msg.ranges), 4):
                            d = msg.ranges[i]
                            if math.isfinite(d) and msg.range_min <= d <= msg.range_max:
                                a = angle+msg.angle_min+i*msg.angle_increment
                                points.append((t.translation.x+d*math.cos(a), t.translation.y+d*math.sin(a)))
                    except Exception:
                        pass
                ot_state = feeds._read_open_trash_state() or {}
                try:
                    from patrol_waypoint_runner import load_patrol_site_config
                    site_cfg = load_patrol_site_config()
                    poly = site_cfg.boundary_polygon
                    b_xy = site_cfg.basket_center_xy
                    b_r = site_cfg.ignore_drop_zone_radius_m
                except Exception:
                    poly, b_xy, b_r = (), (1.849, -0.216), 0.48
                feeds.image(
                    'map',
                    render_tactical_map(
                        latest[0],
                        feeds.route,
                        feeds.pose,
                        points,
                        trail=list(feeds.trail),
                        patrol_polygon=poly,
                        basket_center_xy=b_xy,
                        basket_ignore_radius_m=b_r,
                        trash_entries=ot_state.get('memory_entries') or (),
                    ),
                )
        node.destroy_node()
        rclpy.shutdown()
    except Exception as error:
        feeds.errors['map'] = str(error)


def start_servers(feeds, http_port, relay_port):
    class Relay(socketserver.BaseRequestHandler):
        def handle(self):
            self.request.settimeout(3)
            sequence = -1
            sent = 0
            print(f'RGBD_RELAY_CONNECTED client={self.client_address}', flush=True)
            try:
                while not feeds.closed.is_set():
                    with feeds.condition:
                        ready = feeds.condition.wait_for(lambda: feeds.closed.is_set() or
                            (feeds.packet is not None and feeds.sequence != sequence
                             and time.monotonic()-feeds.packet_at < 1.0), timeout=4)
                        if feeds.closed.is_set():
                            print(f'RGBD_RELAY_STOP client={self.client_address} '
                                  f'frames_sent={sent} reason=no_new_frame_or_shutdown '
                                  f'upstream_error={feeds.errors.get("front")}', flush=True)
                            return
                        if not ready:
                            continue
                        packet, sequence = feeds.packet, feeds.sequence
                    self.request.sendall(packet)
                    sent += 1
            except OSError as error:
                print(f'RGBD_RELAY_ERROR client={self.client_address} '
                      f'frames_sent={sent} packet_age_s={time.monotonic()-feeds.packet_at:.3f} '
                      f'type={type(error).__name__} detail={error}', flush=True)
    class RelayServer(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True
    class Page(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass
        def do_POST(self):
            if self.path != '/api/perception':
                self.send_error(404)
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 256_000:
                    raise ValueError('metadata too large')
                self.connection.settimeout(1)
                record = json.loads(self.rfile.read(size))
                if not isinstance(record, dict):
                    raise ValueError('invalid metadata')
                if record.get('kind') == 'task_stage':
                    if record.get('stage') not in ('pickup', 'return', 'align', 'place'):
                        raise ValueError('invalid task stage')
                    with feeds.condition:
                        feeds.task_phase = record
                else:
                    feeds.set_perception(record)
            except (ValueError, TypeError, KeyError, OSError):
                self.send_error(400)
                return
            self.send_response(204)
            self.send_header('Content-Length', '0')
            self.end_headers()

        def stream(self, name):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.connection.settimeout(2)
            last = -1
            try:
                while not feeds.closed.is_set():
                    with feeds.condition:
                        feeds.condition.wait_for(lambda: feeds.closed.is_set() or
                            feeds.stamps.get(name, 0) != last, timeout=1)
                        if feeds.closed.is_set():
                            return
                        last = feeds.stamps.get(name, 0)
                        data = feeds.images.get(name) if time.monotonic()-last < 2 else None
                    if data is None:
                        data = _light_placeholder(name)
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+
                        str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n')
                    self.wfile.flush()
            except OSError:
                pass

        def do_GET(self):
            path = self.path.split('?')[0]
            image_age = None
            image_available = False
            if path in ('/stream/front.mjpg', '/stream/wrist.mjpg'):
                self.stream('front' if 'front' in path else 'wrist')
                return
            if path in ('/app.js', '/style.css'):
                data = (ASSETS/path[1:]).read_bytes()
                mime = 'text/javascript; charset=utf-8' if path.endswith('.js') else 'text/css'
            elif path == '/':
                data, mime = (ASSETS/'index.html').read_bytes(), 'text/html; charset=utf-8'
            elif path == '/api/status':
                data, mime = json.dumps(feeds.status(), ensure_ascii=False).encode(), 'application/json'
            elif path in ('/front.jpg', '/wrist.jpg', '/map.jpg'):
                name = path[1:-4]
                with feeds.condition:
                    age = time.monotonic()-feeds.stamps.get(name, 0)
                    data = feeds.images.get(name) if age < 2 else None
                    image_age = age
                    image_available = data is not None
                if data is None:
                    data = _light_placeholder(name)
                mime = 'image/jpeg'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Cache-Control', 'no-store')
            if image_age is not None:
                self.send_header('X-Frame-Age-S', str(image_age))
                self.send_header('X-Frame-Available', 'true' if image_available else 'false')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            try:
                self.wfile.write(data)
            except OSError:
                pass
    relay = RelayServer(('127.0.0.1', relay_port), Relay)
    page = ThreadingHTTPServer(('127.0.0.1', http_port), Page)
    for server in (relay, page):
        threading.Thread(target=server.serve_forever, daemon=True).start()
    return relay, page


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--http-port', type=int, default=8765)
    parser.add_argument('--relay-port', type=int, default=5606)
    parser.add_argument('--host', default='192.168.123.117')
    parser.add_argument('--port', type=int, default=5601)
    parser.add_argument('--board', default='lzq@192.168.123.117')
    parser.add_argument('--wrist-mjpeg-url', default='http://127.0.0.1:18866/stream.mjpg',
                        help='read-only HTTP MJPEG URL for PiPER-L wrist preview instead of D1 container SSH')
    parser.add_argument('--piper-monitor-url', default='http://127.0.0.1:18868/api/state',
                        help='read-only HTTP JSON URL for PiPER-L CAN joint/gripper state')
    args = parser.parse_args()
    feeds = Feeds()
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    servers = start_servers(feeds, args.http_port, args.relay_port)
    wrist_target = (
        (feeds.wrist_mjpeg_loop, (args.wrist_mjpeg_url,))
        if args.wrist_mjpeg_url
        else (feeds.wrist_loop, (args.board,))
    )
    # Pre-import typing/dataclasses-based detector on main thread before spawning
    # workers to avoid Python 3.10 dataclasses sys.modules.get('typing') race.
    import typing  # noqa: F401
    from basket_rgbd_detector import YellowBasketDetector  # noqa: F401
    workers = [
        (feeds.front_loop, (args.host, args.port)),
        wrist_target,
        (ros_loop, (feeds,)),
    ]
    if args.piper_monitor_url:
        workers.append((feeds.piper_monitor_loop, (args.piper_monitor_url,)))
    for function, arguments in workers:
        threading.Thread(target=function, args=arguments, daemon=True).start()
    print(f'Read-only dashboard: http://127.0.0.1:{args.http_port}', flush=True)
    try:
        while not feeds.closed.wait(1):
            pass
    except KeyboardInterrupt:
        pass
    finally:
        feeds.closed.set()
        if feeds.wrist_process:
            feeds.wrist_process.terminate()
        for server in servers:
            server.shutdown()
            server.server_close()


if __name__ == '__main__':
    main()
