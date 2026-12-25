import json
import socket
import time
from types import SimpleNamespace as NS
from urllib.request import urlopen
from urllib.request import Request

import numpy as np
from task_dashboard import Feeds, render_map, start_servers
from network_rgbd_source import HEADER, MAGIC, PROTOCOL_VERSION, TcpRgbdSource


def test_remote_wrist_reader_exits_when_heartbeat_pipe_closes():
    import subprocess
    import sys
    from task_dashboard import WRIST_READER_LEASE
    code = WRIST_READER_LEASE + "\nprint('ready',flush=True)\nwhile True:time.sleep(.1)\n"
    process = subprocess.Popen([sys.executable, '-u', '-c', code],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        process.stdin.write(b'heartbeat\n')
        process.stdin.flush()
        assert process.stdout.readline() == b'ready\n'
        assert process.poll() is None
        process.stdin.close()
        assert process.wait(timeout=2) == 0
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()


def test_remote_wrist_reader_exits_after_lost_heartbeat_even_with_open_pipe():
    import subprocess
    import sys
    from task_dashboard import WRIST_READER_LEASE
    # Use the production six-second lease, not a separately copied watchdog.
    code = WRIST_READER_LEASE + "\nprint('ready',flush=True)\nwhile True:time.sleep(.1)\n"
    process = subprocess.Popen([sys.executable, '-u', '-c', code],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    try:
        assert process.stdout.readline() == b'ready\n'
        assert process.wait(timeout=8) == 0
    finally:
        process.stdin.close()
        if process.poll() is None:
            process.kill()
            process.wait()


def test_page_actual_image_refresh_and_overlay_freshness():
    from pathlib import Path
    import shutil
    import subprocess
    import pytest
    node = shutil.which('node')
    if node is None:
        pytest.skip('Node.js is required for page-script unit tests')
    subprocess.run([node, str(Path(__file__).with_name('dashboard_image_refresh.cjs'))],
                   check=True, timeout=10)


def test_light_layout_preserves_live_view_and_status_hooks():
    from pathlib import Path
    import re
    assets = Path(__file__).resolve().parents[1] / 'dashboard'
    html = (assets / 'index.html').read_text()
    css = (assets / 'style.css').read_text()
    ids = re.findall(r'id="([^"]+)"', html)
    assert len(ids) == len(set(ids))
    assert {'front', 'wrist', 'map', 'boxes', 'classes', 'timeline',
            'total', 'roundTime', 'stageTime', 'armLabel',
            'go2MaxTemp', 'go2LegGrid', 'headerTempBadge', 'piperJoints'} <= set(ids)
    assert 'color-scheme:light' in css
    assert '.progress-card{grid-column:1/-1}' in css
    assert '@media(max-width:700px)' in css
    assert '/front.jpg' in html and 'id="wrist"' in html
    assert not {'step-return', 'step-align', 'step-place'} & set(ids)
    assert 'return-steps' not in html and 'return-steps' not in css
    assert {'stage', 'note', 'missionProgress'} <= set(ids)
    assert 'grid-template-columns:repeat(2,minmax(0,1fr));align-items:stretch' in css
    assert '.front-card{grid-column:1;grid-row:1}' in css
    assert '.wrist-card{grid-column:2;grid-row:1}' in css
    assert '.map-card{grid-column:1/-1;grid-row:2}' in css
    assert '.map-focused .map-image{' in css
    assert '.map-focused .map-card{grid-column:1/-1;grid-row:1}' not in css
    assert html.index('class="card front-card"') < html.index('class="card wrist-card"') < html.index('class="card map-card"')
    assert 'missionProgress' in ids
    assert 'object-fit:contain' in css
    assert '/stream/wrist.mjpg' not in html  # Only the sequential JPEG reader.


def test_map_removes_unknown_margin_without_cropping_known_room_or_pose():
    cells = np.full((100, 100), -1)
    cells[40:60, 40:60] = 0
    msg = NS(info=NS(width=100, height=100, resolution=.1,
        origin=NS(position=NS(x=0, y=0), orientation=NS(x=0, y=0, z=0, w=1))),
        data=cells.ravel().tolist())
    image = render_map(msg, [(3, 5), (5, 5)], (7, 5, 0))
    assert image.shape[0] < 100 and image.shape[1] < 100
    assert np.any(np.all(image == (30, 40, 240), axis=2))
    assert np.any(np.all(image == (20, 170, 20), axis=2))


def test_page_structure_reloads_with_assets_without_stale_startup_html(tmp_path, monkeypatch):
    import task_dashboard
    monkeypatch.setattr(task_dashboard, 'ASSETS', tmp_path)
    index = tmp_path / 'index.html'
    index.write_text('<main>first</main>')
    feeds = Feeds()
    relay, page = start_servers(feeds, 0, 0)
    try:
        url = 'http://127.0.0.1:' + str(page.server_address[1])
        with urlopen(url) as response:
            assert response.read() == b'<main>first</main>'
        index.write_text('<main>updated camera and map layout</main>')
        with urlopen(url) as response:
            assert b'updated camera and map layout' in response.read()
    finally:
        feeds.closed.set()
        for server in (relay, page):
            server.shutdown()
            server.server_close()


def test_stage_events_do_not_replace_perception_or_issue_motion():
    feeds = Feeds()
    feeds.set_perception({'kind': 'trash', 'width': 640, 'height': 480, 'detections': []})
    relay, page = start_servers(feeds, 0, 0)
    try:
        url = 'http://127.0.0.1:' + str(page.server_address[1])
        for stage in ('return', 'align', 'place'):
            request = Request(url+'/api/perception', data=json.dumps({
                'kind': 'task_stage', 'stage': stage, 'mission_started_at': 'current'}).encode(),
                headers={'Content-Type': 'application/json'})
            with urlopen(request) as response:
                assert response.status == 204
            assert feeds.task_phase['stage'] == stage
            assert feeds.perception['kind'] == 'trash'
    finally:
        feeds.closed.set()
        for server in (relay, page):
            server.shutdown()
            server.server_close()


def test_persistent_dashboard_detaches_from_task_process_group():
    from pathlib import Path
    source = (Path(__file__).resolve().parents[1] / 'run_task_dashboard.sh').read_text()
    assert 'nohup setsid /usr/bin/python3' in source


def test_lossless_fanout_two_clients_and_read_only_page():
    feeds = Feeds()
    relay, page = start_servers(feeds, 0, 0)
    sockets = []
    try:
        for _ in range(2):
            sockets.append(socket.create_connection(relay.server_address, timeout=2))
        packet = HEADER.pack(MAGIC, PROTOCOL_VERSION, HEADER.size, 7, 1, 1, 1, 1,
            123.5, .001, 1, 1, 0, 0, 3, 2) + bytes((1, 2, 3, 232, 3))
        with feeds.condition:
            feeds.packet = packet
            feeds.packet_at = time.monotonic()
            feeds.sequence = 1
            feeds.condition.notify_all()
        for connection in sockets:
            source = TcpRgbdSource(retain_packet=True)
            source._socket = connection
            frame = source.read()
            assert source.last_packet == packet
            assert frame.frame_id == 7
            assert abs(frame.aligned_depth_m[0, 0]-1) < 1e-5
        url = 'http://%s:%s' % page.server_address
        with urlopen(url+'/api/status') as response:
            assert json.load(response)['read_only'] is True
        with urlopen(url) as response:
            html = response.read().decode()
            assert 'PiPER-L 腕部相机' in html and '导航地图' in html and 'Go2 本体电机温度' in html
        with urlopen(url+'/front.jpg') as response:
            assert response.headers['Content-Type'] == 'image/jpeg'
            assert response.headers['X-Frame-Available'] == 'false'
        record = {'kind':'trash', 'width':640, 'height':480, 'state':'approach',
            'detections':[{'class_name':'bowl', 'bbox_xyxy':[10,20,100,120],
                          'accepted':True, 'confidence':.9, 'distance_m':.5}]}
        feeds.image('front', np.zeros((32, 32, 3), np.uint8))
        with urlopen(Request(url+'/api/perception', data=json.dumps(record).encode())) as response:
            assert response.status == 204
        with urlopen(url+'/api/status') as response:
            result = json.load(response)
            assert result['view']['detections'][0]['label'] == '碗'
        feeds.image('front', np.zeros((32, 32, 3), np.uint8))
        with urlopen(url+'/front.jpg') as response:
            assert response.headers['X-Frame-Available'] == 'true'
            assert float(response.headers['X-Frame-Age-S']) < 2
        with urlopen(url+'/stream/front.mjpg', timeout=2) as response:
            assert 'multipart/x-mixed-replace' in response.headers['Content-Type']
            assert response.readline().strip() == b'--frame'
            assert b'image/jpeg' in response.readline()
        # A lost upstream must not serve the old packet as a new frame.
        with feeds.condition:
            feeds.packet = None
            feeds.sequence += 1
            feeds.errors['front'] = 'upstream disconnected'
            feeds.condition.notify_all()
        with urlopen(url+'/api/status') as response:
            assert not json.load(response)['view']['detections']
        sockets[0].settimeout(.1)
        import pytest
        with pytest.raises(TimeoutError):
            sockets[0].recv(1)
    finally:
        feeds.closed.set()
        with feeds.condition:
            feeds.condition.notify_all()
        for connection in sockets:
            connection.close()
        for server in (relay, page):
            server.shutdown()
            server.server_close()


def test_map_renders_occupancy_path_and_pose():
    info = NS(width=20, height=20, resolution=.1, origin=NS(
        position=NS(x=0, y=0), orientation=NS(x=0, y=0, z=0, w=1)))
    msg = NS(info=info, data=[0]*400)
    image = render_map(msg, [(0, 0), (1, 1)], (1, 1, 0))
    assert image.shape == (20, 20, 3)
    assert np.any(image[:, :, 2] != image[:, :, 0])


def test_internal_relay_is_bypassed_for_upstream(monkeypatch):
    monkeypatch.setenv('GO2_TASK_RGBD_RELAY', '127.0.0.1:5606')
    assert TcpRgbdSource().port == 5606
    assert TcpRgbdSource(host='192.168.123.117', port=5601).port == 5606
    assert TcpRgbdSource(host='192.168.123.117', port=5601, allow_relay=False).port == 5601
    assert TcpRgbdSource(allow_relay=False).port == 5601


def test_wrist_mjpeg_loop_ingests_piper_stream():
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer
    import cv2

    ok, encoded = cv2.imencode('.jpg', np.zeros((16, 24, 3), np.uint8))
    assert ok
    jpeg_bytes = encoded.tobytes()
    stop_stream = threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            self.wfile.write(
                b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                + str(len(jpeg_bytes)).encode()
                + b'\r\n\r\n'
                + jpeg_bytes
                + b'\r\n'
            )
            self.wfile.flush()
            stop_stream.wait(3.0)

        def log_message(self, *args):
            pass

    server = HTTPServer(('127.0.0.1', 0), Handler)
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    feeds = Feeds()
    url = f'http://127.0.0.1:{server.server_address[1]}/stream.mjpg'
    worker = threading.Thread(target=feeds.wrist_mjpeg_loop, args=(url,), daemon=True)
    worker.start()
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and 'wrist' not in feeds.images:
            time.sleep(0.05)
        assert feeds.images.get('wrist') == jpeg_bytes
        assert 'wrist' not in feeds.errors
    finally:
        feeds.closed.set()
        stop_stream.set()
        server.shutdown()
        server.server_close()
        worker.join(timeout=2.0)


def test_new_relay_client_cannot_receive_stale_cached_packet():
    feeds = Feeds()
    feeds.packet = b'stale frame'
    feeds.packet_at = time.monotonic()-2
    feeds.sequence = 1
    relay, page = start_servers(feeds, 0, 0)
    connection = socket.create_connection(relay.server_address, timeout=2)
    try:
        connection.settimeout(.15)
        import pytest
        with pytest.raises(TimeoutError):
            connection.recv(1)
    finally:
        feeds.closed.set()
        with feeds.condition:
            feeds.condition.notify_all()
        connection.close()
        for server in (relay, page):
            server.shutdown()
            server.server_close()


def test_relay_survives_frame_gap_without_sending_stale_data():
    feeds = Feeds()
    relay, page = start_servers(feeds, 0, 0)
    connection = socket.create_connection(relay.server_address, timeout=6)
    try:
        # The old handler closed at four seconds, even though upstream could
        # subsequently recover. No bytes (including stale cache) may be sent.
        connection.settimeout(4.2)
        import pytest
        with pytest.raises(TimeoutError):
            connection.recv(1)
        packet = HEADER.pack(MAGIC, PROTOCOL_VERSION, HEADER.size, 8, 1, 1, 1, 1,
            123.5, .001, 1, 1, 0, 0, 3, 2) + bytes((1, 2, 3, 232, 3))
        with feeds.condition:
            feeds.packet = packet
            feeds.packet_at = time.monotonic()
            feeds.sequence += 1
            feeds.condition.notify_all()
        source = TcpRgbdSource(timeout_s=1)
        source._socket = connection
        assert source.read().frame_id == 8
    finally:
        feeds.closed.set()
        with feeds.condition:
            feeds.condition.notify_all()
        connection.close()
        for server in (relay, page):
            server.shutdown()
            server.server_close()


def test_go2_thermal_summary_and_piper_carry_guard():
    from piper_return_guard import evaluate_piper_carry_state, summarize_go2_thermal

    motors = [NS(temperature=38 + i, tau_est=(-9.2 if i in (6, 9) else 3.5)) for i in range(12)]
    low = NS(motor_state=motors, bms_state=NS(soc=63, bq_ntc=[34], mcu_ntc=[36]),
             temperature_ntc1=41, temperature_ntc2=42)
    sport_lock = NS(mode=6, gait_type=1)
    summary = summarize_go2_thermal(low, sport_lock)
    assert summary['available'] is True
    assert summary['max_temp_c'] == 49
    assert summary['soc_pct'] == 63
    assert summary['joint_lock_strain'] is True
    assert summary['level'] == 'warn'
    assert len(summary['legs']) == 4

    hot_motors = [NS(temperature=67 if i == 9 else 42, tau_est=4.2) for i in range(12)]
    hot = summarize_go2_thermal(NS(motor_state=hot_motors, bms_state=None))
    assert hot['level'] == 'danger'
    assert 'RL' in hot['max_motor_label']

    ok, msg, info = evaluate_piper_carry_state({
        'can': {'connected': True},
        'robot': {'q_deg': [0.2, 60.8, -5.9, -0.1, -50.2, 0.0], 'enabled': [True]*6, 'gripper_width_mm': 35.4},
    }, require_payload=True)
    assert ok is True, msg
    assert info['folded_carry'] is True

    bad_ok, _, _ = evaluate_piper_carry_state({
        'can': {'connected': True},
        'robot': {'q_deg': [0.0, 20.0, -6.0, 0.0, -50.0, 0.0], 'enabled': [True]*6, 'gripper_width_mm': 35.4},
    }, require_payload=True)
    assert bad_ok is False

    zero_ok, _, _ = evaluate_piper_carry_state({
        'can': {'connected': True},
        'robot': {'q_deg': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 'enabled': [True]*6, 'gripper_width_mm': 35.4},
    }, require_payload=True)
    assert zero_ok is False
