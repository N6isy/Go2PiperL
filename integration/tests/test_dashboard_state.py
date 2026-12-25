import math
from datetime import datetime
from dashboard_state import human_view
from dashboard_telemetry import DashboardPublisher, clean


def test_new_discovery_does_not_show_previous_round_place_phase():
    data = {'mission': {'status': 'discover', 'started_at': '2026-10-13T10:00:00',
                       'mode': 'fixed_wrist_empty_demo'},
            'task_phase': {'mission_started_at': '2026-10-13T10:00:00', 'stage': 'place'}}
    view = human_view(data, 0)
    assert view['phase_code'] is None
    assert '寻找下一件' in view['stage']


def test_timer_freezes_when_mission_stops():
    start = datetime.fromtimestamp(1000).isoformat()
    finish = datetime.fromtimestamp(1060).isoformat()
    data = {'mission': {'status': 'stopped', 'started_at': start, 'finished_at': finish}, 'arm': {}}
    assert human_view(data, 1100)['total_elapsed_s'] == 60
    assert human_view(data, 1200)['total_elapsed_s'] == 60
    assert not human_view(data, 1200)['timer_running']


def test_running_timer_and_empty_fallback_label_not_real_grasp():
    data = {'mission': {'status': 'discover', 'started_at': datetime.fromtimestamp(1000).isoformat(),
        'completed': ['bowl'], 'cycles': [{'class_name':'bowl', 'pickup_outcome':'safe_empty_fallback'}]},
        'arm': {'state': 1, 'payload_state': 0, 'canonical_pose': 0}}
    view = human_view(data, 1065)
    assert view['total_elapsed_s'] == 65
    assert view['completed'] == 1
    assert next(c for c in view['classes'] if c['name']=='碗')['state'] == '空载流程已完成'
    assert view['payload'] == '空夹爪'


def test_stale_detections_hidden_and_observer_cannot_replace_task_stage():
    data = {'mission': {'status':'discover'}, 'perception': {'fresh':False,
        'detections':[{'class_name':'bowl'}]}}
    assert not human_view(data, 0)['detections']
    data['perception'] = {'fresh':True, 'source':'observe_only', 'state':'hold', 'detections':[]}
    assert human_view(data, 0)['stage'] == '进入巡检区 / 寻找下一件'


def test_nonfinite_metadata_is_cleaned_and_disabled_publisher_never_networks(monkeypatch):
    assert clean({'x': math.nan, 'y': [math.inf, .2]}) == {'x':None, 'y':[None, .2]}
    monkeypatch.delenv('GO2_TASK_DASHBOARD', raising=False)
    publisher = DashboardPublisher()
    publisher.publish({'state': 'search'})
    assert publisher.queue.empty()


def test_fixed_wrist_return_alignment_and_placement_have_independent_stages():
    data = {'mission': {'status': 'pickup_return_drop', 'started_at': '2026-10-12T21:00:00',
                       'mode': 'fixed_wrist_empty_demo'}}
    for code, label in [('return', '返篮 · 地图导航'), ('align', '对齐 · 视觉停靠'),
                        ('place', '放置 · 前伸演示')]:
        data['task_phase'] = {'stage': code, 'mission_started_at': data['mission']['started_at']}
        assert human_view(data, 0)['stage'] == label
    data['task_phase']['mission_started_at'] = 'previous mission'
    assert human_view(data, 0)['stage'] == '寻找与模拟拾取'
    data['mission']['status'] = 'stopped'
    assert human_view(data, 0)['stage'] == '任务已停止'
