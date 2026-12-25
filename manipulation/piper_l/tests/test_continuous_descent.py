import io
import json
import math
import time
import urllib.request
import pytest
from test_tabletop_hover import fixture
from piper_l_task.async_camera_health import AsyncCameraHealth
from piper_l_task.bench_calibration_wrist import CalibrationObservationUnavailable
from piper_l_task.bench_tabletop_descent import BenchTabletopDescent
from piper_l_task.bench_protected_grasp import continuous_descent_plan
from piper_l_task.bench_failure import ReportedSpeedLimitExceeded

def test_descent_uses_continuous_setpoints_and_only_terminal_hold():
    r,_,plan=fixture();plan['execution_mode']='timed_stream'
    p=BenchTabletopDescent(r,r.read,clock=lambda:r.t,sleep=r.sleep,
        emit=lambda event,data:r.events.append(event),speed_percent=1)
    p.follow_no_contact(plan)
    assert len(r.targets)>20
    assert not any(e.startswith('descent_step_') for e in r.events)
    assert r.targets[-1]==pytest.approx(plan['goal_joints_rad'])
    for a,b in zip(r.targets,r.targets[1:]):
        assert max(abs(x-y) for x,y in zip(a,b))<=math.radians(.051)

def test_stream_descent_speed_fault_remains_typed_and_sends_no_further_target():
    r,_,plan=fixture();plan['execution_mode']='timed_stream';r.overspeed=True
    p=BenchTabletopDescent(r,r.read,clock=lambda:r.t,sleep=r.sleep,
        emit=lambda event,data:r.events.append(event),speed_percent=1)
    with pytest.raises(ReportedSpeedLimitExceeded):p.follow_no_contact(plan)
    # Rig injects overspeed after the first command, not during preflight.
    assert len(r.targets)==1
    assert r.targets[-1]!=plan['goal_joints_rad']

def test_merge_keeps_every_checked_waypoint_and_rejects_broken_chain():
    q=[0.]*6;stages=[{}]
    for phase in ['approach_clearance','approach_gate','insert_to_side_grasp']:
        goal=q.copy();goal[1]+=.01
        stages.append(dict(phase=phase,from_joints_rad=q.copy(),
            goal_joints_rad=goal.copy(),command_joints_rad=[goal.copy()]))
        q=goal
    p=continuous_descent_plan(dict(stages=stages))
    assert p['command_joints_rad']==[s['goal_joints_rad'] for s in stages[1:]]
    stages[2]['from_joints_rad'][1]+=.001
    with pytest.raises(ValueError,match='chain'):continuous_descent_plan(dict(stages=stages))


def test_async_camera_health_survives_single_http_timeout_within_freshness_budget(monkeypatch):
    responses = [
        dict(frame_age_s=0.04, error=None),
        TimeoutError('timed out'),
    ]

    class FakeResp(io.BytesIO):
        def __enter__(self):
            return self
        def __exit__(self, *args):
            return False

    def fake_urlopen(url, timeout=0.25):
        item = responses.pop(0) if responses else TimeoutError('timed out')
        if isinstance(item, Exception):
            raise item
        return FakeResp(json.dumps(item).encode())

    monkeypatch.setattr(urllib.request, 'urlopen', fake_urlopen)
    cam = AsyncCameraHealth(max_age_s=0.45)
    cam.start()
    try:
        assert cam.wait_ready(0.5)
        time.sleep(0.08)
        ok, info = cam.ready()
        assert ok is True
        assert info['estimated_frame_age_s'] < 0.45
        time.sleep(0.45)
        ok_expired, info_expired = cam.ready()
        assert ok_expired is False
        assert 'TimeoutError' in (info_expired['last_error'] or '')
    finally:
        cam.stop_event.set()
        cam.thread.join(0.5)


def test_sdk_descent_boundary_tolerates_transient_camera_stall_and_blocks_persistent_loss():
    r, _, plan = fixture()
    plan['execution_mode'] = 'timed_stream'
    calls = [0]
    def transient_camera():
        calls[0] += 1
        return calls[0] >= 4
    r.tabletop_view_ready = transient_camera
    p = BenchTabletopDescent(r, r.read, clock=lambda: r.t, sleep=r.sleep,
        emit=lambda event, data: r.events.append(event), speed_percent=1)
    p.use_sdk_checked_waypoints = True
    p.follow_no_contact(plan)
    assert calls[0] == 4
    assert r.targets[-1] == pytest.approx(plan['goal_joints_rad'])

    r2, _, plan2 = fixture()
    plan2['execution_mode'] = 'timed_stream'
    r2.tabletop_view_ready = lambda: False
    p2 = BenchTabletopDescent(r2, r2.read, clock=lambda: r2.t, sleep=r2.sleep,
        emit=lambda event, data: r2.events.append(event), speed_percent=1)
    p2.use_sdk_checked_waypoints = True
    with pytest.raises(CalibrationObservationUnavailable, match='contact-descent boundary'):
        p2.follow_no_contact(plan2)
    assert r2.targets == []

