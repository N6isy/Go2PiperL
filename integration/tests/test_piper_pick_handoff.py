import ast
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_pick_handoff import command, handoff, publish


@pytest.mark.parametrize('target', ['yellow_cube','zucchini','bowl'])
def test_stationary_pick_only_forwards_class_and_side(target):
    checkpoint=handoff(target,'right',100.)
    args=command(checkpoint,101.)
    assert '--execute' not in args
    assert args[args.index('--object')+1]==target
    assert args[args.index('--side')+1]=='right'
    assert '--sdk-checked-waypoints' in args
    assert command(checkpoint,101.,execute=True)[-3:]==[
        '--execute','--confirm','ATTENDED_GO2_PIPER']


def test_handoff_blocks_stale_and_unknown_inputs(tmp_path):
    path=tmp_path/'handoff.json'
    publish(path,'bowl','left')
    value=json.loads(path.read_text())
    with pytest.raises(ValueError,match='expired'):
        command(value,value['wall_s']+11)
    with pytest.raises(ValueError,match='invalid pickup'):
        command({**value,'side':'forward'},value['wall_s'])
    with pytest.raises(ValueError,match='checkpoint required'):
        command({**value,'kind':'unrelated'},value['wall_s'])


def test_gateway_exports_on_stationary_base_without_dispatch_or_stand(tmp_path):
    path=Path(__file__).resolve().parents[1]/'go2_sport_task_gateway.py'
    source=ast.parse(path.read_text())
    gateway=next(node for node in source.body if isinstance(node,ast.ClassDef)
                 and node.name=='VisualFollowGateway')
    advance=next(node for node in gateway.body if isinstance(node,ast.FunctionDef)
                 and node.name=='_advance_task')
    ns={'math':math}
    exec(compile(ast.Module(body=[advance],type_ignores=[]),str(path),'exec'),ns)
    calls=[]
    out=tmp_path/'handoff.json'
    state=SimpleNamespace(task_phase='waiting_arm_pick',last_hold_stop_time=0.,
                          args=SimpleNamespace(piper_pick_handoff_file=out),
                          locked_target_class='zucchini',target_side_after_turn='left',
                          latest_state_time=10.,latest_sport_mode=7,latest_sport_error=0,
                          latest_horizontal_speed=0.,latest_heading_rate=0.,
                          _publish_stop=lambda:calls.append('stop'),_latch_stop=calls.append)
    ns['_advance_task'](state,10.1)
    assert calls==['stop']
    assert json.loads(out.read_text())['object']=='zucchini'
    state.latest_sport_mode=1
    ns['_advance_task'](state,10.2)
    assert calls[-1]=='piper_pick_handoff_go2_not_stationary'


def _load_gateway_methods(*method_names):
    path = Path(__file__).resolve().parents[1] / 'go2_sport_task_gateway.py'
    source = ast.parse(path.read_text(encoding='utf-8'))
    gateway = next(
        node for node in source.body
        if isinstance(node, ast.ClassDef) and node.name == 'VisualFollowGateway'
    )
    ns = {
        'math': math,
        'os': __import__('os'),
        'Path': Path,
        'signal': __import__('signal'),
        'subprocess': __import__('subprocess'),
        'sys': sys,
        'time': __import__('time'),
        '__file__': str(path),
        'STANDUP_API_ID': 1004,
        'BALANCESTAND_API_ID': 1002,
    }
    for name in method_names:
        fn = next(node for node in gateway.body if isinstance(node, ast.FunctionDef) and node.name == name)
        exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), ns)
    return ns


def test_verify_pick_result_and_result_file_fail_closed(tmp_path):
    from piper_pick_handoff import (
        RESULT_KIND,
        extract_run_directories,
        validate_verified_result_file,
        verify_pick_result,
        write_verified_result,
    )

    good = dict(
        status='PICK_LIFT_CARRY_HELD',
        object='yellow_cube',
        target_side='left',
        transport_pose_executed=True,
        automatic_reset=False,
        automatic_retry=False,
    )
    assert verify_pick_result(good, expected_object='yellow_cube', expected_side='left') == good

    for bad_patch in (
        dict(status='BLOCKED_NO_EXECUTION'),
        dict(object='bowl'),
        dict(target_side='right'),
        dict(transport_pose_executed=False),
        dict(automatic_reset=True),
        dict(automatic_retry=True),
    ):
        with pytest.raises(ValueError):
            verify_pick_result({**good, **bad_patch}, expected_object='yellow_cube', expected_side='left')

    local_dir, board_dir = extract_run_directories(
        '本次日志：/tmp/local_run\n其他输出\n',
        '本次目录：/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/desktop_run_1\n',
    )
    assert local_dir == '/tmp/local_run'
    assert board_dir.endswith('/desktop_run_1')

    res_path = tmp_path / 'verified.json'
    write_verified_result(res_path, dict(
        schema_version=1,
        kind=RESULT_KIND,
        status='PICK_LIFT_CARRY_HELD',
        object='yellow_cube',
        side='left',
        transport='wireless',
        local_run_dir=local_dir,
        board_run_dir=board_dir,
        verified_by_board_result=True,
        verified_at_wall_s=1000.0,
        board_result=good,
    ))
    validated = validate_verified_result_file(
        res_path, expected_object='yellow_cube', expected_side='left', not_before_wall_s=995.0
    )
    assert validated['status'] == 'PICK_LIFT_CARRY_HELD'

    with pytest.raises(ValueError, match='stale'):
        validate_verified_result_file(
            res_path, expected_object='yellow_cube', expected_side='left', not_before_wall_s=1005.0
        )
    with pytest.raises(ValueError, match='mismatch|does not match'):
        validate_verified_result_file(
            res_path, expected_object='zucchini', expected_side='left', not_before_wall_s=995.0
        )


def test_auto_piper_pick_gateway_stands_only_after_verified_result(tmp_path, monkeypatch):
    from piper_pick_handoff import RESULT_KIND, write_verified_result

    ns = _load_gateway_methods('_advance_task', '_advance_auto_piper_pick', '_stop_piper_pick_worker')
    logger = SimpleNamespace(warn=lambda *a, **k: None, info=lambda *a, **k: None, error=lambda *a, **k: None)

    class FakeWorker:
        def __init__(self, rc_ref):
            self.pid = 999999
            self._rc_ref = rc_ref
        def poll(self):
            return self._rc_ref[0]

    def make_state(result_dir, rc_ref):
        events = []
        state = SimpleNamespace(
            task_phase='waiting_arm_pick',
            task_phase_started=10.0,
            last_hold_stop_time=0.0,
            args=SimpleNamespace(
                auto_piper_pick=True,
                piper_pick_handoff_file=None,
                piper_transport='wireless',
                piper_pick_confirm='ATTENDED_GO2_PIPER',
                piper_pick_result_dir=result_dir,
                arm_task_status_discovery_timeout=10.0,
                arm_pick_finish_timeout=600.0,
                stand_recovery_time=3.0,
                balance_settle_time=1.5,
                commissioning_skip_arm_pick=False,
            ),
            locked_target_class='zucchini',
            target_side_after_turn='left',
            latest_state_time=10.0,
            latest_sport_mode=7,
            latest_sport_error=0,
            latest_horizontal_speed=0.0,
            latest_heading_rate=0.0,
            piper_pick_worker=None,
            piper_pick_started_mono=None,
            piper_pick_started_wall_s=None,
            piper_pick_lying_steady_since=None,
            piper_pick_result_file=None,
            piper_pick_handoff_file=None,
            piper_pick_log_handle=None,
            piper_pick_verified=False,
            arm_pick_goal_requested=False,
            arm_pick_seen=False,
            arm_pick_started_time=None,
            arm_pick_result_received=False,
            arm_pick_action_succeeded=False,
            synthetic_no_payload_transport=False,
            get_logger=lambda: logger,
            _publish_stop=lambda: events.append(('stop',)),
            _publish_posture=lambda api: events.append(('posture', api)),
            _latch_stop=lambda reason: events.append(('latch', reason)),
        )
        state._advance_auto_piper_pick = lambda now: ns['_advance_auto_piper_pick'](state, now)
        state._stop_piper_pick_worker = lambda: ns['_stop_piper_pick_worker'](state)
        return state, events

    # Case 1: Verified success -> StandUp -> BalanceStand -> payload_transport_ready
    current_rc = [None]
    spawned = []
    monkeypatch.setattr(ns['subprocess'], 'Popen', lambda cmd, **kw: (spawned.append(cmd), FakeWorker(current_rc[0]))[1])
    rc_ok = [None]
    current_rc[0] = rc_ok
    state, events = make_state(tmp_path / 'ok', rc_ok)

    state.latest_state_time = 10.1
    ns['_advance_task'](state, 10.1)
    assert state.piper_pick_worker is None  # needs 1.0s steady lying

    state.latest_state_time = 11.2
    ns['_advance_task'](state, 11.2)
    assert state.piper_pick_worker is not None
    assert '--execute' in spawned[0] and '--result-file' in spawned[0]

    # Finish with exit code 0 AND valid board-verified result file
    write_verified_result(state.piper_pick_result_file, dict(
        schema_version=1,
        kind=RESULT_KIND,
        status='PICK_LIFT_CARRY_HELD',
        object='zucchini',
        side='left',
        transport='wireless',
        local_run_dir='/tmp/l',
        board_run_dir='/home/lzq/Project/piper_l_releases/20261117_01/repo/manipulation/piper_l/output/desktop_run_ok',
        verified_by_board_result=True,
        verified_at_wall_s=state.piper_pick_started_wall_s + 1.0,
        board_result=dict(
            status='PICK_LIFT_CARRY_HELD',
            object='zucchini',
            target_side='left',
            transport_pose_executed=True,
            automatic_reset=False,
            automatic_retry=False,
        ),
    ))
    rc_ok[0] = 0
    state.latest_state_time = 20.0
    ns['_advance_task'](state, 20.0)
    assert state.task_phase == 'standing'
    assert ('posture', 1004) in events

    state.latest_state_time = 23.1
    state.latest_sport_mode = 1
    ns['_advance_task'](state, 23.1)
    assert state.task_phase == 'balance_standing'
    assert ('posture', 1002) in events

    state.latest_state_time = 24.7
    ns['_advance_task'](state, 24.7)
    assert state.task_phase == 'payload_transport_ready'
    assert not any(ev[0] == 'latch' for ev in events)

    # Case 2: Nonzero worker exit -> fail-closed (no StandUp)
    rc_fail = [None]
    current_rc[0] = rc_fail
    state2, events2 = make_state(tmp_path / 'fail_rc', rc_fail)
    state2.latest_state_time = 10.1
    ns['_advance_task'](state2, 10.1)
    state2.latest_state_time = 11.2
    ns['_advance_task'](state2, 11.2)
    rc_fail[0] = 2
    state2.latest_state_time = 15.0
    ns['_advance_task'](state2, 15.0)
    assert state2.task_phase == 'waiting_arm_pick'
    assert not any(ev[0] == 'posture' for ev in events2)
    assert any(ev[0] == 'latch' and 'exit_code=2' in ev[1] for ev in events2)

    # Case 3: Exit code 0 WITHOUT verified result file -> fail-closed (no StandUp)
    rc_unverified = [None]
    current_rc[0] = rc_unverified
    state3, events3 = make_state(tmp_path / 'fail_unverified', rc_unverified)
    state3.latest_state_time = 10.1
    ns['_advance_task'](state3, 10.1)
    state3.latest_state_time = 11.2
    ns['_advance_task'](state3, 11.2)
    rc_unverified[0] = 0
    state3.latest_state_time = 15.0
    ns['_advance_task'](state3, 15.0)
    assert state3.task_phase == 'waiting_arm_pick'
    assert not any(ev[0] == 'posture' for ev in events3)
    assert any(ev[0] == 'latch' and 'result_unverified' in ev[1] for ev in events3)

    # Case 4: Go2 disturbed during pick (mode leaves 7) -> fail-closed (no StandUp)
    rc_disturbed = [None]
    current_rc[0] = rc_disturbed
    monkeypatch.setattr(ns['os'], 'killpg', lambda pid, sig: None)
    state4, events4 = make_state(tmp_path / 'disturbed', rc_disturbed)
    state4.latest_state_time = 10.1
    ns['_advance_task'](state4, 10.1)
    state4.latest_state_time = 11.2
    ns['_advance_task'](state4, 11.2)
    state4.latest_sport_mode = 1
    state4.latest_state_time = 12.0
    ns['_advance_task'](state4, 12.0)
    assert state4.task_phase == 'waiting_arm_pick'
    assert not any(ev[0] == 'posture' for ev in events4)
    assert any(ev[0] == 'latch' and 'not_stationary_during_pick' in ev[1] for ev in events4)

    # Case 5: BalanceStand not settled in mode 1 -> fail-closed
    state5, events5 = make_state(tmp_path / 'bad_stand', [None])
    state5.task_phase = 'balance_standing'
    state5.task_phase_started = 30.0
    state5.latest_state_time = 31.6
    state5.latest_sport_mode = 7
    ns['_advance_task'](state5, 31.6)
    assert state5.task_phase == 'balance_standing'
    assert any(ev[0] == 'latch' and 'balance_stand_not_verified' in ev[1] for ev in events5)

    # Case 6: Transient sport error during BalanceStand transition (<0.8s) clears -> ready
    state6, events6 = make_state(tmp_path / 'transient_err', [None])
    state6.task_phase = 'balance_standing'
    state6.task_phase_started = 40.0
    state6.latest_sport_mode = 1
    state6.latest_sport_error = 2
    state6.latest_state_time = 40.05
    ns['_advance_task'](state6, 40.05)
    assert not any(ev[0] == 'latch' for ev in events6)
    state6.latest_sport_error = 0
    state6.latest_state_time = 41.6
    ns['_advance_task'](state6, 41.6)
    assert state6.task_phase == 'payload_transport_ready'
    assert not any(ev[0] == 'latch' for ev in events6)

    # Case 7: Persistent sport error during BalanceStand (>=0.8s) -> fail-closed latch
    state7, events7 = make_state(tmp_path / 'persistent_err', [None])
    state7.task_phase = 'balance_standing'
    state7.task_phase_started = 50.0
    state7.latest_sport_mode = 1
    state7.latest_sport_error = 2
    state7.latest_state_time = 50.05
    ns['_advance_task'](state7, 50.05)
    assert not any(ev[0] == 'latch' for ev in events7)
    state7.latest_state_time = 50.90
    ns['_advance_task'](state7, 50.90)
    assert any(ev[0] == 'latch' and ev[1] == 'go2_sport_error_during_balance_stand:2' for ev in events7)


def test_side_turn_drift_suppression_projects_to_body_frame_and_clamps():
    import ast, math
    from types import SimpleNamespace
    from integration.turn_completion_policy import TurnCompletionGuard, turn_command_rate

    gateway_path = Path(__file__).resolve().parents[1] / 'go2_sport_task_gateway.py'
    tree = ast.parse(gateway_path.read_text(encoding='utf-8'))
    gw_cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'VisualFollowGateway')
    methods = {n.name: n for n in gw_cls.body if isinstance(n, ast.FunctionDef)}
    angle_delta = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'angle_delta')
    mod = ast.Module(body=[angle_delta, methods['_advance_task']], type_ignores=[])
    ns = dict(math=math, turn_command_rate=turn_command_rate)
    exec(compile(mod, str(gateway_path), 'exec'), ns)

    moves = []
    latched = []
    logger = SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None)
    args = SimpleNamespace(
        turn_clearance_max_age=0.75,
        turn_emergency_clearance=0.45,
        lidar_max_age=0.60,
        lidar_emergency_clearance=0.06,
        post_center_turn_degrees=97.0,
        post_center_max_drift=0.20,
        post_center_turn_tolerance_degrees=7.0,
        post_center_turn_min_yaw_rate=0.12,
        post_center_turn_yaw_rate=0.20,
        post_center_turn_drift_gain=0.8,
        post_center_turn_max_correction_speed=0.05,
    )
    state = SimpleNamespace(
        args=args,
        task_phase='side_turn_right',
        side_turn_sign=-1.0,
        side_turn_start_position=(0.0, 0.0),
        side_turn_start_yaw=0.0,
        latest_position=(0.03, -0.03),
        latest_yaw=-math.pi / 4.0,  # rotated 45 deg right; (0.03, -0.03) is +0.0424 m forward in body frame
        latest_visible_clearance=(0.8, 0.8),
        latest_clearance_time=10.0,
        latest_lidar_time=10.0,
        side_turn_progress_rad=0.0,
        side_turn_last_log=0.0,
        side_turn_completion_guard=TurnCompletionGuard(0.0, math.radians(97.0), 0.12, 25.0),
        _lidar_sweep_clearance=lambda sign, rem: 0.30,
        _publish_move=lambda vx, vy, wz: moves.append((vx, vy, wz)),
        _publish_stop=lambda: None,
        _latch_stop=lambda reason: latched.append(reason),
        get_logger=lambda: logger,
    )
    ns['_advance_task'](state, 10.1)
    assert not latched
    assert len(moves) == 1
    vx, vy, wz = moves[0]
    assert vx == pytest.approx(-0.8 * math.hypot(0.03, 0.03), abs=1e-6)
    assert vy == pytest.approx(0.0, abs=1e-6)
    assert wz < 0.0

    # Large drift within 0.20 m is clamped at max_correction_speed (0.05 m/s)
    state.latest_position = (0.08, -0.08)
    ns['_advance_task'](state, 10.2)
    assert moves[-1][0] == pytest.approx(-0.05, abs=1e-6)
    assert moves[-1][1] == pytest.approx(0.0, abs=1e-6)

    # Drift beyond 0.20 m still fails closed
    state.latest_position = (0.0, -0.21)
    ns['_advance_task'](state, 10.3)
    assert latched == ['post_center_right_turn_translation_drift:0.210m']


def test_wait_turn_clearance_requires_stationary_settle_before_turn():
    import ast, math
    from types import SimpleNamespace

    gateway_path = Path(__file__).resolve().parents[1] / 'go2_sport_task_gateway.py'
    tree = ast.parse(gateway_path.read_text(encoding='utf-8'))
    gw_cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'VisualFollowGateway')
    methods = {n.name: n for n in gw_cls.body if isinstance(n, ast.FunctionDef)}
    mod = ast.Module(body=[methods['_advance_task']], type_ignores=[])
    ns = dict(math=math)
    exec(compile(mod, str(gateway_path), 'exec'), ns)

    began = []
    latched = []
    logger = SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None)
    state = SimpleNamespace(
        args=SimpleNamespace(packet_timeout=1.20, turn_clearance_max_age=0.75, lidar_max_age=0.60),
        task_phase='wait_turn_clearance',
        task_phase_started=10.0,
        turn_clearance_settled_since=None,
        latest_state_time=10.1,
        latest_horizontal_speed=0.14,  # still coasting forward!
        latest_heading_rate=0.0,
        latest_clearance_time=10.2,
        latest_lidar_time=10.2,
        _publish_stop=lambda: None,
        _latch_stop=lambda r: latched.append(r),
        _begin_post_center_task=lambda t: began.append(t),
        get_logger=lambda: logger,
    )
    # While coasting at 0.14 m/s, must NOT begin turn even with fresh clearance & lidar
    ns['_advance_task'](state, 10.25)
    assert not began and not latched

    # Once decelerated <= 0.025 m/s, must hold stationary >= 0.6s AND receive post-settle sensors
    state.latest_horizontal_speed = 0.01
    state.latest_state_time = 10.5
    ns['_advance_task'](state, 10.5)  # marks settled_since = 10.5
    assert not began

    state.latest_state_time = 10.9
    ns['_advance_task'](state, 10.9)  # only 0.4s settled -> still waiting
    assert not began

    state.latest_state_time = 11.15
    state.latest_clearance_time = 10.4  # captured before settle -> rejected
    state.latest_lidar_time = 11.15
    ns['_advance_task'](state, 11.15)
    assert not began

    state.latest_clearance_time = 11.16  # fresh after settle -> begins turn!
    state.latest_lidar_time = 11.16
    state.latest_state_time = 11.20
    ns['_advance_task'](state, 11.20)
    assert began == [11.20] and not latched


def test_final_forward_closed_loop_and_interstage_settle_and_single_side_clearance():
    import ast, math
    from types import SimpleNamespace

    gateway_path = Path(__file__).resolve().parents[1] / 'go2_sport_task_gateway.py'
    tree = ast.parse(gateway_path.read_text(encoding='utf-8'))
    gw_cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'VisualFollowGateway')
    methods = {n.name: n for n in gw_cls.body if isinstance(n, ast.FunctionDef)}
    angle_delta = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'angle_delta')
    adaptive_fn = next(
        n for n in tree.body
        if isinstance(n, ast.FunctionDef) and n.name == 'compute_adaptive_final_forward_distance'
    )
    mod = ast.Module(
        body=[angle_delta, adaptive_fn, methods['_handle_packet'], methods['_advance_task']],
        type_ignores=[],
    )
    ns = dict(math=math, STANDDOWN_API_ID=1005)
    exec(compile(mod, str(gateway_path), 'exec'), ns)

    logger = SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None)

    # 1) Single-side valid clearance (left=None, right=0.51) still updates clearance
    latched = []
    pkt_node = SimpleNamespace(
        ALLOWED_STATES={'search', 'align', 'approach', 'approach_rgb_only', 'reacquire'},
        latched_reason=None,
        task_phase='waiting_arm_pick',
        args=SimpleNamespace(auto_piper_pick=True),
        latest_visible_clearance=(None, None),
        latest_clearance_time=None,
        latest_left_clearance_time=None,
        latest_right_clearance_time=None,
        latest_position=None,
        latest_yaw=None,
        publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        _latch_stop=lambda r: latched.append(r),
        get_logger=lambda: logger,
    )
    # Non-operator perception timeout during waiting_arm_pick MUST NOT latch stop!
    ns['_handle_packet'](pkt_node, {'stop_requested': True, 'stop_reason': 'perception_timeout:1.05s'}, 20.0)
    assert not latched
    # Operator quit MUST still latch stop immediately!
    ns['_handle_packet'](pkt_node, {'stop_requested': True, 'stop_reason': 'operator_quit'}, 20.1)
    assert latched == ['operator_quit']

    latched.clear()
    ns['_handle_packet'](
        pkt_node,
        {
            'stop_requested': False,
            'navigation_state': 'search',
            'visible_turn_clearance': {'left_m': None, 'right_m': 0.51},
        },
        21.0,
    )
    assert pkt_node.latest_visible_clearance == (0.0, 0.51)
    assert pkt_node.latest_clearance_time == 21.0
    assert pkt_node.latest_right_clearance_time == 21.0
    assert pkt_node.latest_left_clearance_time is None

    # 2) wait_final_forward_settle anchors start pose ONLY after base stops rotating
    moves = []
    ff_node = SimpleNamespace(
        args=SimpleNamespace(
            sport_state_max_age=1.0,
            post_center_forward_distance=0.20,
            post_center_forward_speed=0.08,
            post_center_forward_timeout=6.0,
            post_center_forward_max_cross_track=0.09,
            post_center_forward_max_yaw_drift_degrees=10.0,
            post_center_forward_cross_track_gain=0.6,
            post_center_forward_correction_max_lateral=0.03,
            post_center_forward_yaw_gain=0.8,
            post_center_forward_correction_max_yaw_rate=0.08,
        ),
        task_phase='wait_final_forward_settle',
        task_phase_started=10.0,
        stage_settle_since=None,
        latest_state_time=10.05,
        latest_position=(0.01, -0.02),
        latest_yaw=-0.05,
        latest_horizontal_speed=0.06,
        latest_heading_rate=-0.20,  # still rotating from align!
        final_forward_start_position=(0.0, 0.0),
        final_forward_start_yaw=0.0,
        final_forward_progress_m=0.0,
        final_forward_last_log=0.0,
        _publish_stop=lambda: None,
        _publish_move=lambda vx, vy, wz: moves.append((vx, vy, wz)),
        _latch_stop=lambda r: latched.append(r),
        get_logger=lambda: logger,
    )
    ns['_advance_task'](ff_node, 10.05)
    assert ff_node.task_phase == 'wait_final_forward_settle'

    # Settled stationary for >= 0.3s -> re-anchors at settled pose (0.02, -0.03, yaw=-0.06)
    ff_node.latest_horizontal_speed = 0.01
    ff_node.latest_heading_rate = 0.01
    ff_node.latest_position = (0.02, -0.03)
    ff_node.latest_yaw = -0.06
    ff_node.latest_state_time = 10.2
    ns['_advance_task'](ff_node, 10.2)
    ff_node.latest_state_time = 10.55
    ns['_advance_task'](ff_node, 10.55)
    assert ff_node.task_phase == 'final_forward'
    assert ff_node.final_forward_start_position == (0.02, -0.03)
    assert ff_node.final_forward_start_yaw == -0.06

    # 3) final_forward closed-loop actively opposes +0.051m cross-track & +3deg yaw error without false stop
    ff_node.final_forward_start_position = (0.0, 0.0)
    ff_node.final_forward_start_yaw = 0.0
    ff_node.latest_position = (0.08, 0.051)  # +5.1 cm left drift (previously failed at 0.050m!)
    ff_node.latest_yaw = math.radians(3.0)
    ns['_advance_task'](ff_node, 11.0)
    assert not latched
    vx, vy, wz = moves[-1]
    assert vx > 0.0
    assert vy < 0.0  # steers right to pull cross-track back to 0
    assert wz < 0.0  # steers clockwise to pull +3deg yaw error back to 0

    # 4) wait_post_turn_settle with skip_post_turn_staging enters lying_down directly
    postures = []
    pt_node = SimpleNamespace(
        args=SimpleNamespace(sport_state_max_age=1.0, skip_post_turn_staging=True),
        task_phase='wait_post_turn_settle',
        task_phase_started=20.0,
        stage_settle_since=None,
        side_turn_sign=-1.0,
        side_turn_start_yaw=0.0,
        latest_state_time=20.1,
        latest_position=(0.2, 0.0),
        latest_yaw=-math.pi / 2.0,
        latest_horizontal_speed=0.01,
        latest_heading_rate=0.01,
        _publish_stop=lambda: None,
        _publish_posture=lambda api: postures.append(api),
        _latch_stop=lambda r: latched.append(r),
        get_logger=lambda: logger,
    )
    ns['_advance_task'](pt_node, 20.1)
    assert pt_node.task_phase == 'wait_post_turn_settle'
    pt_node.latest_state_time = 20.55
    ns['_advance_task'](pt_node, 20.55)
    assert pt_node.task_phase == 'lying_down'
    assert postures == [1005, 1005, 1005]


def test_adaptive_final_forward_caps_and_skips_when_already_close():
    path = Path(__file__).resolve().parents[1] / 'go2_sport_task_gateway.py'
    source = ast.parse(path.read_text())
    fn_node = next(
        n for n in source.body
        if isinstance(n, ast.FunctionDef)
        and n.name == 'compute_adaptive_final_forward_distance'
    )
    gateway = next(
        n for n in source.body
        if isinstance(n, ast.ClassDef) and n.name == 'VisualFollowGateway'
    )
    advance = next(
        n for n in gateway.body
        if isinstance(n, ast.FunctionDef) and n.name == '_advance_task'
    )
    ns = {'math': math, 'STANDDOWN_API_ID': 1005}
    exec(compile(ast.Module(body=[fn_node, advance], type_ignores=[]), str(path), 'exec'), ns)
    calc = ns['compute_adaptive_final_forward_distance']

    # Recorded bowl brake-coast case: stopped at body_x=0.417m -> only advance 0.037m (not 0.20m)
    assert calc(0.20, 0.417, 0.38) == pytest.approx(0.037)
    # Far target: capped at configured 0.20m
    assert calc(0.20, 0.65, 0.38) == pytest.approx(0.20)
    # Already within or within 1cm of clearance: skip forward (0.0m)
    assert calc(0.20, 0.36, 0.38) == 0.0
    assert calc(0.20, 0.389, 0.38) == 0.0
    # Missing measurement or disabled clearance: keep configured distance
    assert calc(0.20, None, 0.38) == pytest.approx(0.20)
    assert calc(0.20, 0.30, 0.0) == pytest.approx(0.20)

    logger = SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)
    # State machine: body_x=0.36m skips final_forward directly into wait_turn_clearance
    close_node = SimpleNamespace(
        args=SimpleNamespace(
            sport_state_max_age=1.0,
            post_center_forward_distance=0.20,
            post_center_min_turn_clearance_x=0.38,
        ),
        task_phase='wait_final_forward_settle',
        task_phase_started=10.0,
        stage_settle_since=None,
        locked_visual_target_odom=(0.36, 0.0, 0.05),
        latest_state_time=10.1,
        latest_position=(0.0, 0.0),
        latest_yaw=0.0,
        latest_horizontal_speed=0.005,
        latest_heading_rate=0.005,
        _publish_stop=lambda: None,
        _latch_stop=lambda r: (_ for _ in ()).throw(AssertionError(r)),
        get_logger=lambda: logger,
    )
    ns['_advance_task'](close_node, 10.1)
    assert close_node.task_phase == 'wait_final_forward_settle'
    close_node.latest_state_time = 10.45
    ns['_advance_task'](close_node, 10.45)
    assert close_node.task_phase == 'wait_turn_clearance'
    assert close_node.final_forward_target_distance_m == 0.0

    # State machine: body_x=0.417m enters final_forward with capped target 0.037m
    mid_node = SimpleNamespace(**{**close_node.__dict__, 'task_phase': 'wait_final_forward_settle',
                                  'stage_settle_since': None, 'latest_state_time': 10.1,
                                  'locked_visual_target_odom': (0.417, 0.0, 0.05)})
    ns['_advance_task'](mid_node, 10.1)
    mid_node.latest_state_time = 10.45
    ns['_advance_task'](mid_node, 10.45)
    assert mid_node.task_phase == 'final_forward'
    assert mid_node.final_forward_target_distance_m == pytest.approx(0.037)





