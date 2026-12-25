"""One-shot, operator-authorized first contact after a measured hold-stop test.

Does not clear the general incident latch or authorize lift/release/recovery.
"""
import hashlib,json,time
from pathlib import Path

CONTROL_FILES=('piper_l_task/trajectory_stream.py','piper_l_task/bench_tabletop_hover.py',
    'piper_l_task/velocity_monitor.py','piper_l_task/hold_evidence.py','piper_l_task/bench_home.py',
    'piper_l_task/bench_tabletop_descent.py','piper_l_task/bench_failure.py',
    'piper_l_task/speed_stop_review.py','piper_l_task/bench_protected_grasp.py',
    'piper_l_task/cube_gripper.py','piper_l_task/near_zero_feedback.py',
    'piper_l_task/protected_grasp.py','piper_l_task/first_contact_session.py',
    'piper_l_task/motion_latch.py','tools/run_bench_home.py',
    'piper_l_task/normal_grasp.py','tools/capture_grasp_ready.py')
CONTROL_FILES+=('piper_l_task/execution_handoff.py',)
CONTROL_FILES+=('piper_l_task/sdk_native_motion.py','piper_l_task/sdk_native_joint.py','piper_l_task/sdk_cartesian_guard.py')


def hold_snapshot(log,now):
    path=Path(log)
    if not 0<=now-path.stat().st_mtime<=1800:raise ValueError('stop-hold proof expired')
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    phases={r.get('phase') for r in rows}
    if ('MOVING_J5_INJECTION_STOP_HELD_NOT_REAL_OVERSPEED_CERTIFIED' not in phases
            or any('FAILED' in p or p.startswith('FAULT_STOP') for p in phases if p)
            or 'J5_INJECTION_INCONCLUSIVE_NORMAL_POSITION_HOLD_VERIFIED' in phases):
        raise ValueError('successful moving stop-hold verification required')
    for r in rows:
        if r.get('phase')=='can_rx':continue
        if r.get('kind')=='can_rx' and r.get('id')=='150' and r.get('data','').startswith('01'):
            raise ValueError('damped stop in hold proof')
    passed=[r['data'] for r in rows if r.get('phase')=='SPEED_FAULT_POSITION_HOLD_VERIFIED_TASK_STOPPED']
    if len(passed)!=1:raise ValueError('unique measured stop-hold snapshot required')
    s=passed[0]
    if (s.get('enabled')!=[True]*6 or (s.get('ctrl_mode'),s.get('arm_status'),s.get('motion_mode'))!=(1,0,1)
            or s.get('driver_fault') or s.get('joint_fault')):raise ValueError('hold proof not healthy enabled CAN/J')
    return s


def verify(state,root,now):
    root=Path(root).resolve();p=state.get('supervised_first_contact_session',{})
    if (p.get('operator_confirmed') is not True or p.get('scope')!='first_contact_no_lift_no_release'
            or not 0<=now-p.get('confirmed_wall_s',0)<=1800
            or p.get('boot_id')!=Path('/proc/sys/kernel/random/boot_id').read_text().strip()):
        raise ValueError('fresh explicit first-contact session required')
    if set(p.get('control_sha256',{}))!=set(CONTROL_FILES):raise ValueError('incomplete first-contact control binding')
    for name,digest in p['control_sha256'].items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:raise ValueError('first-contact code changed')
    log=(root/p['stop_test_log']).resolve();log.relative_to(root)
    if hashlib.sha256(log.read_bytes()).hexdigest()!=p['stop_test_sha256']:raise ValueError('stop test evidence changed')
    if p.get('readiness_kind')=='normal_passive_hold':
        from .normal_grasp import ready_snapshot
        ready_snapshot(log,now)
    else:hold_snapshot(log,now)
    consumed=(root/p['consumed_marker']).resolve();consumed.relative_to(root)
    if consumed.exists():raise ValueError('first-contact attempt already consumed; no automatic retry')
    return p


def consume(latch_path):
    path=Path(latch_path);root=path.resolve().parents[1]
    state=json.loads(path.read_text());session=verify(state,root,time.time())
    with (root/session['consumed_marker']).open('x') as f:
        json.dump(dict(scope=session['scope'],started_wall_s=time.time()),f)
