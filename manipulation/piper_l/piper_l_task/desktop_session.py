"""Operator-owned, bounded desktop sessions; never clears the incident latch.

The console creates a separate file per attempt, not a persistent hardware
unlock. Existing path, feedback and first-contact/carry proof checks still run.
"""
import hashlib
import json
import math
import time
from pathlib import Path

TOKEN = 'ATTENDED_PIPER_L_DESKTOP'
STAGES = frozenset(('restart-prepare', 'restart-zero', 'restart-observe',
                    'tabletop-observe', 'tabletop-hover',
                    'protected-first-grasp', 'protected-carry-return'))


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def bindings(root):
    # Bind the orchestrator and all existing control/geometry gates. Historical
    # experiment grants are not reused and their timestamps are not refreshed.
    root = Path(root)
    paths = sorted((root/'piper_l_task').glob('*.py')) + sorted((root/'tools').glob('*.py'))
    paths += [root/'tools/run_bench_home.py', root/'tools/run_desktop_task.py',
              root/'config/tcp_nominal_stock.json', root/'config/hand_eye_20261024.json']
    paths += sorted((root/'config').glob('d1_object_profiles.json'))
    paths += sorted((root/'config').glob('fixed_carry.json'))
    paths += sorted((root/'config').glob('side_observation.json'))
    paths += sorted((root/'config').glob('initial_observation_scene.json'))
    paths += sorted((root/'config').glob('d1_model_profiles.json'))
    return {str(p.relative_to(root)): digest(p) for p in dict.fromkeys(paths)}


def create(root, output, *, confirmation, purpose):
    if confirmation != TOKEN or purpose not in ('recover', 'run','return-ready','speed-test'):
        raise ValueError('explicit attended desktop confirmation required')
    root, output = Path(root).resolve(), Path(output).resolve()
    output.relative_to(root/'output')
    path = root/'config'/('desktop_session_'+output.name+'.json')
    grant = dict(kind='PIPER_L_DESKTOP_OPERATOR_SESSION', confirmation=confirmation,
                 purpose=purpose, normal_cycle=purpose in ('run','return-ready'), created_wall_s=time.time(), maximum_lifetime_s=1800,
                 boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                 output=str(output.relative_to(root)), source_sha256=bindings(root))
    state = dict(all_bench_motion_suspended=True, protected_descent_motion_suspended=True,
                 desktop_operator_session=grant)
    with path.open('x') as f:
        json.dump(state, f, indent=2)
    return path


def check_file(path, root, stage, *, now=None, boot_id=None):
    root, path = Path(root).resolve(), Path(path).resolve()
    if path.parent != root/'config' or not path.name.startswith('desktop_session_'):
        raise ValueError('desktop session must be a separate local config file')
    state = json.loads(path.read_text())
    s = state.get('desktop_operator_session', {})
    now = time.time() if now is None else now
    boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip() if boot_id is None else boot_id
    age = now-s.get('created_wall_s', 0)
    if (s.get('kind') != 'PIPER_L_DESKTOP_OPERATOR_SESSION' or s.get('confirmation') != TOKEN
            or s.get('purpose') not in ('recover', 'run','return-ready','speed-test') or s.get('boot_id') != boot_id
            or not math.isfinite(age) or not 0 <= age <= 1800
            or s.get('maximum_lifetime_s') != 1800):
        raise ValueError('desktop session expired or changed boot; no automatic retry')
    out = (root/s['output']).resolve()
    out.relative_to(root/'output')
    if (out/'session_finished.json').exists():
        raise ValueError('desktop attempt already finished; create a new attempt')
    allowed = (STAGES & {'restart-prepare', 'restart-zero', 'restart-observe'}
               if s['purpose'] == 'recover' else {'tabletop-hover','tabletop-observe'} if s['purpose']=='speed-test' else {'tabletop-hover'} if s['purpose']=='return-ready'
               else STAGES-{'restart-prepare', 'restart-zero', 'restart-observe'})
    if stage not in allowed:
        raise ValueError('stage outside operator session scope')
    if s.get('source_sha256') != bindings(root):
        raise ValueError('desktop code/calibration changed after confirmation')
    return state


def add_first_contact(path, root, stop_log, *, normal=False):
    from .first_contact_session import CONTROL_FILES, hold_snapshot
    root, stop_log = Path(root).resolve(), Path(stop_log).resolve()
    state = check_file(path, root, 'protected-first-grasp')
    if state.get('supervised_first_contact_session'):
        raise ValueError('first-contact grant already issued; no retry')
    if normal:
        from .normal_grasp import ready_snapshot
        ready_snapshot(stop_log,time.time())
    else:hold_snapshot(stop_log, time.time())
    output = root/state['desktop_operator_session']['output']
    state['supervised_first_contact_session'] = dict(operator_confirmed=True,
        scope='first_contact_no_lift_no_release', confirmed_wall_s=time.time(),
        readiness_kind='normal_passive_hold' if normal else 'moving_injection_commissioning',
        boot_id=state['desktop_operator_session']['boot_id'],
        stop_test_log=str(stop_log.relative_to(root)), stop_test_sha256=digest(stop_log),
        consumed_marker=str((output/'first_contact_consumed.json').relative_to(root)),
        control_sha256={name:digest(root/name) for name in CONTROL_FILES})
    Path(path).write_text(json.dumps(state, indent=2)+'\n')


def add_carry(path, root, contact_log, *, physical_confirmation=None, visual_reference=None,
              carry_only=False, bowl_mechanical_retention=False):
    from .carry_session import CONTROL_FILES
    if visual_reference is None and not bowl_mechanical_retention and physical_confirmation != '已夹住且未抵桌':
        raise ValueError('physical contact cannot be inferred from jaw flags alone')
    root, contact_log = Path(root).resolve(), Path(contact_log).resolve()
    state = check_file(path, root, 'protected-carry-return')
    if state.get('supervised_carry_return_session'):
        raise ValueError('carry grant already issued; no retry')
    output = root/state['desktop_operator_session']['output']
    if bowl_mechanical_retention:
        from .normal_grasp import bowl_contact_evidence
        if not carry_only or visual_reference is not None or physical_confirmation is not None or contact_log!=output/'contact_execute.jsonl':
            raise ValueError('mechanical bowl carry requires this task’s fresh contact and carry-held mode')
        bowl_contact_evidence(contact_log,root,time.time())
    if visual_reference:
        from .normal_grasp import contact_evidence
        contact_evidence(contact_log,visual_reference,root,time.time())
    grant=dict(operator_confirmed=True,
        physical_contact_confirmed=visual_reference is None and not bowl_mechanical_retention, scope='held_cube_carry_hold' if carry_only else 'held_cube_carry_return_release',
        confirmed_wall_s=time.time(), boot_id=state['desktop_operator_session']['boot_id'],
        contact_log=str(contact_log.relative_to(root)), contact_log_sha256=digest(contact_log),
        consumed_marker=str((output/'carry_consumed.json').relative_to(root)),
        control_sha256={name:digest(root/name) for name in CONTROL_FILES})
    if visual_reference:
        ref=Path(visual_reference).resolve();ref.relative_to(root)
        grant.update(automatic_contact=True,visual_reference=str(ref.relative_to(root)),visual_reference_sha256=digest(ref),
                     object_follow_check_required_before_carry=True)
    if bowl_mechanical_retention:
        grant['bowl_mechanical_retention']=True
    state['supervised_carry_return_session']=grant
    Path(path).write_text(json.dumps(state, indent=2)+'\n')
