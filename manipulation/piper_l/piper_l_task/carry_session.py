"""Bound and authorize one operator-requested loaded CARRY-return continuation."""
import hashlib,json,math,time
from pathlib import Path
from .lifecycle import bounded

CONTROL_FILES=('piper_l_task/bench_carry_return.py','piper_l_task/carry_session.py',
    'piper_l_task/velocity_monitor.py','piper_l_task/hold_evidence.py','piper_l_task/bench_home.py',
    'piper_l_task/trajectory_stream.py','piper_l_task/bench_failure.py',
    'piper_l_task/speed_stop_review.py','piper_l_task/near_zero_feedback.py',
    'piper_l_task/cube_gripper.py','piper_l_task/motion_latch.py','tools/run_bench_home.py',
    'piper_l_task/normal_grasp.py','piper_l_task/payload_follow.py','tools/check_payload_follow.py')
CONTROL_FILES+=('piper_l_task/held_revalidation.py','tools/capture_held_contact.py')
CONTROL_FILES+=('piper_l_task/d1_perception.py','piper_l_task/d1_held_color.py','config/d1_model_profiles.json')
CONTROL_FILES+=('piper_l_task/execution_handoff.py',)
CONTROL_FILES+=('piper_l_task/sdk_native_motion.py','piper_l_task/sdk_native_joint.py','piper_l_task/sdk_cartesian_guard.py')

def session(state,root,now):
    root=Path(root).resolve();s=state.get('supervised_carry_return_session',{})
    automatic=s.get('automatic_contact') is True
    bowl_mechanical=s.get('bowl_mechanical_retention') is True
    if (s.get('operator_confirmed') is not True
            or not (s.get('physical_contact_confirmed') is True or automatic or bowl_mechanical)
            or s.get('scope') not in ('held_cube_carry_return_release','held_cube_carry_hold')
            or s.get('boot_id')!=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            or not 0<=now-s.get('confirmed_wall_s',0)<=1800):raise ValueError('current explicit loaded return session required')
    if set(s.get('control_sha256',{}))!=set(CONTROL_FILES):raise ValueError('incomplete carry control binding')
    for name,digest in s['control_sha256'].items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:raise ValueError('carry control changed')
    proof=(root/s['contact_log']).resolve();proof.relative_to(root)
    if hashlib.sha256(proof.read_bytes()).hexdigest()!=s['contact_log_sha256']:raise ValueError('contact evidence changed')
    if bowl_mechanical:
        from .normal_grasp import bowl_contact_evidence
        output=(root/state.get('desktop_operator_session',{}).get('output','')).resolve()
        if (s['scope']!='held_cube_carry_hold' or automatic or s.get('physical_contact_confirmed') is not False
                or proof!=output/'contact_execute.jsonl'):
            raise ValueError('invalid scope for mechanical bowl carry')
        bowl_contact_evidence(proof,root,now)
    if automatic:
        from .normal_grasp import contact_evidence
        ref=(root/s['visual_reference']).resolve();ref.relative_to(root)
        if (s.get('object_follow_check_required_before_carry') is not True
                or hashlib.sha256(ref.read_bytes()).hexdigest()!=s['visual_reference_sha256']):
            raise ValueError('automatic payload visual gate missing or changed')
        contact_evidence(proof,ref,root,now)
    marker=(root/s['consumed_marker']).resolve();marker.relative_to(root)
    if marker.exists():raise ValueError('carry attempt consumed; no automatic retry')
    return s

def mechanical_target_matches(p):
    # yellow_cube geometry (cube_grasp.cube_from_report) carries no class_name;
    # every other consumer treats a missing class_name as yellow_cube.
    target=p.get('target_class')
    return (target in ('bowl','yellow_cube','zucchini')
            and p.get('cube',{}).get('class_name','yellow_cube')==target)

def verify(proposal,collision,camera,contact_log,root,now,*,latch_path=None):
    root=Path(root).resolve();state=json.loads((Path(latch_path) if latch_path is not None else root/'config/cube_approach_incident_hold.json').read_text())
    grant=session(state,root,now);paths=[Path(x).resolve() for x in (proposal,collision,camera,contact_log)]
    for p in paths:p.relative_to(root)
    p,c,cam=[json.loads(x.read_text()) for x in paths[:3]]
    phases=('lift','carry') if grant['scope']=='held_cube_carry_hold' else ('lift','carry','return_to_lift','replace','open_release','retreat')
    if grant.get('bowl_mechanical_retention') is True and not mechanical_target_matches(p):
        raise ValueError('mechanical carry grant requires matching target geometry')
    if (p.get('kind')!='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL' or p.get('schema_version')!=3
            or p.get('hypothetical_precontact_only') is True
            or p.get('recorded_replay') is not False or p.get('hardware_execution_permitted') is not False
            or tuple(s['phase'] for s in p['stages'])!=phases
            or (p.get('task_mode')=='carry-held')!=(grant['scope']=='held_cube_carry_hold')
            or not 0<=now-p['state_stamp_s']<=900):
        raise ValueError('current held-state CARRY-return proposal required')
    for name,digest in p['source_files_sha256'].items():
        source=(root/name).resolve();source.relative_to(root)
        if hashlib.sha256(source.read_bytes()).hexdigest()!=digest:raise ValueError('carry geometry source changed: '+name)
    if p.get('source_object_report'):
        report=(root/p['source_object_report']).resolve();report.relative_to(root)
        if p['source_files_sha256'].get(str(report.relative_to(root)))!=hashlib.sha256(report.read_bytes()).hexdigest():
            raise ValueError('unbound carry object report')
        scene=json.loads(report.read_text())
        if scene.get('diagnostic_only'):raise ValueError('fixed-table diagnostic cannot authorize carrying')
        if scene.get('support_plane_policy')=='LIVE_RGBD':
            from .sensor_gate import require_report
            require_report(scene,root)
    if (c.get('purpose')!='FULL_GRASP_PHASE_AWARE_OFFLINE_SCREENING' or not c.get('model_screening_completed')
            or c.get('proposal_sha256')!=hashlib.sha256(paths[0].read_bytes()).hexdigest()
            or c.get('camera_profile_sha256')!=hashlib.sha256(paths[2].read_bytes()).hexdigest()
            or len(c.get('stages',[]))!=len(phases) or any(s.get('geometry_check')!='PASS' or s['invalid_states'] for s in c['stages'])
            or not cam.get('boxes') or not cam.get('meshes')):raise ValueError('all loaded, support, release and retreat checks required')
    if paths[3]!=(root/grant['contact_log']).resolve():raise ValueError('different held-object contact proof')
    rows=[json.loads(line) for line in paths[3].read_text().splitlines()]
    if any(r.get('phase')=='FAILED_NO_AUTOMATIC_RETRY' or r.get('phase','').startswith('FAULT_STOP') for r in rows):
        raise ValueError('faulted grasp cannot be carried')
    from .held_revalidation import contact_and_pose
    held,position=contact_and_pose(paths[3],root,now)
    if abs(held['width_m']-p['initial_gripper_width_m'])>.004:
        raise ValueError('same held object required')
    q=bounded(p['start_joints_rad']);original=q;count=0
    if max(abs(a-b) for a,b in zip(q,position['joints']))>math.radians(2.0):raise ValueError('held start differs from contact pose')
    for s in p['stages']:
        if s['phase']=='open_release':
            if (s['type']!='GRIPPER_PROPOSAL' or not .09<=s['target_width_m']<=.1
                    or max(abs(a-b) for a,b in zip(q,original))>1e-8):raise ValueError('release only after original placement')
            continue
        if s['type']!='ARM_JOINT_PROPOSAL' or max(abs(a-b) for a,b in zip(q,s['from_joints_rad']))>1e-8:
            raise ValueError('carry phase chain mismatch')
        points=s['command_joints_rad']
        if not isinstance(points,list) or not points:raise ValueError('empty carry segment')
        for goal in points:
            goal=bounded(goal)
            if max(abs(a-b) for a,b in zip(goal,q))>math.radians(1)+1e-8:raise ValueError('carry path discontinuity')
            q=goal;count+=1
        if max(abs(a-b) for a,b in zip(q,s['goal_joints_rad']))>1e-8:raise ValueError('carry endpoint mismatch')
    if count!=p['command_count'] or count<1:raise ValueError('carry total command count mismatch')
    return p

def consume(latch_path):
    path=Path(latch_path);root=path.resolve().parents[1];s=session(json.loads(path.read_text()),root,time.time())
    with (root/s['consumed_marker']).open('x') as f:json.dump(dict(scope=s['scope'],started_wall_s=time.time()),f)
