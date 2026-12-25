"""Evidence checks for a normal automatic cycle, without injected faults."""
import hashlib,json,math
from pathlib import Path


def ready_snapshot(log,now):
    path=Path(log);rows=[json.loads(s) for s in path.read_text().splitlines()]
    passed=[r['data'] for r in rows if r.get('phase')=='NORMAL_PASSIVE_GRASP_READINESS_VERIFIED']
    if (len(passed)!=1 or not 0<=now-path.stat().st_mtime<=120
            or any('FAIL' in r.get('phase','') for r in rows)):
        raise ValueError('fresh normal passive readiness proof required')
    p=passed[0]
    samples=[r for r in rows if r.get('phase')=='normal_readiness_sample']
    if len(samples)<20 or samples[-1]['monotonic']-samples[0]['monotonic']<.5:
        raise ValueError('actual passive hold sample history required')
    from .hold_evidence import HoldEvidence
    from .lifecycle import Snapshot
    evidence=HoldEvidence(Snapshot(**samples[0]['data']),goal=samples[0]['data']['joints'],adaptive_velocity=True);last=-math.inf
    for r in samples:
        stamp=r['monotonic'];s=Snapshot(**r['data']);g=r['gripper']
        if (not math.isfinite(stamp) or stamp<=last or len(s.source_times)!=16
            or any(not -1e-6<=stamp-t<=.3 for t in s.source_times)
            or len(g)!=4 or g[0]!='width' or g[3]!=64 or not .09<=g[1]<=.1
            or not math.isfinite(g[2]) or abs(g[2])>1.5 or not 0<=stamp-r['gripper_stamp']<=.3):
            raise ValueError('fresh arm/jaw hold history required')
        speed_ready=evidence.check(s,stamp);last=stamp
    if not speed_ready:raise ValueError('readiness ends with unclassified velocity sample')
    if p['snapshot']!=samples[-1]['data']:raise ValueError('readiness final state differs from measured sample history')
    if (p.get('CAN_transmit') is not False or p.get('duration_s',0)<.5 or p.get('samples',0)<20
        or p.get('boot_id')!=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        or not 0<=now-p['wall_s']<=120):raise ValueError('invalid passive readiness scope')
    s=p['snapshot']
    if (s.get('enabled')!=[True]*6 or (s.get('ctrl_mode'),s.get('arm_status'),s.get('motion_mode'))!=(1,0,1)
        or s.get('joint_fault') or s.get('driver_fault') or len(s.get('joints',[]))!=6
        or not all(math.isfinite(x) for x in s['joints'])):raise ValueError('normal readiness arm state invalid')
    if (any(len(s.get(k,[]))!=6 or not all(math.isfinite(x) for x in s[k]) for k in ('motors','velocities'))):
        raise ValueError('normal readiness encoder/speed evidence invalid')
    return s


def contact_evidence(log,reference,root,now):
    root=Path(root).resolve();log=Path(log).resolve();ref=Path(reference).resolve()
    for path in (log,ref):path.relative_to(root)
    rows=[json.loads(s) for s in log.read_text().splitlines()]
    if any('FAIL' in r.get('phase','') or r.get('phase','').startswith('FAULT_STOP') for r in rows):
        raise ValueError('failed contact is not automatic carry evidence')
    from .held_revalidation import contact_and_pose
    c,pose=contact_and_pose(log,root,now);v=json.loads(ref.read_text())
    target=v.get('rgb_target_class')
    minimum_width,maximum_width=.03,.08
    if target in ('zucchini','bowl'):
        from .object_profiles import profiles
        fixed=profiles(root)[target]
        minimum_width=fixed['gripper_contact_min_width_m']
        maximum_width=fixed['gripper_contact_max_width_m']
    if (c.get('contact_candidate') is not True or c.get('flags')!=64
        or not minimum_width<=c['width_m']<=maximum_width or not .05<=abs(c['reported_force_n'])<=1.5
        or v.get('kind')!='AUTOMATIC_HELD_CUBE_RGB_REFERENCE' or v.get('hardware_control_sent') is not False
        or v.get('recorded_replay') is not False
        or v.get('rgb_target_verified') is not True or v.get('rgb_target_class') not in ('yellow_cube','bowl','zucchini')
        or c.get('target_class','yellow_cube')!=v.get('rgb_target_class')
        or v.get('contact_log_sha256')!=hashlib.sha256(log.read_bytes()).hexdigest()
        or not 0<=now-v['created_wall_s']<=900
        or max(abs(a-b) for a,b in zip(pose['joints'],v['joints_rad']))>math.radians(.15)):
        raise ValueError('automatic contact/reference not verified')
    from .payload_follow import box
    box(v['bbox'])
    return v


def bowl_contact_evidence(log,root,now):
    """Require completed fresh clamp evidence for mechanical carry-held route (all 3 classes)."""
    from .held_revalidation import contact_and_pose
    from .object_profiles import profiles
    log=Path(log).resolve();log.relative_to(Path(root).resolve())
    rows=[json.loads(line) for line in log.read_text().splitlines()]
    completed=[r for r in rows if r.get('phase')=='FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET'
               and r.get('data',{}).get('stage')=='protected-first-grasp']
    if len(completed)!=1 or not 0<=now-log.stat().st_mtime<=900:
        raise ValueError('fresh stabilized contact required')
    c,_=contact_and_pose(log,root,now)
    target=c.get('target_class','yellow_cube')
    if target not in ('bowl','yellow_cube','zucchini'):
        raise ValueError('unsupported target class for mechanical retention')
    if target=='bowl' and not any(r.get('phase')=='BOWL_CLOSURE_POSITION_SETTLED' for r in rows):
        raise ValueError('fresh stabilized bowl contact required')
    if target=='bowl':
        bounds=profiles(root)['bowl']
        lo,hi=bounds['gripper_contact_min_width_m'],max(bounds['gripper_contact_max_width_m'],.028)
    elif target=='zucchini':
        lo,hi=.007,.062
    else:
        lo,hi=.025,.085
    if (c.get('contact_candidate') is not True
            or c.get('lift_executed') is not False or c.get('flags')!=64
            or not lo<=c['width_m']<=hi
            or not .02<=abs(c['reported_force_n'])<=2.2):
        raise ValueError('invalid clamp width or force for '+target)
