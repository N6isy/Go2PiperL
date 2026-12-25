"""Fresh passive held-object evidence after a contact-width-only timeout.

Never edits the original failure or claims a new descent/closure was executed.
No hardware imports. All subsequent carry paths still need fresh collision proof.
"""
import hashlib,json,math,time
from pathlib import Path
from .hold_evidence import HoldEvidence
from .lifecycle import Snapshot,bounded


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source(task,root,now,boot_id):
    root=Path(root).resolve();task=Path(task).resolve();task.relative_to(root/'output')
    if any((task/n).exists() for n in ('carry_execute.jsonl','result.json')):
        raise ValueError('held revalidation only before lift/release')
    grant=json.loads((root/'config'/('desktop_session_'+task.name+'.json')).read_text())['desktop_operator_session']
    if grant.get('boot_id')!=boot_id or not 0<=now-grant['created_wall_s']<=1800:
        raise ValueError('same-boot contact attempt within30min required')
    log=task/'contact_execute.jsonl';rows=[json.loads(l) for l in log.open()]
    failures=[r for r in rows if r.get('phase')=='FAILED_NO_AUTOMATIC_RETRY']
    if (len(failures)!=1 or failures[0]['data']!="TimeoutError('jaw endpoint/contact not verified; no lift or retry')"
            or any(r.get('phase','').startswith('FAULT_STOP') for r in rows)
            or not any(r.get('phase')=='TIMEOUT_STATIONARY_POSITION_HOLD_VERIFIED_NO_DAMPING' for r in rows)):
        raise ValueError('only isolated jaw-contact timeout with verified arm hold is resumable')
    poses=[r['data'] for r in rows if r.get('phase')=='PROTECTED_CONTINUOUS_DESCENT_HELD']
    if len(poses)!=1:raise ValueError('actual completed descent evidence required')
    descent_index=next(i for i,r in enumerate(rows) if r.get('phase')=='PROTECTED_CONTINUOUS_DESCENT_HELD')
    prop=task/'contact_proposal.json';p=json.loads(prop.read_text())
    target=p.get('target_class')
    close=.048 if target=='yellow_cube' else .006 if target=='zucchini' else 0. if target=='bowl' else None
    if close is None or p.get('grasp_parameters',{}).get('close_target_m')!=close:
        raise ValueError('known fixed-aperture three-class contact only')
    jaws=[r['data'].get('args') for r in rows[descent_index+1:] if r.get('phase')=='command'
          and r['data'].get('api')=='move_gripper_m']
    if len(jaws)!=1 or not isinstance(jaws[0],dict) or jaws[0].get('value')!=close or jaws[0].get('force')!=1.:
        raise ValueError('one original fixed-aperture/1N close after descent, no release/reclose required')
    report=Path(p['source_object_report']).resolve();report.relative_to(root)
    if p['source_files_sha256'].get(str(report.relative_to(root)))!=sha(report):
        raise ValueError('original object report changed')
    context=json.loads((task/'task_context.json').read_text());camera=Path(context['camera_profile']).resolve();camera.relative_to(root)
    return dict(task=task,log=log,proposal=prop,report=report,camera=camera,pose=poses[0],target_class=target,
        bindings={str(f.relative_to(root)):sha(f) for f in (log,prop,report,camera)})


def check_sample(snapshot,gripper,gripper_stamp,stamp,origin,hold,*,target_class='yellow_cube'):
    if (any(len(v)!=6 for v in (snapshot.joints,snapshot.motors,snapshot.velocities,snapshot.enabled))
        or snapshot.teach_status!=0 or len(snapshot.source_times)!=16 or any(not -1e-6<=stamp-t<=.3 for t in snapshot.source_times)
        or max(abs(a-b) for a,b in zip(snapshot.joints+snapshot.motors,tuple(origin['joints'])+tuple(origin['motors'])))>math.radians(.15)):
        raise ValueError('current held pose changed from completed descent; do not continue')
    ready=hold.check(snapshot,stamp)
    mode,width,force,flags=gripper
    lo,hi=.0485,math.sqrt(2)*.05+.003
    if target_class in ('zucchini','bowl'):
        from .object_profiles import profiles
        fixed=profiles()[target_class];lo=fixed['gripper_contact_min_width_m'];hi=fixed['gripper_contact_max_width_m']
    elif target_class!='yellow_cube':raise ValueError('unsupported passive contact class')
    if (mode!='width' or flags!=64 or not lo<=width<=hi
        or not math.isfinite(force) or not .05<=abs(force)<=1.5 or not 0<=stamp-gripper_stamp<=.3):
        raise ValueError('fresh stable enabled class-specific contact feedback required')
    return ready


def read_receipt(path,root,now):
    rows=[json.loads(l) for l in Path(path).open()]
    receipts=[r['data'] for r in rows if r.get('phase')=='CURRENT_HELD_CONTACT_REVALIDATED_NO_CONTROL']
    if len(receipts)!=1:raise ValueError('unique passive held-contact receipt required')
    proof=receipts[0]
    if (proof.get('hardware_control_sent') is not False or not 0<=now-proof['created_wall_s']<=120
        or any('FAIL' in r.get('phase','') for r in rows)):
        raise ValueError('fresh passive held-contact receipt required')
    src=source(Path(root)/proof['source_task'],root,now,Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    if src['bindings']!=proof['source_sha256']:raise ValueError('source contact evidence changed')
    samples=[r for r in rows if r.get('phase')=='held_contact_sample']
    if len(samples)<20 or samples[-1]['monotonic']-samples[0]['monotonic']<.5:
        raise ValueError('at least0.5s new physical feedback required')
    hold=HoldEvidence(Snapshot(**samples[0]['data']),goal=samples[0]['data']['joints'],adaptive_velocity=True)
    last=-math.inf;width_anchor=samples[0]['gripper'][1]
    for r in samples:
        if r['monotonic']<=last:raise ValueError('passive receipt time order')
        ready=check_sample(Snapshot(**r['data']),r['gripper'],r['gripper_stamp'],r['monotonic'],src['pose'],hold,target_class=src['target_class'])
        if abs(r['gripper'][1]-width_anchor)>.0005:raise ValueError('passive contact width not stable')
        last=r['monotonic']
    final=samples[-1]
    if not ready or final['data']!=proof['snapshot']:raise ValueError('passive held final state not verified')
    c=dict(contact_candidate=True,width_m=final['gripper'][1],reported_force_n=final['gripper'][2],
           flags=final['gripper'][3],target_class=src['target_class'],object_lift_verified=False)
    return c,final['data']


def contact_and_pose(path,root,now):
    rows=[json.loads(l) for l in Path(path).open()]
    if any(r.get('phase')=='CURRENT_HELD_CONTACT_REVALIDATED_NO_CONTROL' for r in rows):
        return read_receipt(path,root,now)
    if any('FAILED' in r.get('phase','') or r.get('phase','').startswith('FAULT_STOP') for r in rows):
        raise ValueError('failed contact cannot authorize lift')
    contacts=[r['data'] for r in rows if r.get('phase')=='PROTECTED_GRIP_CONTACT_HELD_NO_LIFT']
    poses=[r['data'] for r in rows if r.get('phase')=='PROTECTED_CONTINUOUS_DESCENT_HELD']
    if len(contacts)!=1 or len(poses)!=1:raise ValueError('unique contact and descent required')
    if contacts[0].get('target_class')=='bowl':
        post_close=[i for i,r in enumerate(rows) if r.get('phase')=='BOWL_POST_CLOSE_HOLD_POSE']
        if post_close:
            contact_index=next(i for i,r in enumerate(rows) if r.get('phase')=='PROTECTED_GRIP_CONTACT_HELD_NO_LIFT')
            descent_index=next(i for i,r in enumerate(rows) if r.get('phase')=='PROTECTED_CONTINUOUS_DESCENT_HELD')
            if len(post_close)!=1 or not descent_index<post_close[0]<contact_index:
                raise ValueError('invalid bowl post-close hold evidence order')
            pose=rows[post_close[0]]['data']
            if (pose.get('enabled')!=[True]*6 or (pose.get('ctrl_mode'),pose.get('arm_status'),pose.get('motion_mode'))!=(1,0,1)
                    or pose.get('driver_fault') is not False or pose.get('joint_fault') is not False):
                raise ValueError('invalid bowl post-close hold status')
            bounded(pose['joints'])
            return contacts[0],pose
    return contacts[0],poses[0]
