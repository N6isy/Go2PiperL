"""D1 confirmDescent, first no-contact approach only (no enable/reset/grip)."""
import hashlib,json,math
from pathlib import Path

KIND='D1_CUBE_NONCONTACT_APPROACH'


def validate_geometry(plan,model):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from .geometry import unit
    if (plan.get('kind')!=KIND or plan.get('operation')!='APPROACH_ABOVE_CUBE'
        or plan.get('units')!='m_rad' or plan.get('gripper_operation') is not False
        or plan.get('speed_percent')!=1 or plan.get('hardware_execution') is not False):
        raise ValueError('bounded no-contact cube approach only')
    q=model.validate(plan['start_joints_rad']);goals=plan['command_joints_rad']
    if not 1<=len(goals)<=100 or plan['gripper_width_m']<.09:raise ValueError('bounded open-jaw path required')
    n=unit(plan['table']['normal']);top=np.asarray(plan['cube_top_base_m'],float)
    if top.shape!=(3,) or not np.isfinite(top).all() or n[2]<.99:raise ValueError('finite tabletop geometry required')
    start=model.fk(q);height=float((start[:3,3]-top)@n)
    if not .055<=height<=.15:raise ValueError('aligned hover start required')
    if np.linalg.norm(start[:3,3]-top-height*n)>.004:raise ValueError('run fresh FINETUNE first')
    previous=q;last_height=height;minimum=height
    for target in goals:
        target=model.validate(target)
        if np.max(np.abs(np.array(target)-previous))>math.radians(1)+1e-8:raise ValueError('joint discontinuity')
        for f in np.linspace(0,1,max(2,math.ceil(np.max(np.abs(np.array(target)-previous))/math.radians(.25))+1)):
            pose=model.fk(np.array(previous)+f*(np.array(target)-previous));h=float((pose[:3,3]-top)@n)
            delta=pose[:3,3]-start[:3,3]
            if (h<.04 or h>last_height+.001 or height-h>.085
                or np.linalg.norm(delta-(delta@n)*n)>.002
                or Rotation.from_matrix(start[:3,:3].T@pose[:3,:3]).magnitude()>math.radians(1)):
                raise ValueError('approach left no-contact Cartesian corridor')
            minimum=min(minimum,h);last_height=h
        previous=target
    if not .040<=last_height<=.060:raise ValueError('endpoint must remain40..60mm above cube')
    if np.max(np.abs(np.array(previous)-plan['goal_joints_rad']))>1e-9:raise ValueError('endpoint mismatch')
    if abs(minimum-plan['minimum_tcp_above_cube_m'])>.001:raise ValueError('clearance metadata mismatch')
    if plan.get('cube_envelope_radius_m',0)<.042 or plan.get('cube_envelope_height_m',0)<.065:
        raise ValueError('conservative no-contact object envelope required')
    return minimum


def verify_manifest(path,root,now):
    root=Path(root).resolve();path=Path(path).resolve();path.relative_to(root)
    hold=root/'config/cube_approach_incident_hold.json'
    if hold.exists() and json.loads(hold.read_text()).get('motion_suspended') is True:
        raise ValueError('cube approach motion suspended after observed droop; resolve stop/velocity investigation before new motion')
    plan=json.loads(path.read_text())
    if not 0<=now-plan['camera_stamp_s']<=300:raise ValueError('capture new scene before approach')
    for name,digest in plan['source_hashes'].items():
        f=(root/name).resolve();f.relative_to(root)
        if hashlib.sha256(f.read_bytes()).hexdigest()!=digest:raise ValueError('approach source changed: '+name)
    tcp=root/'config/tcp_nominal_stock.json'
    if plan['source_hashes'].get(str(tcp.relative_to(root)))!=hashlib.sha256(tcp.read_bytes()).hexdigest():raise ValueError('missing TCP binding')
    validate_contract(plan,root)
    check_path=Path(plan['command_path_collision_check']).resolve();check_path.relative_to(root)
    check=json.loads(check_path.read_text())
    if (check.get('valid') is not True or check.get('purpose')!='TABLETOP_HOVER_COMMANDS'
        or check.get('manifest_sha256')!=hashlib.sha256(path.read_bytes()).hexdigest()):raise ValueError('exact approach collision proof required')
    return plan


def validate_contract(plan,root):
    """SDK environment validation without numpy; exact source phase is pinned.

    Cartesian corridor validation runs in the planning environment before the
    independently checked command path is signed by its manifest hash.
    """
    if (plan.get('kind')!=KIND or plan.get('operation')!='APPROACH_ABOVE_CUBE'
        or plan.get('units')!='m_rad' or plan.get('speed_percent')!=1
        or plan.get('gripper_operation') is not False or plan.get('hardware_execution') is not False
        or not .09<=plan['gripper_width_m']<=.1
        or not .04<=plan['minimum_tcp_above_cube_m']<=.06):
        raise ValueError('bounded open-jaw no-contact contract required')
    path=plan['command_joints_rad'];previous=plan['start_joints_rad']
    if not 1<=len(path)<=100:raise ValueError('command budget')
    for q in [previous]+path:
        if len(q)!=6 or not all(isinstance(v,(float,int)) and math.isfinite(v) for v in q):raise ValueError('finite six-axis path required')
        if max(abs(a-b) for a,b in zip(q,previous))>math.radians(1)+1e-8:raise ValueError('joint discontinuity')
        previous=q
    if previous!=plan['goal_joints_rad']:raise ValueError('endpoint mismatch')
    root=Path(root).resolve();src=Path(plan['source_plan']).resolve();src.relative_to(root)
    if plan['source_hashes'].get(str(src.relative_to(root)))!=hashlib.sha256(src.read_bytes()).hexdigest():raise ValueError('phase source missing')
    proposal_path=Path(json.loads(src.read_text())['proposal']).resolve();proposal_path.relative_to(root)
    if plan['source_hashes'].get(str(proposal_path.relative_to(root)))!=hashlib.sha256(proposal_path.read_bytes()).hexdigest():raise ValueError('full proposal not bound')
    proposal=json.loads(proposal_path.read_text());phase=proposal['stages'][1]
    if (phase['phase']!='approach_clearance' or phase['command_joints_rad']!=path
        or proposal['start_joints_rad']!=plan['start_joints_rad']
        or not .04<=phase['achieved_tcp_clearance_m']<=.06):raise ValueError('commands differ from bounded D1 source phase')
