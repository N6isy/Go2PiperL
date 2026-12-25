"""Validate bounded no-contact stream commissioning evidence; no hardware I/O."""
import hashlib,json,math
from pathlib import Path

SOURCE_FILES=('piper_l_task/trajectory_stream.py','piper_l_task/bench_tabletop_hover.py',
    'piper_l_task/near_zero_feedback.py',
    'piper_l_task/incremental_agreement.py',
    'piper_l_task/bench_failure.py','piper_l_task/bench_home.py',
    'piper_l_task/velocity_monitor.py','piper_l_task/hold_evidence.py',
    'piper_l_task/feedback.py','piper_l_task/lifecycle.py',
    'config/tcp_nominal_stock.json','config/hand_eye_20261024.json')
SOURCE_FILES+=('piper_l_task/sdk_native_motion.py','piper_l_task/sdk_native_joint.py','piper_l_task/sdk_cartesian_guard.py')
SOURCE_FILES+=('piper_l_task/sdk_checked_waypoints.py',)


def verify_record(path,root,now,boot_id,*,qualification_only=False,speed_percent=1):
    record=json.loads(Path(path).read_text())
    if (record.get('kind')!='PIPER_L_SHORT_STREAM_COMMISSIONING_RECORD'
        or record.get('scope')!='supervised no-contact hover only'
        or record.get('full_grasp_authorized') is not False
        or record.get('boot_id')!=boot_id
        or not all(math.isfinite(record[k]) for k in ('created_wall_s','tested_wall_s'))
        or not math.isfinite(now) or not 0<=now-record['created_wall_s']
        or not 0<=now-record['tested_wall_s']
        or (not qualification_only and (now-record['created_wall_s']>1800 or now-record['tested_wall_s']>1800))):
        raise ValueError('short stream commissioning record expired or wrong scope')
    if record['firmware'].get('software_version')!='S-V1.9-1':raise ValueError('firmware changed')
    tested=record.get('tested_speed_percent',1)
    if speed_percent>tested:raise ValueError('requested speed has not passed a physical stream test')
    if record.get('speed_profile_version'):
        from .motion_speed import VERSION
        if record['speed_profile_version']!=VERSION or record.get('speed_profile_sha256')!=hashlib.sha256((Path(root)/'piper_l_task/motion_speed.py').read_bytes()).hexdigest():
            raise ValueError('speed profile changed after test')
    required=set(SOURCE_FILES)
    if set(record['source_hashes'])!=required:raise ValueError('incomplete software/calibration binding')
    for name,digest in record['source_hashes'].items():
        if hashlib.sha256((Path(root)/name).read_bytes()).hexdigest()!=digest:
            raise ValueError('stream software or calibration changed after test')
    for key in ('log','manifest'):
        if hashlib.sha256(Path(record[key+'_path']).read_bytes()).hexdigest()!=record[key+'_sha256']:
            raise ValueError('commissioning evidence changed')
    return record


def verify_for_session(path,root,now,boot_id,latch):
    if latch is None:return verify_record(path,root,now,boot_id)
    from .desktop_session import check_file
    state=check_file(latch,root,'tabletop-hover')
    if state['desktop_operator_session'].get('normal_cycle') is not True:
        return verify_record(path,root,now,boot_id)
    # The immutable same-boot successful short-path log qualifies this backend
    # version, never the present scene. Scene permission still expires30min;
    # every current path/start/camera check and fresh passive readiness remains.
    return verify_record(path,root,now,boot_id,qualification_only=True)
