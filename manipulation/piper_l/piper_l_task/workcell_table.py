"""Bounded fixed-workcell reference, rechecked against live depth each task.

Uses an immutable independently ruler-checked calibration, not a fabricated
fresh manual measurement. Keeps the original 65mm/5deg spatial domain. The
one-hour operator-session expiry is not a geometry property: live agreement
and unchanged calibration replace it for this explicitly configured workcell.
"""
import hashlib,json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def derive(source,root):
    from .height_calibration import read_profile
    root=Path(root).resolve();source=Path(source).resolve();source.relative_to(root)
    p=read_profile(source,root);r=p['session_table_reference']
    if (r.get('kind')!='MEASURED_LOCAL_TABLE_REFERENCE' or r.get('physical_full_pose_verified') is not False
        or r.get('hardware_execution_permitted') is not False or len(r.get('source_observations',[]))!=2
        or not .1<=r.get('measured_vertical_height_m',0)<=.25
        or max(abs(x-r['measured_vertical_height_m']) for x in r['predicted_vertical_heights_m'])>.003):
        raise ValueError('independently measured local calibration required')
    reference=dict(kind='FIXED_WORKCELL_TABLE_WITH_LIVE_RECHECK',normal=r['normal'],offset_m=r['offset_m'],
        reference_tcp_pose=r['reference_tcp_pose'],maximum_horizontal_shift_m=r['maximum_horizontal_shift_m'],
        maximum_orientation_change_deg=r['maximum_orientation_change_deg'],
        source_manual_profile=str(source.relative_to(root)),source_manual_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        physical_full_pose_verified=False,hardware_execution_permitted=False,
        assumption='base/table/camera mount fixed; local geometry only, live surrounding table agreement mandatory')
    p.pop('session_table_reference');p['workcell_table_reference']=reference
    p['source_sha256'][str(source.relative_to(root))]=reference['source_manual_sha256']
    own=Path(__file__).resolve();p['source_sha256'][str(own.relative_to(root))]=hashlib.sha256(own.read_bytes()).hexdigest()
    p['scope']='independently calibrated fixed local workcell; no per-task manual height input; live depth gate retained'
    return p


def check(reference,pose,root):
    root=Path(root).resolve();source=(root/reference['source_manual_profile']).resolve();source.relative_to(root)
    if (reference.get('kind')!='FIXED_WORKCELL_TABLE_WITH_LIVE_RECHECK'
        or reference.get('physical_full_pose_verified') is not False
        or reference.get('hardware_execution_permitted') is not False
        or hashlib.sha256(source.read_bytes()).hexdigest()!=reference['source_manual_sha256']):
        raise ValueError('workcell calibration source changed')
    if (not 0<reference['maximum_horizontal_shift_m']<=.065
            or not 0<reference['maximum_orientation_change_deg']<=5):raise ValueError('workcell domain widened')
    t=np.asarray(pose,float);anchor=np.asarray(reference['reference_tcp_pose'],float)
    n=np.asarray(reference['normal'],float);d=float(reference['offset_m'])
    if (n.shape!=(3,) or not np.isfinite(n).all() or abs(np.linalg.norm(n)-1)>1e-6 or n[2]<.99
        or not math.isfinite(d) or t.shape!=(4,4) or not np.isfinite(t).all()):raise ValueError('invalid workcell geometry')
    delta=t[:3,3]-anchor[:3,3]
    if (np.linalg.norm(delta-n*(delta@n))>reference['maximum_horizontal_shift_m']
        or Rotation.from_matrix(anchor[:3,:3].T@t[:3,:3]).magnitude()>math.radians(reference['maximum_orientation_change_deg'])):
        raise ValueError('outside calibrated local workcell; do not descend')
    return n,d
