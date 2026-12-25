"""Operator-specified stationary installation, not completed task acceptance.

The Go2 envelope is conservative nominal geometry. The operator confirmed the
same plate centre/orientation and an additional12..14mm mounting height.
No D1 arm pose, kinematics, hand-eye or controller parameter is reused.
"""
import hashlib,json
from pathlib import Path
import numpy as np


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def obstacles(reference,mount):
    if mount.get('same_plate_centre_and_orientation')is not True:
        raise ValueError('measured mounting transform required for a changed plate centre/orientation')
    lo,hi=map(float,mount['additional_height_interval_m'])
    if not 0<=lo<=hi<=.1:raise ValueError('bounded mounting-height interval required')
    bottom=np.array(reference['body_bounds_go2_base_m']['min'],float)
    top=np.array(reference['body_bounds_go2_base_m']['max'],float)
    z=float(reference['reference_plate_z_in_go2_base_m'])
    padding=float(reference['nominal_model_padding_m'])
    if bottom.shape!=(3,)or top.shape!=(3,)or not np.isfinite([*bottom,*top,z,padding]).all()or np.any(top<=bottom)or not .02<=padding<=.1:
        raise ValueError('invalid conservative body reference')
    bottom=bottom-padding;top=top+padding
    bottom[2]-=z+hi;top[2]-=z+lo
    t=np.eye(4);t[:3,3]=(bottom+top)/2
    return [dict(name='go2_stationary_body_envelope',parent_frame='base_link',
        base_from_box=t.tolist(),dimensions_m=(top-bottom).tolist(),fixed_contacts=['base_link'])]


def require_stationary_scene(config):
    from .go2_runtime import preserved_hashes
    root=Path(config['_root']).resolve()
    if config.get('execution_scope')!='attended_stationary_desktop_cycle':
        raise ValueError('only the attended stationary PiPER desktop cycle is configured')
    scene_path=root/config['stationary_scene']
    if not scene_path.is_file():raise ValueError('Go2实际安装场景尚未配置；不沿用旧桌面场景运动')
    scene=json.loads(scene_path.read_text())
    if(scene.get('kind')!='PIPER_L_GO2_STATIONARY_INSTALLATION'
        or scene.get('preserved_sha256')!=preserved_hashes(root)
        or scene.get('base_mode')!=7):raise ValueError('stationary installation does not match current PiPER parameters')
    for name,expected in scene['source_sha256'].items():
        p=(root/name).resolve();p.relative_to(root)
        if digest(p)!=expected:raise ValueError('installation input changed: '+name)
    reference=json.loads((root/scene['body_reference']).read_text())
    mount=json.loads((root/scene['mount_input']).read_text())
    from .go2_segmented_geometry import bound_candidate
    expected, model=bound_candidate(root)
    camera=json.loads((root/config['camera_profile']).read_text())
    if camera.get('base_obstacles')!=expected or scene.get('base_obstacles')!=expected:
        raise ValueError('active scene differs from hash-bound segmented Go2 geometry')
    names=[x['name'] for x in expected]
    if camera.get('required_base_obstacles')!=names:
        raise ValueError('runtime camera profile does not require all Go2 segments')
    if(scene.get('scene_model')!='GO2_28_SEGMENTED_ATTENDED_TRIAL_V1'
       or scene.get('go2_fixed_pair_exclusions')!=378
       or scene.get('component_count')!=28):
        raise ValueError('unexpected segmented Go2 scene manifest')
    required=[scene['body_reference'],scene['mount_input'],config['camera_profile'],
        'config/go2_leg_pose_stationary.json','config/go2_plate_geometry.json',
        'piper_l_task/go2_segmented_geometry.py','piper_l_task/offline_scene.py',
        'piper_l_task/stationary_installation.py','tools/run_tabletop_planning.py',
        'piper_l_task/table_support.py','tools/prepare_go2_installation_scene.py']
    if any(name not in scene['source_sha256']for name in required):
        raise ValueError('unbound segmented Go2 scene source')
    # This scope is an OPERATOR-ATTENDED FIELD TRIAL, NOT a metrology certificate.
    # Physical mount coordinate verification and spacer CAD remain explicitly
    # unverified. Operator has reported: centered arm, 10mm stand-off,
    # 2mm plate thickness, 240x160mm plate, small fastener spacers.
    # Trial must still use fresh full-path MoveIt checks and robot feedback.
    assumptions=scene.get('attended_trial_operator_assumptions') or {}
    if (scene.get('trial_scope')!='ATTENDED_STATIONARY_SEGMENTED_V1'
        or assumptions.get('arm_base_centered') is not True
        or assumptions.get('plate_dimensions_m')!=[.24,.16,.002]
        or assumptions.get('gap_m')!=.010
        or assumptions.get('small_spacer_fasteners') is not True
        or scene.get('hardware_execution_permitted') is not True):
        raise ValueError('GO2_SEGMENTED_ATTENDED_TRIAL_NOT_ENABLED: refuse motion')
    # Do not misrepresent assumptions as measured registration / spacer CAD.
    if (scene.get('physical_mount_registration_verified') is not False
        or scene.get('spacer_columns_clearance_verified') is not False):
        raise ValueError('unverified physical measurements must remain explicitly false')
    return scene
