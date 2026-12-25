import copy
import hashlib
import json
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.top_observation import coarse_hint,camera_candidates,verify_top_arrival


def inputs():
    t=np.eye(4);t[:3,3]=[0,.3,0]
    sample=dict(kind='STATIONARY_TABLETOP_RGBD',max_stationary_range_deg=.01,
        joints_rad=[0]*6,gripper_width_m=.095,camera_stamp_s=100)
    report=dict(base_from_camera_optical=t.tolist(),
        table=dict(normal=[0,0,1],offset_m=0,support_ratio=.8,p95_residual_m=.003),
        status='BLOCKED_NO_EXECUTION',reason='cube is clipped',
        detections=[dict(class_name='yellow_cube',accepted=True,status='depth_verified',
            confidence=.85,position_camera_m=[.02,.03,.26])])
    return sample,report


def test_camera_lever_arm_refinement_preserves_strict_endpoint_thresholds():
    from piper_l_task.model import PiperLModel
    from piper_l_task.top_observation import refine_camera_endpoint
    from piper_l_task.hover_commands import sampled_path
    root=Path(__file__).resolve().parents[1]
    tool=json.loads((root/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    hand=np.array(json.loads((root/'config/hand_eye_20261024.json').read_text())['flange_from_camera_optical'])
    model=PiperLModel(flange_from_tcp=tool)
    # Recorded MoveIt endpoint; the desired pose is generated from geometry,
    # never a production fixed target or an assumed actual hardware position.
    seed=np.radians([81.298,68.88,-66.676,5.56,70.793,-11.039])
    desired=seed+np.radians([.72,.38,-.29,-1.18,.37,.64])
    expected=model.fk(desired)@np.linalg.inv(tool)@hand
    q,evidence=refine_camera_endpoint(model,seed,expected,hand)
    assert evidence['applied']
    assert evidence['before_position_error_m']>.003
    assert evidence['after_position_error_m']<.003
    assert evidence['after_rotation_error_rad']<np.radians(1.5)
    assert evidence['maximum_joint_correction_deg']<=2.
    assert evidence['requires_complete_path_collision_check']
    path=sampled_path(seed,[q])
    assert max(np.max(np.abs(np.asarray(b)-a)) for a,b in zip([seed]+path[:-1],path))<=np.radians(1)+1e-10


def test_camera_refinement_does_not_move_an_already_valid_endpoint():
    from piper_l_task.model import PiperLModel
    from piper_l_task.top_observation import refine_camera_endpoint
    m=PiperLModel(flange_from_tcp=np.eye(4));seed=np.radians([90,70,-60,0,65,0])
    q,result=refine_camera_endpoint(m,seed,m.fk(seed),np.eye(4))
    assert not result['applied'] and np.array_equal(q,seed)


def test_camera_refinement_rejects_a_distant_target_instead_of_jump_or_widening():
    from piper_l_task.model import PiperLModel
    from piper_l_task.top_observation import refine_camera_endpoint
    m=PiperLModel(flange_from_tcp=np.eye(4));seed=np.radians([90,70,-60,0,65,0])
    expected=m.fk(seed);expected[0,3]+=1.
    with pytest.raises(ValueError,match='unchanged'):refine_camera_endpoint(m,seed,expected,np.eye(4))


def test_clipped_cube_can_guide_viewpoint_but_is_never_grasp_geometry():
    s,r=inputs();hint=coarse_hint(s,r)
    assert hint['status']=='VIEWPOINT_HINT_ONLY'
    assert hint['grasp_geometry_valid'] is False and hint['hardware_execution_permitted'] is False
    assert hint['object_geometry']['surface_center_m']==pytest.approx([.02*.025/.26,.3+.03*.025/.26,.05])
    assert hint['uncertainty_radius_m']>=.05
    from piper_l_task.cube_grasp import cube_from_report
    with pytest.raises(ValueError,match='accepted yellow cube'):
        cube_from_report(dict(status='COARSE_VIEW_PROPOSAL_ONLY',target_class='yellow_cube'))


def test_coarse_hint_keeps_original_d1_selected_instance_among_same_class_objects():
    s,r=inputs();r['detections'][0]['instance_id']=1
    second=copy.deepcopy(r['detections'][0]);second.update(instance_id=2,position_camera_m=[.04,.03,.26])
    r['detections'].append(second);r['selected_target_instance_id']=2
    hint=coarse_hint(s,r)
    assert hint['object_geometry']['surface_center_m'][0]==pytest.approx(.04*.025/.26)


def test_camera_top_view_uses_hand_eye_and_tcp_not_old_joint_angles():
    s,r=inputs();hint=coarse_hint(s,r)
    hand=np.eye(4);hand[:3,3]=[-.07,.04,.03]
    tcp=np.eye(4);tcp[2,3]=.1425
    poses=list(camera_candidates(hint,hand,tcp))
    assert len(poses)==48
    top=np.array(hint['observation_target_base_m'])
    for pose in poses:
        camera=np.array(pose['base_from_camera']);target=np.array(pose['target_matrix'])
        assert camera[:3,2]==pytest.approx([0,0,-1])
        assert camera[:3,3]==pytest.approx(top+[0,0,pose['distance_m']])
        assert target@np.linalg.inv(tcp)@hand==pytest.approx(camera)
    moved=copy.deepcopy(hint);moved['object_geometry']['surface_center_m'][0]+=.03
    shifted=next(camera_candidates(moved,hand,tcp))
    assert np.array(shifted['target_matrix'])[:3,3]-np.array(poses[0]['target_matrix'])[:3,3]==pytest.approx([.03,0,0])


def test_oblique_coarse_hint_matches_d1_ray_intersection_not_gravity_projection():
    from scipy.spatial.transform import Rotation
    s,r=inputs();t=np.eye(4)
    t[:3,:3]=Rotation.from_euler('y',25,degrees=True).as_matrix()@np.diag([1.,-1.,-1.])
    t[:3,3]=[0,.3,.3];middle=np.array([.02,.4,.025])
    pc=t[:3,:3].T@(middle-t[:3,3]);r['base_from_camera_optical']=t.tolist()
    r['detections'][0]['position_camera_m']=(pc*1.1).tolist()
    # A side-face depth on the same image ray must not shift the coarse XY.
    hint=coarse_hint(s,r)
    assert hint['object_geometry']['surface_center_m']==pytest.approx(middle+[0,0,.025])
    k=dict(fx=500.,fy=500.,cx=640.,cy=360.,width=1280,height=720)
    r['coarse_mask_center_pixel']=[500*pc[0]/pc[2]+640,500*pc[1]/pc[2]+360]
    meta=dict(intrinsics=k,original_distortion_coefficients=[0]*5)
    assert coarse_hint(s,r,meta)['object_geometry']['surface_center_m']==pytest.approx(middle+[0,0,.025])


@pytest.mark.parametrize('bad',['ambiguous','unverified','bad_table','moving','bad_depth'])
def test_invalid_hint_is_rejected_without_any_control_transport(bad):
    s,r=inputs()
    if bad=='ambiguous':r['detections']*=2
    elif bad=='unverified':r['detections'][0]['accepted']=False
    elif bad=='bad_table':r['table']['p95_residual_m']=.02
    elif bad=='moving':s['max_stationary_range_deg']=1
    else:r['detections'][0]['position_camera_m'][2]=float('nan')
    with pytest.raises(ValueError):coarse_hint(s,r)


def test_resume_requires_measured_top_arrival_and_matching_path_proof(tmp_path):
    manifest=tmp_path/'view.json';check=tmp_path/'collision.json';source=tmp_path/'source.json'
    source.write_text('{}')
    m=dict(operation='D1_MOVE_TOP_OBSERVE',must_reobserve_before_grasp=True,
        gripper_operation=False,grasp_geometry_valid=False,
        source_hashes={'source.json':hashlib.sha256(source.read_bytes()).hexdigest()},
        command_path_collision_check=str(check),camera_stamp_s=100,
        goal_joints_rad=[.1]*6,gripper_width_m=.095)
    manifest.write_text(json.dumps(m))
    c=dict(valid=True,purpose='TABLETOP_HOVER_COMMANDS',
        manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest())
    check.write_text(json.dumps(c))
    s=dict(camera_stamp_s=101,joints_rad=[.1]*6,gripper_width_m=.095)
    verify_top_arrival(manifest,s,tmp_path)
    for replacement in (dict(camera_stamp_s=99),dict(joints_rad=[0]*6),dict(gripper_width_m=.07)):
        with pytest.raises(ValueError):verify_top_arrival(manifest,dict(s,**replacement),tmp_path)
    source.write_text('{"changed":true}')
    with pytest.raises(ValueError,match='changed top-view source'):verify_top_arrival(manifest,s,tmp_path)


def test_live_top_view_is_verified_from_current_calibrated_fk(monkeypatch):
    from piper_l_task.top_observation import verify_live_top_view
    import piper_l_task.tabletop as geometry
    camera=np.eye(4);camera[:3,:3]=np.diag([1.,-1.,-1.])
    monkeypatch.setattr(geometry,'camera_transform',lambda *args:camera)
    assert verify_live_top_view({}, {}, {})==pytest.approx(camera)
    camera[:3,:3]=np.eye(3)
    with pytest.raises(ValueError,match='not a measured top-down'):verify_live_top_view({}, {}, {})


def test_recorded_j5_near_limit_goal_is_rejected_without_widening_arrival_gate():
    from piper_l_task.model import PiperLModel
    from piper_l_task.top_observation import observation_joint_margin
    model=PiperLModel(flange_from_tcp=np.eye(4))
    failed=np.radians([106.2948833,94.1551228,-83.1995731,-20.7869237,89.2397297,106.3158377])
    with pytest.raises(ValueError,match='J5.*boundary'):observation_joint_margin(model,failed)
    interior=failed.copy();interior[4]=np.radians(85)
    assert observation_joint_margin(model,interior)>=2.


@pytest.mark.parametrize('joint,lower',[(0,True),(1,True),(2,False),(4,False),(5,True)])
def test_observation_margin_covers_all_joints_not_only_current_failure(joint,lower):
    from piper_l_task.model import PiperLModel
    from piper_l_task.top_observation import observation_joint_margin
    model=PiperLModel(flange_from_tcp=np.eye(4));q=(model.lower+model.upper)/2
    q[joint]=model.lower[joint]+np.radians(.5)if lower else model.upper[joint]-np.radians(.5)
    with pytest.raises(ValueError,match='boundary'):observation_joint_margin(model,q)
