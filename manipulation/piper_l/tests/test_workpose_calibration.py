import math
import numpy as np
import pytest
from piper_l_task.workpose_calibration import POSES, excitation_path, single_axis_path, anchor_consistency
from piper_l_task.calibration import hand_eye, validate_hand_eye
from piper_l_task.model import PiperLModel
from piper_l_task.geometry import xyz_rpy


ANCHOR = np.radians([88.832,116.807,-102.036,1.058,78.807,1.069])


def test_calibration_excites_three_wrist_axes_and_retraces_every_branch():
    path = excitation_path(ANCHOR)
    assert len(path) == 2*len(POSES)
    assert {axis for axis, _, _ in POSES} == {4,5,6}
    for i, (axis, delta, role) in enumerate(POSES):
        goal = np.array(path[2*i])
        assert np.delete(goal-ANCHOR,axis-1) == pytest.approx([0.]*5)
        assert math.degrees(goal[axis-1]-ANCHOR[axis-1]) == pytest.approx(delta)
        assert path[2*i+1] == pytest.approx(ANCHOR)
    assert sum(role=='fit' for _,_,role in POSES)+1 == 9
    assert sum(role=='held_out' for _,_,role in POSES) == 3


@pytest.mark.parametrize('q',[[0.]*6, np.radians([90,116,-102,1,87,1])])
def test_unknown_start_does_not_create_motion_plan(q):
    with pytest.raises(ValueError): excitation_path(q)


def test_single_axis_dense_path_preserves_all_other_joints_and_step_limit():
    goal, dense = single_axis_path(ANCHOR,6,ANCHOR[5]+math.radians(26))
    assert np.max(np.abs(np.diff([ANCHOR.tolist()]+dense,axis=0))) <= math.radians(.5)+1e-12
    assert np.asarray(dense)[:,:5] == pytest.approx(np.tile(ANCHOR[:5],(len(dense),1)))
    assert dense[-1] == goal
    with pytest.raises(ValueError): single_axis_path(ANCHOR,2,ANCHOR[1])
    with pytest.raises(ValueError): single_axis_path(ANCHOR,6,ANCHOR[5]+math.radians(27))


def test_new_pose_design_can_identify_known_hand_eye_without_using_ruler_height():
    model=PiperLModel(flange_from_tcp=np.eye(4))
    truth=xyz_rpy([-.07,.04,.03],[.1,-.2,.3]); fixed=xyz_rpy([.1,.5,.03],[.2,.1,.4])
    fit=[ANCHOR.tolist()]; held=[]
    for q,(axis,delta,role) in zip(excitation_path(ANCHOR)[::2],POSES):
        (fit if role=='fit' else held).append(q)
    def evidence(qs):
        robot=[model.fk(q) for q in qs]
        board=[np.linalg.inv(t@truth)@fixed for t in robot]
        return robot,board
    report=hand_eye(*evidence(fit))
    assert report['residual_pass']
    np.testing.assert_allclose(report['flange_from_camera_optical'],truth,atol=1e-8)
    unseen=validate_hand_eye(*evidence(held),report['flange_from_camera_optical'],report['base_from_board_fit'])
    assert unseen['residual_pass']


def test_anchor_image_check_accounts_for_measured_joint_offset_but_rejects_board_motion():
    import copy
    model=PiperLModel(flange_from_tcp=np.eye(4));H=xyz_rpy([-.07,.04,.03],[.1,-.2,.3])
    board=xyz_rpy([-.07,-.04,.27],[.1,.2,0.]);obj=np.c_[np.mgrid[0:11,0:8].T.reshape(-1,2)*.006,np.zeros(88),np.ones(88)]
    k=dict(fx=913.,fy=913.,cx=634.,cy=378.)
    def sample(q,B):
        xyz=(B@obj.T).T;uv=np.c_[913*xyz[:,0]/xyz[:,2]+634,913*xyz[:,1]/xyz[:,2]+378]
        return dict(joints_rad=list(q),camera_optical_from_board=B.tolist(),image_corners=uv.tolist())
    q=ANCHOR.copy();q[3]+=math.radians(.1);B=np.linalg.inv(model.fk(q)@H)@model.fk(ANCHOR)@H@board
    a=sample(ANCHOR,board);b=sample(q,B)
    report=anchor_consistency(a,b,{'intrinsics':k},H)
    assert report['raw_corner_max_delta_px']>2
    assert report['pose_corrected_corner_max_delta_px']<1e-9
    bad=copy.deepcopy(b);bad['image_corners']=(np.array(b['image_corners'])+[3.,0.]).tolist()
    with pytest.raises(ValueError,match='2px'):anchor_consistency(a,bad,{'intrinsics':k},H)
    bad=copy.deepcopy(b);bad['joints_rad'][3]+=math.radians(.06)
    with pytest.raises(ValueError,match='joint anchor'):anchor_consistency(a,bad,{'intrinsics':k},H)
