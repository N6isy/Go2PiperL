from dataclasses import replace
from itertools import permutations
import json
from pathlib import Path

import numpy as np
import pytest

from piper_l_task.calibration import pivot_tcp, register_mount, hand_eye, solve_request, validate_hand_eye
from piper_l_task.execution_checks import EndpointMonitor, JointSample, validate_trajectory
from piper_l_task.geometry import xyz_rpy
from piper_l_task.interface_contract import JOINT_NAMES
from piper_l_task.preparation import asset_inventory, main
from piper_l_task.rgbd_record import backproject_record
from piper_l_task.strategies import ObjectGeometry
from piper_l_task.workflow import MockBackend, TaskRunner, TaskFault

ROOT = Path(__file__).parents[1]
GOAL = [0., 1., -1., 0., .2, 0.]


def robot_poses():
    rng = np.random.default_rng(42)
    return [xyz_rpy(rng.uniform(-.3, .3, 3), rng.uniform(-1., 1., 3)) for _ in range(16)]


def test_pivot_recovers_tcp_translation_without_inventing_tcp_axes():
    ts = robot_poses()
    tcp, pivot = np.array([.01, .02, .15]), np.array([.4, .1, .1])
    for t in ts:
        t[:3, 3] = pivot-t[:3, :3] @ tcp
    report = pivot_tcp(ts)
    np.testing.assert_allclose(report['flange_to_tcp_translation_m'], tcp, atol=1e-10)
    assert report['residual_pass'] and report['tcp_rotation_still_required']
    assert not report['auto_applied'] and not report['hardware_verified']


def test_pivot_degenerate_motion_rejected():
    with pytest.raises(ValueError, match='degenerate'):
        pivot_tcp([np.eye(4)]*8)


def test_mount_registration_and_bad_landmarks():
    points = np.array([[0,0,0], [.2,0,0], [0,.2,0], [0,0,.1], [.1,.2,.1]])
    t = xyz_rpy([.03, .01, .11], [.1, -.2, .05])
    target = (t[:3,:3] @ points.T).T+t[:3,3]
    result = register_mount(points, target)
    np.testing.assert_allclose(result['go2_from_arm'], t, atol=1e-10)
    target[-1] += .03
    assert not register_mount(points, target)['residual_pass']
    with pytest.raises(ValueError, match='collinear'):
        register_mount(np.zeros((5,3)), np.zeros((5,3)))


def test_hand_eye_transform_direction_and_fixed_board_residual():
    robot = robot_poses()
    extrinsic = xyz_rpy([.05, -.02, .08], [.2, -.3, .1])
    board = xyz_rpy([.4, .3, .2], [.1, .2, .3])
    observed = [np.linalg.inv(t @ extrinsic) @ board for t in robot]
    result = hand_eye(robot, observed)
    np.testing.assert_allclose(result['flange_from_camera_optical'], extrinsic, atol=1e-8)
    assert result['residual_pass'] and result['held_out_validation_required']
    # New poses, same stationary board, no refitting of the reference.
    withheld = [xyz_rpy([.2,.1,.2], [a,.2,-a]) for a in (.1,.3,.6)]
    observations = [np.linalg.inv(t @ extrinsic) @ board for t in withheld]
    assert validate_hand_eye(withheld, observations, extrinsic, result['base_from_board_fit'])['residual_pass']
    wrong = extrinsic.copy();wrong[0,3] += .03
    assert not validate_hand_eye(withheld, observations, wrong, result['base_from_board_fit'])['residual_pass']
    observed[-1][:3,3] += .05
    assert not hand_eye(robot, observed)['residual_pass']
    with pytest.raises(ValueError, match='diverse'):
        hand_eye([np.eye(4)]*8, [np.eye(4)]*8)


@pytest.mark.parametrize('payload', [{}, {'schema_version':1, 'units':'mm_deg', 'kind':'mount'}])
def test_calibration_units_explicit(payload):
    with pytest.raises(ValueError):
        solve_request(payload)


def trajectory():
    return {'joint_names': list(JOINT_NAMES), 'points': [
        {'positions':list(GOAL), 'time_from_start_s':0.},
        {'positions':[.02,1.,-1.,0.,.2,0.], 'time_from_start_s':1.}]}


def test_trajectory_check_not_a_collision_or_hardware_authorization():
    report = validate_trajectory(trajectory())
    assert report['valid_numeric_trajectory']
    assert not report['collision_checked'] and not report['hardware_execution_permitted']


@pytest.mark.parametrize('change', ['jump', 'velocity', 'nan', 'names', 'time', 'derivative'])
def test_bad_trajectory_rejected(change):
    t = trajectory()
    if change == 'jump':t['points'][1]['positions'][0] = .5
    if change == 'velocity':t['points'][1]['time_from_start_s'] = .001
    if change == 'nan':t['points'][0]['positions'][0] = float('nan')
    if change == 'names':t['joint_names'][0] = 'Joint0'
    if change == 'time':t['points'][1]['time_from_start_s'] = 0
    if change == 'derivative':t['points'][1]['velocities'] = [99.]*6
    with pytest.raises(ValueError):validate_trajectory(t)


def sample(index, t, **kwargs):
    return JointSample(index, t, t, JOINT_NAMES, tuple(GOAL), **kwargs)


def test_endpoint_needs_dwell_and_fresh_source_not_action_ack():
    monitor = EndpointMonitor(GOAL)
    assert not monitor.update(sample(1,1.), 1.01)
    assert not monitor.update(sample(2,1.2), 1.21)
    assert monitor.update(sample(3,1.31), 1.32)
    with pytest.raises(ValueError):monitor.update(sample(3,1.31), 1.33)
    assert monitor.inside_since is None


def test_feedback_gaps_and_endpoint_error_reset_dwell():
    monitor = EndpointMonitor(GOAL)
    monitor.update(sample(1,1.), 1.)
    assert not monitor.update(sample(2,2.), 2.)
    wrong = list(GOAL);wrong[0] += .1
    assert not monitor.update(replace(sample(3,2.2), positions=tuple(wrong)), 2.2)
    assert not monitor.update(sample(4,2.3), 2.3)
    with pytest.raises(ValueError):monitor.update(sample(5,2.4,controller_fault=True), 2.4)


def record(tmp_path):
    path = tmp_path/'pair.npz'
    np.savez(path, color_bgr=np.zeros((4,6,3),np.uint8), depth_u16=np.full((4,6),500,np.uint16))
    metadata = {'schema_version':1, 'aligned_to':'color', 'depth_encoding':'uint16',
                'frame_id':'piper_l_camera_color_optical_frame', 'depth_scale_m':.001,
                'color_stamp_s':1., 'depth_stamp_s':1.01,
                'intrinsics':{'width':6,'height':4,'fx':5.,'fy':5.,'cx':3.,'cy':2.,
                              'distortion_model':'none_rectified'}}
    return path, metadata


def test_saved_depth_reprojection_and_pair_validation(tmp_path):
    path, metadata = record(tmp_path)
    result = backproject_record(path, metadata, (4,2))
    np.testing.assert_allclose(result['point_camera_optical_m'], [.1,0,.5])
    assert not result['hardware_execution_permitted']
    metadata['depth_stamp_s'] = 2.
    with pytest.raises(ValueError, match='sync'):backproject_record(path, metadata, (4,2))


@pytest.mark.parametrize('key,value', [('depth_scale_m',0), ('frame_id','base_link'),
                                      ('depth_encoding','jpeg'), ('aligned_to','depth')])
def test_bad_record_metadata(tmp_path,key,value):
    path, metadata = record(tmp_path); metadata[key] = value
    with pytest.raises(ValueError):backproject_record(path, metadata, (3,2))


def test_open_failure_cannot_be_silently_treated_as_grasp_miss():
    class FailedOpen(MockBackend):
        def grip(self, opening_m):return False
    obj = ObjectGeometry(**json.loads((ROOT/'examples/three_objects.json').read_text())['discovery_order'][0])
    backend = FailedOpen()
    with pytest.raises(TaskFault, match='opening not confirmed'):
        TaskRunner(backend).cycle(obj, np.eye(4))
    assert backend.events[-1][0] == 'stop'


@pytest.mark.parametrize('order', list(permutations(range(3))))
@pytest.mark.parametrize('failure_cycle', [0,1,2])
def test_fault_in_any_cycle_preserves_only_completed_ledger(order,failure_cycle):
    objects = [ObjectGeometry(**o) for o in json.loads((ROOT/'examples/three_objects.json').read_text())['discovery_order']]
    class LaterFault(MockBackend):
        def move(self, phase, plans):
            if self.current_class == objects[order[failure_cycle]].class_name and phase == 'carry':
                raise TaskFault('injected later cycle fault')
            return super().move(phase, plans)
    backend = LaterFault(); runner = TaskRunner(backend)
    with pytest.raises(TaskFault):runner.three_cycles([objects[i] for i in order], np.eye(4))
    assert runner.completed == [objects[i].class_name for i in order[:failure_cycle]]
    assert backend.events[-1][0] == 'stop'


def test_inventory_and_cli_refuses_existing_report(tmp_path):
    assert len(asset_inventory()['mesh_hashes_snapshot_not_upstream_verification']) == 11
    output = tmp_path/'existing.json'; output.write_text('user data')
    assert main(['selfcheck','--output',str(output)]) == 1
    assert output.read_text() == 'user data'


@pytest.mark.parametrize('raises', [True, False])
def test_between_cycle_base_handoff_fault_stops_without_losing_completed_class(raises):
    objects = [ObjectGeometry(**o) for o in json.loads((ROOT/'examples/three_objects.json').read_text())['discovery_order']]
    class PatrolFailure(MockBackend):
        def base(self, phase):
            if phase == 'patrol_next':
                if raises:raise TaskFault('patrol backend fault')
                return False
            return super().base(phase)
    backend = PatrolFailure();runner = TaskRunner(backend)
    with pytest.raises(TaskFault):runner.three_cycles(objects, np.eye(4))
    assert runner.completed == [objects[0].class_name]
    assert backend.events[-1][0] == 'stop'
