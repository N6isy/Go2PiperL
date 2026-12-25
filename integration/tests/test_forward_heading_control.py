"""Pure correction and the actual gateway stage; no ROS/SDK or robot I/O."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from forward_heading_control import forward_heading_command

ROOT = Path(__file__).resolve().parents[1]


def test_zero_error_and_deadband_preserve_existing_straight_command():
    for error in (0., math.radians(.4), math.radians(-.4)):
        assert forward_heading_command(error,.05) == (.05,0.,0.)


@pytest.mark.parametrize('error', [-.05,.05,-1.,1.])
def test_signed_heading_correction_is_bounded_and_never_commands_lateral_motion(error):
    vx,vy,wz = forward_heading_command(error,.05)
    assert vx == .05 and vy == 0.
    assert wz*error < 0 and abs(wz) <= .08


@pytest.mark.parametrize('error,speed,gain,cap', [(math.nan,.05,.8,.08),
    (0.,-.05,.8,.08), (0.,.05,0.,.08), (0.,.05,.8,math.inf)])
def test_invalid_inputs_cannot_produce_motion(error,speed,gain,cap):
    with pytest.raises(ValueError):
        forward_heading_command(error,speed,gain,cap)


def stage():
    source = ROOT/'go2_sport_task_gateway.py'
    tree = ast.parse(source.read_text())
    original = next(n for n in ast.walk(tree)
                    if isinstance(n,ast.FunctionDef) and n.name == '_advance_task')
    branch = next(n for n in original.body if isinstance(n,ast.If)
                  and ast.unparse(n.test) == "self.task_phase == 'post_lateral_forward'")
    function = ast.FunctionDef(name='stage', args=original.args,
                              body=[branch], decorator_list=[], returns=None)
    module = ast.fix_missing_locations(ast.Module(body=[function],type_ignores=[]))
    scope = {'math': math, 'forward_heading_command': forward_heading_command,
             'angle_delta': lambda a,b: math.atan2(math.sin(a-b),math.cos(a-b)),
             'STANDDOWN_API_ID': 1005}
    exec(compile(module,str(source),'exec'),scope)
    return scope['stage']


def node():
    logger = NS(info=Mock(),warn=Mock())
    return NS(task_phase='post_lateral_forward',task_phase_started=0.,
        post_lateral_forward_start_position=(0.,0.), post_lateral_forward_start_yaw=0.,
        latest_position=(.02,0.), latest_yaw=math.radians(2.), latest_lidar_time=1.,
        post_lateral_forward_progress_m=0.,post_lateral_forward_last_log=0.,
        args=NS(post_lateral_forward_timeout=5.,lidar_max_age=.6,
            post_lateral_forward_max_cross_track=.04,post_lateral_forward_max_yaw_drift_degrees=5.,
            post_lateral_forward_distance=.10,post_lateral_forward_speed=.05,
            post_lateral_forward_yaw_gain=.8,post_lateral_forward_correction_max_yaw_rate=.08,
            lidar_emergency_clearance=.06),
        _latch_stop=Mock(), _publish_move=Mock(), _publish_stop=Mock(), _publish_posture=Mock(),
        _lidar_forward_clearance=Mock(return_value=1.),_lidar_sweep_clearance=Mock(return_value=1.),
        get_logger=lambda: logger)


@pytest.mark.parametrize('error', [-2.,2.])
def test_actual_gateway_branch_applies_correction_and_checks_rotation_clearance(error):
    n=node(); n.latest_yaw=math.radians(error)
    stage()(n,1.)
    n._latch_stop.assert_not_called()
    n._publish_move.assert_called_once_with(*forward_heading_command(n.latest_yaw,.05))
    n._lidar_sweep_clearance.assert_called_once_with(-1. if error>0 else 1.,abs(error))
    assert n.post_lateral_forward_yaw_error_rad == n.latest_yaw
    assert n.post_lateral_forward_command[2]*error < 0
    assert 'FORWARD_CONTROL' in n.get_logger().info.call_args.args[0]


@pytest.mark.parametrize('changed,reason', [
    ({'latest_position':None},'sport_state_lost'),
    ({'latest_position':(math.nan,0.)},'invalid_sport_pose'),
    ({'latest_position':(-.03,0.)},'wrong_direction'),
    ({'latest_position':(.02,.041)},'cross_track_drift'),
    ({'latest_position':(.10,0.),'latest_yaw':math.radians(5.2)},'yaw_drift:5.2deg'),
    ({'latest_lidar_time':0.},'lidar_cloud_lost'),
    ({'task_phase_started':-5.},'timeout'),
])
def test_actual_gateway_preserves_guards_before_correction_and_completion(changed,reason):
    n=node()
    for key,value in changed.items(): setattr(n,key,value)
    stage()(n,1.)
    assert reason in n._latch_stop.call_args.args[0]
    n._publish_move.assert_not_called()
    n._publish_posture.assert_not_called()


@pytest.mark.parametrize('kind,clearance', [('forward',None),('forward',.05),
                                          ('rotation',None),('rotation',.05)])
def test_correction_does_not_bypass_forward_or_rotation_obstacles(kind,clearance):
    n=node()
    (n._lidar_forward_clearance if kind=='forward' else n._lidar_sweep_clearance).return_value=clearance
    stage()(n,1.)
    assert 'lidar_obstacle' in n._latch_stop.call_args.args[0]
    n._publish_move.assert_not_called()
    n._publish_posture.assert_not_called()


def test_fixed_distance_completion_stops_before_posture_and_never_corrects_after_arrival():
    n=node(); n.latest_position=(.10,0.)
    stage()(n,1.)
    assert n.task_phase == 'lying_down'
    assert n._publish_stop.call_count == 3
    n._publish_posture.assert_called_once_with(1005)
    n._publish_move.assert_not_called()


@pytest.mark.parametrize('direction', [-1.,1.])
def test_synthetic_disturbance_comparison_does_not_relax_the_five_degree_guard(direction):
    def simulate(corrected):
        x=y=yaw=0.
        for _ in range(100):
            vx,_,wz = forward_heading_command(yaw,.05) if corrected else (.05,0.,0.)
            x += math.cos(yaw)*vx*.05
            y += math.sin(yaw)*vx*.05
            yaw += (wz+direction*math.radians(2.6))*.05
            if abs(yaw)>math.radians(5.) or abs(y)>.04:
                return False,x,yaw
            if x>=.10:
                return True,x,yaw
        return False,x,yaw
    assert not simulate(False)[0]
    ok,distance,yaw = simulate(True)
    assert ok and distance>=.10 and abs(yaw)<math.radians(5.)


def test_launcher_explicit_settings_and_gateway_validation_are_wired():
    script=(ROOT/'run_go2_task_gateway.sh').read_text()
    for value in ('POST_LATERAL_FORWARD_DISTANCE="0.10"',
                  'POST_LATERAL_FORWARD_SPEED="0.05"',
                  'POST_LATERAL_FORWARD_MAX_CROSS_TRACK="0.04"',
                  'POST_LATERAL_FORWARD_MAX_YAW_DRIFT_DEGREES="5.0"',
                  'POST_LATERAL_FORWARD_YAW_GAIN="0.8"',
                  'POST_LATERAL_FORWARD_CORRECTION_MAX_YAW_RATE="0.08"'):
        assert value in script
    assert '--post-lateral-forward-yaw-gain "$POST_LATERAL_FORWARD_YAW_GAIN"' in script
    assert '--post-lateral-forward-correction-max-yaw-rate "$POST_LATERAL_FORWARD_CORRECTION_MAX_YAW_RATE"' in script
    source=(ROOT/'go2_sport_task_gateway.py').read_text()
    assert 'post_lateral_forward_correction_max_yaw_rate > min(0.08, args.max_yaw_rate)' in source
