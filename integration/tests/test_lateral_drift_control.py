import math
from pathlib import Path
import pytest
from lateral_drift_control import lateral_command


@pytest.mark.parametrize('side',[-1,1])
def test_zero_drift_preserves_original_lateral_direction_and_speed(side):
    assert lateral_command(0,0,side,.05)==(0,side*.05,0)


@pytest.mark.parametrize('error',[-.04,.04])
def test_fore_aft_correction_opposes_drift(error):
    vx,vy,wz=lateral_command(error,0,-1,.05)
    assert vx*error<0 and vy==-.05 and wz==0
    assert abs(vx)<=.025


@pytest.mark.parametrize('yaw',[-.1,.1])
def test_yaw_correction_opposes_error_with_bounded_rate(yaw):
    _,vy,wz=lateral_command(0,yaw,-1,.05)
    assert wz*yaw<0 and abs(wz)<=.08 and vy<0


def test_rotate_command_back_to_anchored_frame():
    error,yaw=.02,.04
    vx,vy,_=lateral_command(error,yaw,-1,.05)
    anchored_x=math.cos(yaw)*vx-math.sin(yaw)*vy
    anchored_y=math.sin(yaw)*vx+math.cos(yaw)*vy
    assert anchored_x==pytest.approx(-.5*(error-.005))
    assert anchored_y==pytest.approx(-.05)


def test_deadbands_and_invalid_input():
    assert lateral_command(.004,0,1,.05)==(0,.05,0)
    assert lateral_command(0,math.nan,1,.05)==(0,0,0)
    assert lateral_command(0,0,0,.05)==(0,0,0)


def test_disturbance_simulation_reduces_drift_without_relaxing_guard():
    def simulate(correct):
        forward=progress=yaw=0.
        for _ in range(140):
            vx,vy,wz=lateral_command(forward,yaw,-1,.05) if correct else (0,-.05,0)
            forward+=(math.cos(yaw)*vx-math.sin(yaw)*vy+.015)*.05
            progress+=-(math.sin(yaw)*vx+math.cos(yaw)*vy)*.05
            yaw+=(wz+.015)*.05
            if abs(forward)>.05:return False,forward
            if progress>=.18:return True,forward
        return False,forward
    old_ok,_=simulate(False)
    new_ok,error=simulate(True)
    assert not old_ok and new_ok and abs(error)<.04


def test_gateway_checks_original_guards_before_correction_and_keeps_stage_sizes():
    root=Path(__file__).parents[1]
    source=(root/'go2_sport_task_gateway.py').read_text()
    section=source.split('if self.task_phase == "post_turn_lateral":',1)[1].split('if self.task_phase == "post_lateral_forward":',1)[0]
    assert section.index('post_turn_lateral_forward_drift:')<section.index('command = lateral_command(')
    assert section.index('post_turn_lateral_yaw_drift:')<section.index('command = lateral_command(')
    launcher=(root/'run_go2_task_gateway.sh').read_text()
    for setting in ('POST_TURN_LATERAL_DISTANCE="0.18"',
                    'POST_TURN_LATERAL_MAX_FORWARD_DRIFT="0.05"',
                    'POST_TURN_LATERAL_MAX_YAW_DRIFT_DEGREES="8.0"',
                    'POST_LATERAL_FORWARD_DISTANCE="0.10"',
                    'POST_CENTER_FORWARD_DISTANCE="0.20"'):
        assert setting in launcher
