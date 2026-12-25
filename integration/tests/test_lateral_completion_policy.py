"""Replay slow measured progress without ROS or any physical command."""
import math
from pathlib import Path
import pytest
from integration.lateral_completion_policy import LateralCompletionGuard


def guard():
    return LateralCompletionGuard(0.0, 0.18, 0.05, 7.0)


def test_recorded_continuous_lateral_progress_is_not_stopped_at_seven_seconds():
    g = guard()
    assert g.timeout == pytest.approx(14.0)
    # Measured trace from 2026-10-14; later points are synthetic completion.
    for now, progress in [(0.30, .001), (.60, -.001), (1.2, .018),
                          (2.05, .038), (4.7, .076), (5.45, .087),
                          (6.3, .100), (7.05, .110), (9.0, .140),
                          (11.5, .180)]:
        assert g.stop_reason(now, progress) is None


def test_no_motion_stops_before_original_timeout():
    assert guard().stop_reason(4.01, .004) == 'stalled'


def test_noise_and_backtracking_do_not_reset_stall_timer():
    g = guard()
    assert g.stop_reason(1.0, .03) is None
    assert g.stop_reason(3.0, .034) is None
    assert g.stop_reason(5.01, .025) == 'stalled'


def test_net_progress_resets_timer_but_cannot_extend_absolute_budget():
    g = guard()
    assert g.stop_reason(3., .01) is None
    assert g.stop_reason(6., .02) is None
    assert g.stop_reason(9., .03) is None
    assert g.stop_reason(12., .04) is None
    assert g.stop_reason(14.01, .05) == 'timeout'


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_invalid_feedback_stops(value):
    assert guard().stop_reason(1., value) == 'invalid_feedback'
    assert guard().stop_reason(value, .01) == 'invalid_feedback'


@pytest.mark.parametrize('distance,speed,timeout', [(0,.05,7),(.18,0,7),(.18,.05,0),
                                                   (.18,math.nan,7),(-.18,.05,7)])
def test_invalid_configuration_rejected(distance, speed, timeout):
    with pytest.raises(ValueError):
        LateralCompletionGuard(0., distance, speed, timeout)


def test_gateway_uses_fresh_displacement_and_preserves_drift_direction_guards():
    source = (Path(__file__).parents[1] / 'go2_sport_task_gateway.py').read_text()
    section = source.split('if self.task_phase == "post_turn_lateral":', 1)[1].split(
        'if self.task_phase == "post_lateral_forward":', 1)[0]
    before_guard = section[:section.index('lateral_stop =')]
    for token in ('sport_state_lost_during_post_turn_lateral', 'progress = desired_sign',
                  'post_turn_lateral_wrong_direction', 'post_turn_lateral_forward_drift',
                  'post_turn_lateral_yaw_drift', 'decision = policy.step'):
        assert token in before_guard
    assert section.index('lateral_stop =') < section.index('command = lateral_command(')
