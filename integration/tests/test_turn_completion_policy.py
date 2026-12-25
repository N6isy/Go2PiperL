import math
from pathlib import Path
import pytest
from integration.turn_completion_policy import TurnCompletionGuard, turn_command_rate


def guard():
    return TurnCompletionGuard(0.,math.radians(97.),.08,17.)


def test_recorded_94_6_degrees_at_17_seconds_may_finish_slowly():
    g=guard()
    assert g.timeout==pytest.approx(math.radians(97.)/.08+3.)
    for now,progress in [(1.,5.),(4.,20.),(7.,40.),(10.,65.),(13.,83.),(16.,94.),(17.1,94.6),(19.,96.1)]:
        assert g.stop_reason(now,math.radians(progress)) is None


def test_no_motion_stops_even_before_original_timeout():
    assert guard().stop_reason(4.01,0.)=='stalled'


def test_jitter_or_backtracking_does_not_reset_progress_timer():
    g=guard()
    assert g.stop_reason(1.,math.radians(10.)) is None
    assert g.stop_reason(3.,math.radians(10.2)) is None
    assert g.stop_reason(5.01,math.radians(9.8))=='stalled'


def test_slow_progress_cannot_extend_absolute_budget_forever():
    g=guard()
    assert g.stop_reason(g.timeout+.01,math.radians(95.))=='timeout'


def test_invalid_feedback_is_not_allowed():
    assert guard().stop_reason(1.,math.nan)=='invalid_feedback'
    with pytest.raises(ValueError): TurnCompletionGuard(0.,1.,0.,17.)


def test_near_90_degree_turn_keeps_a_useful_command_but_still_stops_if_stalled():
    remaining = math.radians(97.-90.1)
    assert turn_command_rate(remaining,.08,.20) == pytest.approx(.09634217)
    assert turn_command_rate(remaining,.12,.20) == .12
    g = TurnCompletionGuard(0., math.radians(97.), .12, 25.)
    assert g.timeout == 25.
    assert g.stop_reason(20.,math.radians(90.1)) is None
    assert g.stop_reason(24.01,math.radians(90.1)) == 'stalled'


@pytest.mark.parametrize('remaining', [math.radians(97), math.radians(7),
                                       math.radians(1.1), 0.])
def test_turn_rate_is_within_existing_low_speed_cap(remaining):
    assert .12 <= turn_command_rate(remaining,.12,.20) <= .20


def test_new_turn_parameters_use_coarse_side_staging_and_finite_guards():
    root = Path(__file__).resolve().parents[1]
    script = (root/'run_go2_task_gateway.sh').read_text()
    for token in ('POST_CENTER_TURN_DEGREES="97.0"',
                  'POST_CENTER_TURN_TOLERANCE_DEGREES="7.0"',
                  'POST_CENTER_TURN_YAW_RATE="0.20"',
                  'POST_CENTER_TURN_MIN_YAW_RATE="0.12"',
                  'POST_CENTER_TURN_TIMEOUT="25.0"'):
        assert token in script
    source = (root/'go2_sport_task_gateway.py').read_text()
    assert 'commanded_rate = turn_command_rate(' in source
    assert 'TURN_CONTROL progress=' in source


@pytest.mark.parametrize('remaining,low,high', [(math.nan,.12,.20), (1.,0.,.20),
                                               (1.,.21,.20)])
def test_invalid_turn_command_is_rejected(remaining,low,high):
    with pytest.raises(ValueError):
        turn_command_rate(remaining,low,high)


def test_gateway_still_checks_obstacles_drift_and_exact_tolerance_before_guard():
    source=(Path(__file__).resolve().parents[1]/'go2_sport_task_gateway.py').read_text()
    side=source[source.index('if self.task_phase in ("side_turn_left", "side_turn_right"):'):]
    end=side.index('turn_stop =')
    assert all(token in side[:end] for token in
               ('lidar_cloud_lost_during_turn','lidar_obstacle_entered_turn_sweep',
                'post_center_%s_turn_translation_drift','if remaining <= tolerance:',
                'post_center_turn_wrong_direction'))
