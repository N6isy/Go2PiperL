import math
from types import SimpleNamespace

import pytest

from piper_l_task.sdk_checked_waypoints import raw_increment_errors


def axis5(value):
    return (0., 0., 0., 0., math.radians(value), 0.)


def snapshot(joint, motor):
    return SimpleNamespace(
        joints=axis5(joint),
        motors=axis5(motor),
    )


@pytest.mark.parametrize(
    "previous_joint, expected_error",
    [
        (.467, .4097042204869177),
        (.437, .3797042204869177),
    ],
)
def test_recorded_j5_zero_transition(previous_joint, expected_error):
    current = snapshot(0., math.degrees(-.003))

    errors = raw_increment_errors(
        current,
        axis5(previous_joint),
        axis5(math.degrees(-.002)),
    )

    assert math.degrees(errors[4]) == pytest.approx(
        expected_error, abs=1e-6
    )
    assert max(errors) < math.radians(.5)


def test_controller_motion_with_frozen_motor_detected():
    errors = raw_increment_errors(
        snapshot(10.8, 9.),
        axis5(10.),
        axis5(9.),
    )
    assert max(errors) > math.radians(.5)


def test_motor_motion_with_frozen_controller_detected():
    errors = raw_increment_errors(
        snapshot(10., 9.8),
        axis5(10.),
        axis5(9.),
    )
    assert max(errors) > math.radians(.5)


def test_zero_report_does_not_hide_large_motor_motion():
    errors = raw_increment_errors(
        snapshot(0., .8),
        axis5(0.),
        axis5(0.),
    )
    assert max(errors) > math.radians(.5)


def test_constant_feedback_offset_is_not_motion_disagreement():
    errors = raw_increment_errors(
        snapshot(10.8, 9.8),
        axis5(10.),
        axis5(9.),
    )
    assert max(errors) < 1e-12


def test_true_large_disagreement_during_zero_transition():
    errors = raw_increment_errors(
        snapshot(0., .9),
        axis5(.4),
        axis5(.8),
    )
    assert math.degrees(max(errors)) == pytest.approx(.5)


def test_larger_zero_transition_disagreement_still_detected():
    errors = raw_increment_errors(
        snapshot(0., 1.),
        axis5(.4),
        axis5(.8),
    )
    assert max(errors) > math.radians(.5)
