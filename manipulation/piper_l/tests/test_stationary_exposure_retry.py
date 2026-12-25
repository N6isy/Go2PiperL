import math

import numpy as np
import pytest

from piper_l_task.rgbd_pair_policy import (
    exposure_motion,
    STATIONARY_RANGE_RAD,
    MOTOR_STATIONARY_RANGE_RAD,
)


def test_recorded_j6_motor_3lsb_quantization_jitter_is_allowed_when_joints_stationary():
    trace=np.zeros((5,12))
    trace[:,11] = [-1.572,-1.573,-1.574,-1.571,-1.572]
    reason,ranges=exposure_motion(trace)
    assert reason is None
    assert math.degrees(ranges[11])==pytest.approx(.1718873385)
    assert trace[0,11]==trace[-1,11]
    assert not np.any(ranges[:6])


def test_large_motor_range_is_still_rejected_without_calling_it_joint_motion():
    trace=np.zeros((5,12))
    trace[:,11] = [-1.572,-1.573,-1.577,-1.571,-1.572]
    reason,ranges=exposure_motion(trace)
    assert reason=='motor_range_exceeded'
    assert ranges[11] > MOTOR_STATIONARY_RANGE_RAD
    assert not np.any(ranges[:6])


def test_controller_joint_motion_is_not_classified_as_motor_only():
    trace=np.zeros((2,12))
    trace[1,5]=STATIONARY_RANGE_RAD+1e-6
    trace[1,11]=STATIONARY_RANGE_RAD+1e-6
    assert exposure_motion(trace)[0]=='joint_range_exceeded'
