import json
import math
from types import SimpleNamespace as NS
import pytest
from docking_feedback_record import sport_feedback_record


def state(yaw=.4):
    return NS(imu_state=NS(rpy=[0.,0.,yaw], quaternion=[math.cos(yaw/2),0.,0.,math.sin(yaw/2)]),
              position=[1.,2.,.3], velocity=[.018,-.002,0.], yaw_speed=.01,
              mode=3, gait_type=1, error_code=2, foot_force=[20,30,40,50],
              stamp=NS(sec=123, nanosec=456))


def test_records_raw_motion_and_matching_orientation_from_one_message():
    sample = state()
    result = sport_feedback_record(sample)
    assert result['sport_position_xyz'] == [1.,2.,.3]
    assert result['sport_velocity_raw_mps'] == [.018,-.002,0.]
    assert result['sport_state_stamp'] == [123,456]
    assert result['sport_quaternion_yaw_rad'] == pytest.approx(.4)
    assert result['sport_yaw_difference_rad'] == pytest.approx(0., abs=1e-12)
    assert result['sport_mode'] == 3 and result['sport_gait_type'] == 1
    assert result['sport_error_code'] == 2
    assert result['sport_foot_force_raw'] == [20,30,40,50]
    assert sample.position == [1.,2.,.3]  # Diagnostics never alter feedback.


def test_wraps_yaw_difference_instead_of_inventing_full_rotation():
    sample = state(math.radians(-179))
    yaw = math.radians(179)
    sample.imu_state.quaternion = [math.cos(yaw/2),0,0,math.sin(yaw/2)]
    assert math.degrees(sport_feedback_record(sample)['sport_yaw_difference_rad']) == pytest.approx(-2.)


def test_bad_feedback_is_explicit_and_json_serializable():
    sample = state()
    sample.imu_state.quaternion = [0,0,0,0]
    sample.velocity[0] = math.nan
    result = sport_feedback_record(sample)
    assert result['sport_quaternion_yaw_rad'] is None
    assert result['sport_yaw_difference_rad'] is None
    assert result['sport_velocity_raw_mps'][0] is None
    json.dumps(result, allow_nan=False)
