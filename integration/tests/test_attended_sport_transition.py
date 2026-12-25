import math

import pytest

from attended_sport_transition import AttendedSportTransition


def sample(g,t,code=0,mode=1,**updates):
    values=dict(age_s=.01,rpy=(0.,0.,0.),quaternion=(1.,0.,0.,0.),
                position=(0.,0.,.31),speed_mps=.01)
    values.update(updates)
    return g.check(t,code,mode,**values)


def starting():
    g=AttendedSportTransition()
    assert sample(g,0.).action=='ready'
    g.motion_request(.01)
    return g


def test_recorded_90ms_mode_lag_is_observe_only_then_walk_and_recover():
    g=starting()
    assert sample(g,.04,2,1).action=='observe'
    assert sample(g,.09,2,1).action=='observe'
    assert sample(g,.131,2,3).action=='transitional'
    assert sample(g,.66,0,3).action=='ready'
    g.stop_request()
    assert sample(g,.8,0,1).action=='ready'


def test_no_blanket_code2_whitelist_or_acceptance_before_first_move():
    g=AttendedSportTransition()
    assert sample(g,0.,2,1).action=='fault'
    g=AttendedSportTransition()
    sample(g,0.)
    assert sample(g,.1,2,3).action=='fault'


@pytest.mark.parametrize('code,mode',[(3,1),(3,3),(2,7),(0,7),(0,6),(2,2)])
def test_other_errors_and_modes_remain_faults(code,mode):
    assert sample(starting(),.1,code,mode).action=='fault'


def test_mode_lag_must_resolve_to_walking_within_200ms():
    g=starting()
    sample(g,.05,2,1)
    assert sample(g,.251,2,1).reason=='startup_mode_lag_timeout'
    g=starting()
    sample(g,.05,2,1)
    assert sample(g,.251,0,3).reason=='startup_mode_lag_timeout'


def test_return_to_balance_alone_does_not_prove_a_successful_start():
    g=starting()
    sample(g,.05,2,1)
    assert sample(g,.1,0,1).action=='observe'
    assert sample(g,.26,0,1).action=='fault'


def test_continuing_move_requests_cannot_extend_episode_or_onset():
    g=starting()
    assert sample(g,.1,2,3).action=='transitional'
    for t in [.4,.8,1.2,1.6,2.]:
        g.motion_request(t)
        assert sample(g,t,2,3).action=='transitional'
    assert sample(g,2.11,2,3).reason=='startup_code2_timeout'
    assert sample(g,2.12,0,1).action=='fault'


def test_late_code2_during_established_motion_is_not_compatibility():
    g=starting()
    sample(g,.4,0,3)
    assert sample(g,.5,2,1).action=='fault'


def test_stop_does_not_clear_episode_deadline():
    g=starting()
    sample(g,.05,2,3)
    g.stop_request()
    g.motion_request(1.)
    assert sample(g,2.06,0,1).reason=='startup_code2_timeout'


@pytest.mark.parametrize('updates',[
    dict(age_s=.51),dict(age_s=-.01),dict(rpy=(.26,0.,0.)),
    dict(rpy=(0.,math.nan,0.)),dict(quaternion=(0.,0.,0.,0.)),
    dict(position=(0.,math.inf,0.)),dict(speed_mps=math.nan),dict(speed_mps=-.1)])
def test_compatibility_never_overrides_invalid_physical_feedback(updates):
    assert sample(starting(),.05,2,1,**updates).action=='fault'


def test_mode1_pending_state_is_low_speed_only():
    assert sample(starting(),.05,2,1,speed_mps=.1).action=='fault'


def test_old_healthy_frame_cannot_authorize_new_transition():
    g=AttendedSportTransition()
    sample(g,0.)
    g.motion_request(1.)
    assert sample(g,1.05,2,3).action=='fault'


def test_modes_can_change_without_error():
    g=starting()
    assert sample(g,.1,0,3).action=='ready'
    g.stop_request()
    assert sample(g,.2,0,1).action=='ready'


def test_audited_mode_blip_within_unrecovered_startup_is_observe_only():
    g=starting()
    assert sample(g,.06,2,3).action=='transitional'
    assert sample(g,.72,2,1,speed_mps=.0775).action=='observe'
    assert sample(g,.773,2,3,speed_mps=.07).action=='transitional'
    assert sample(g,1.32,0,3).action=='ready'
    assert sample(g,1.48,0,1).action=='ready'


def test_walk_blips_cannot_extend_two_second_startup_deadline():
    g=starting()
    sample(g,.05,2,3)
    for t in (.3,.6,.9,1.2,1.5,1.8):
        assert sample(g,t,2,1,speed_mps=.06).action=='observe'
        assert sample(g,t+.05,2,3).action=='transitional'
    assert sample(g,2.06,2,3).reason=='startup_code2_timeout'


def test_blip_is_not_allowed_after_error_free_walk_recovered():
    g=starting()
    sample(g,.05,2,3)
    sample(g,.6,0,3)
    assert sample(g,.7,2,1).action=='fault'


def test_blip_still_has_speed_and_200ms_limits():
    g=starting()
    sample(g,.05,2,3)
    assert sample(g,.6,2,1,speed_mps=.11).action=='fault'
    g=starting()
    sample(g,.05,2,3)
    sample(g,.6,2,1,speed_mps=.07)
    assert sample(g,.81,2,1,speed_mps=.07).reason=='startup_mode_lag_timeout'


def test_recorded_deliberate_segment_stop_resolves_to_healthy_balance_not_walk():
    g=starting()
    sample(g,.05,2,3)
    g.stop_request(1.2)
    assert sample(g,1.74,2,1).action=='observe'
    assert sample(g,1.81,0,1).action=='ready'
    assert g.mode_lag_started is None and g.nonzero_started is None


def test_stop_request_does_not_allow_nonzero_balance_to_persist():
    g=starting()
    sample(g,.05,2,3)
    g.stop_request()
    assert sample(g,.6,2,1).action=='observe'
    assert sample(g,1.06,2,1).reason=='stop_recovery_timeout'


def test_healthy_balance_after_stop_does_not_bypass_invalid_pose():
    g=starting()
    sample(g,.05,2,3)
    g.stop_request()
    assert sample(g,.1,0,1,rpy=(.26,0.,0.)).action=='fault'


def test_stop_recovery_never_requests_motion_or_erases_nonzero_deadline():
    g=starting()
    sample(g,.05,2,3)
    sample(g,1.2,2,3)
    g.stop_request(1.2)
    assert sample(g,1.7,2,1).action=='observe'
    g.stop_request(1.7)
    assert g.stopped_at==1.2
    assert sample(g,1.95,0,1).action=='ready'
    g=starting()
    sample(g,.05,2,3)
    sample(g,1.2,2,3)
    g.stop_request(1.2)
    assert sample(g,2.06,2,1).reason=='startup_code2_timeout'
