import pytest
from piper_l_task.rgbd_pair_policy import PairingGuard


def test_usb2_history_covers_original_exposure_and_stationarity_limits():
    from piper_l_task.rgbd_pair_policy import stationary_history_span
    assert stationary_history_span({'stream':{'fps':6}})==.9
    assert stationary_history_span({'stream':{'fps':30}})==.4
    assert stationary_history_span({})==.4
    with pytest.raises(ValueError):stationary_history_span({'stream':{'fps':0}})


def test_one_lost_frame_is_rejected_then_valid_stream_continues():
    p=PairingGuard(0.)
    assert p.accept(100.,100.,'global','global',.1)
    assert not p.accept(100.033,100.,'global','global',.2)
    assert p.accept(100.066,100.066,'global','global',.3)
    assert p.rejected==1 and p.last_good==.3


def test_continuous_bad_pairing_cannot_keep_a_stale_preview_alive():
    p=PairingGuard(0.)
    assert not p.accept(100.,99.,'global','global',.1)
    with pytest.raises(RuntimeError):p.accept(102.,101.,'global','global',2.)


def test_duplicate_or_mismatched_domain_frames_never_refresh_last_good():
    p=PairingGuard(0.)
    assert p.accept(100.,100.,'global','global',.1)
    assert not p.accept(100.,100.,'global','global',.5)
    assert not p.accept(101.,101.,'global','hardware',1.)
    assert p.last_good==.1


def test_d1_usb2_phase_requires_two_distinct_frame_pairs(monkeypatch):
    from pathlib import Path
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[3]/'src/d1_manipulation/python'))
    from piper_l_task.rgbd_pair_policy import D1CapturePairing
    parameters=dict(sync_tolerance_s=.05,phase_pairing_tolerance_s=.20,
        phase_pairing_arrival_tolerance_s=.10,phase_pairing_min_pairs=2,
        phase_pairing_consistency_s=.025,fresh_frame_timeout_s=5.)
    class Frame:
        def __init__(self,t):self.t=t
        def get_timestamp(self):return self.t*1000
        def get_frame_timestamp_domain(self):return 'global_time'
    p=D1CapturePairing(0.,parameters)
    color,depth=Frame(100.),Frame(99.834)
    assert p.select(color,depth,.1)is None
    assert p.select(color,depth,.11)is None
    color,depth=Frame(100.25),Frame(100.084)
    assert p.select(color,depth,.35)==(color,depth)
    assert p.evidence['mode']=='stable_phase'
    assert p.evidence['stationary_arm_verified']is False
