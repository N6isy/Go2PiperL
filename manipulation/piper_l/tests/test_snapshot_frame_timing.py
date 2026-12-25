"""Pure camera timing tests; no SDK, CAN, RealSense or HTTP access."""
import pytest
from piper_l_task.rgbd_pair_policy import validate_snapshot_frame_timing as validate


def test_slow_npz_transfer_is_not_camera_clock_skew():
    # Sensor acquired at 100.0, server received at 100.1, 750ms HTTP transfer.
    r = validate(dict(frame_stamp_s=100.,frame_received_wall_s=100.1),100.85)
    assert r['camera_source_skew_s']==pytest.approx(.1)
    assert r['snapshot_transport_s']==pytest.approx(.75)
    assert r['camera_server_receipt_verified']


def test_real_stale_sensor_source_remains_blocked():
    with pytest.raises(ValueError,match='stale or not host-synchronized'):
        validate(dict(frame_stamp_s=100.,frame_received_wall_s=100.65),100.8)


def test_unverified_future_sensor_clock_is_rejected():
    with pytest.raises(ValueError,match='stale or not host-synchronized'):
        validate(dict(frame_stamp_s=101.,frame_received_wall_s=100.8),101.0)


def test_old_camera_service_keeps_original_half_second_limit():
    with pytest.raises(ValueError,match='stale or not host-synchronized'):
        validate(dict(frame_stamp_s=100.),100.51)
    assert not validate(dict(frame_stamp_s=100.),100.4)['camera_server_receipt_verified']


def test_transfer_and_metadata_integrity_protected():
    with pytest.raises(ValueError,match='transfer wall-clock interval invalid'):
        validate(dict(frame_stamp_s=100.,frame_received_wall_s=100.1),106.)
    with pytest.raises(ValueError,match='transfer wall-clock interval invalid'):
        validate(dict(frame_stamp_s=100.,frame_received_wall_s=100.1),99.)
    with pytest.raises(ValueError,match='non-finite'):
        validate(dict(frame_stamp_s=float('nan'),frame_received_wall_s=100.),100.)


def test_exact_sensor_skew_boundary_unchanged():
    assert validate(dict(frame_stamp_s=100.,frame_received_wall_s=100.5),101.)['camera_source_skew_s']==.5
