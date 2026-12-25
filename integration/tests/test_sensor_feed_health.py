from sensor_feed_health import SensorFeedHealth


def test_distinguishes_live_retransmission_from_fresh_sensor_frame():
    health = SensorFeedHealth()
    health.observe((10, 0), 1000, 1.)
    health.observe((10, 0), 1000, 3.)
    state = health.snapshot(3.)
    assert state['receive_age_s'] == 0
    assert state['unique_age_s'] == 2
    assert state['duplicate_or_older'] == 1
    assert state['max_receive_gap_s'] == 2


def test_missing_and_recovered_feed():
    health = SensorFeedHealth()
    assert health.snapshot(1.)['receive_age_s'] is None
    health.observe((1, 0), 50, 1.)
    health.observe((2, 0), 60, 3.)
    assert health.snapshot(3.5)['unique_age_s'] == .5
    assert health.snapshot(3.5)['points'] == 60
