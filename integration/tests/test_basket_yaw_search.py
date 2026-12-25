import math
from basket_yaw_search import BasketYawSearch


def test_right_left_centre_search_never_translates():
    search = BasketYawSearch()
    for now in (0, .1, .2):
        decision = search.update(None, 0, (0, 0), .6, now)
    assert decision.yaw_rate_rps < 0
    assert decision.forward_mps == 0
    search.update(None, math.radians(-20), (0, 0), .6, 3)
    assert search.update(None, math.radians(-20), (0, 0), .6, 4).yaw_rate_rps > 0
    search.update(None, math.radians(20), (0, 0), .6, 10)
    assert search.update(None, math.radians(20), (0, 0), .6, 11).yaw_rate_rps < 0
    search.update(None, 0, (0, 0), .6, 15)
    assert search.completed
    assert search.update(None, 0, (0, 0), .6, 16) is None


def test_reacquisition_stops_once_then_existing_servo_takes_over():
    search = BasketYawSearch()
    for now in (0, .1, .2):
        search.update(None, 0, (0, 0), .6, now)
    decision = search.update(object(), -.1, (0, 0), .6, 1)
    assert decision.forward_mps == decision.yaw_rate_rps == 0
    assert search.update(object(), -.1, (0, 0), .6, 2) is None


def test_no_search_on_missing_or_close_scan_and_drift_timeout_limits():
    for clearance in (None, .29, math.nan):
        search = BasketYawSearch()
        for now in (0, .1, .2):
            decision = search.update(None, 0, (0, 0), clearance, now)
        assert decision.yaw_rate_rps == decision.forward_mps == 0
    for yaw, xy, now in ((0, (.07, 0), 1), (math.radians(30), (0, 0), 1), (0, (0, 0), 26)):
        search = BasketYawSearch()
        for initial in (0, .1, .2):
            search.update(None, 0, (0, 0), .6, initial)
        decision = search.update(None, yaw, xy, .6, now)
        assert search.completed
        assert decision.forward_mps == decision.yaw_rate_rps == 0


def test_wraparound_yaw():
    search = BasketYawSearch()
    for now in (0, .1, .2):
        search.update(None, math.radians(-175), (0, 0), .6, now)
    search.update(None, math.radians(165), (0, 0), .6, 3)
    assert search.leg == 1
