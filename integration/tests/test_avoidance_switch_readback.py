from unittest.mock import patch

from diagnose_avoidance_sport_move import Probe, AvoidanceReplyTimeout
import pytest


class FakeProbe:
    get_enabled = Probe.get_enabled
    def __init__(self, responses):
        self.responses = iter(responses)
        self.calls = []

    def rpc(self, api_id, payload):
        self.calls.append((api_id, payload))
        response = next(self.responses)
        if isinstance(response, Exception):
            raise response
        return response


def test_switch_get_retries_only_read_only_query():
    fake = FakeProbe([RuntimeError("timeout"), '{"enable": true}'])
    with patch("diagnose_avoidance_sport_move.rclpy.spin_once"):
        assert Probe.get_enabled(fake) is True
    assert fake.calls == [(1002, {}), (1002, {})]


def test_switch_get_stops_after_three_failures():
    fake = FakeProbe([RuntimeError("timeout")] * 3)
    with patch("diagnose_avoidance_sport_move.rclpy.spin_once"):
        try:
            Probe.get_enabled(fake)
        except RuntimeError as error:
            assert "after 3 attempts" in str(error)
        else:
            raise AssertionError("SwitchGet must fail closed")
    assert fake.calls == [(1002, {})] * 3


def test_lost_set_reply_resolved_by_two_readbacks_without_repeated_set():
    fake = FakeProbe([AvoidanceReplyTimeout('lost'), '{"enable": false}', '{"enable": false}'])
    Probe.set_enabled(fake, False)
    assert fake.calls == [(1001, {'enable': False}), (1002, {}), (1002, {})]


def test_lost_reply_mismatch_fails_closed():
    fake = FakeProbe([AvoidanceReplyTimeout('lost'), '{"enable": true}'])
    with pytest.raises(RuntimeError, match='not confirmed'):
        Probe.set_enabled(fake, False)
    assert len(fake.calls) == 2


def test_explicit_rejection_is_not_recovered():
    fake = FakeProbe([RuntimeError('rejected')])
    with pytest.raises(RuntimeError, match='rejected'):
        Probe.set_enabled(fake, False)
    assert len(fake.calls) == 1
