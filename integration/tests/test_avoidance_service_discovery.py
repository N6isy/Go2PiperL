from types import SimpleNamespace

import pytest

import diagnose_avoidance_sport_move as module
from diagnose_avoidance_sport_move import Probe


def exercise(monkeypatch, request_count, response_count):
    clock = [0.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(module.rclpy, 'spin_once',
                        lambda *args, **kwargs: clock.__setitem__(0, clock[0] + .05))
    node = SimpleNamespace(
        avoid_pub=SimpleNamespace(get_subscription_count=lambda: request_count(clock[0])),
        count_publishers=lambda topic: response_count(clock[0]),
    )
    return node, clock


def test_request_only_discovery_does_not_authorize_query(monkeypatch):
    node, _ = exercise(monkeypatch, lambda t: 1, lambda t: 0)
    with pytest.raises(RuntimeError, match='response_publishers=0'):
        Probe.wait_service_ready(node, 1.0)


def test_delayed_response_connection_is_waited_for(monkeypatch):
    node, clock = exercise(monkeypatch, lambda t: 1, lambda t: int(t >= .6))
    Probe.wait_service_ready(node, 2.0)
    assert clock[0] >= .9


def test_transient_disconnect_resets_stable_window(monkeypatch):
    node, clock = exercise(monkeypatch, lambda t: 1,
                          lambda t: int(not .1 <= t < .4))
    Probe.wait_service_ready(node, 2.0)
    assert clock[0] >= .7


def test_missing_request_reader_is_reported(monkeypatch):
    node, _ = exercise(monkeypatch, lambda t: 0, lambda t: 1)
    with pytest.raises(RuntimeError, match='request_subscribers=0'):
        Probe.wait_service_ready(node, .5)
