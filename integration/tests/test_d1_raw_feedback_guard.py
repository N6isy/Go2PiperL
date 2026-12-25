"""Offline tests: never create a real DDS participant or send arm commands."""
import math
import threading
from types import SimpleNamespace

import pytest

from integration.d1_fixed_wrist_demo import RawFeedbackMonitor


def monitor():
    instance = RawFeedbackMonitor.__new__(RawFeedbackMonitor)
    instance.max_age = 1.
    instance.samples = 0
    instance.last_seen = None
    instance.last_sequence = None
    instance.error = None
    instance.lock = threading.Lock()
    instance.process = SimpleNamespace(poll=lambda: None)
    return instance


def packet(sequence, angles=None, kind=2):
    return RawFeedbackMonitor.packet.pack(
        0x44314350, 2, kind, sequence, 0, 0, 0, 0,
        *(angles if angles is not None else [0.] * 7))


def test_no_raw_data_cannot_pass_even_with_fresh_ros_stamps():
    guard = monitor()
    with pytest.raises(RuntimeError, match='raw feedback unavailable/stale'):
        guard.require_fresh(now=100.)


def test_three_distinct_frames_allow_stationary_arm_but_expire():
    guard = monitor()
    for seq, now in enumerate([10., 10.1, 10.2]):
        guard.record(packet(seq), now)
    guard.require_fresh(now=10.3)
    with pytest.raises(RuntimeError):
        guard.require_fresh(now=11.21)


def test_replayed_and_out_of_order_packets_do_not_refresh_age():
    guard = monitor()
    for seq in range(3):
        guard.record(packet(seq), 10. + seq / 10)
    guard.record(packet(2), 12.)
    guard.record(packet(1), 12.)
    assert guard.samples == 3 and guard.last_seen == 10.2
    with pytest.raises(RuntimeError):
        guard.require_fresh(now=12.)


@pytest.mark.parametrize('data', [b'', b'\x00' * 88, packet(1, kind=1),
                                 packet(1, [math.nan] * 7), packet(1, [361.] * 7)])
def test_invalid_feedback_cannot_create_readiness(data):
    guard = monitor()
    guard.record(data, 1.)
    assert guard.samples == 0


def test_dead_probe_is_not_ready_even_with_recent_samples():
    guard = monitor()
    for seq in range(3):
        guard.record(packet(seq), 10.)
    guard.process.poll = lambda: 1
    with pytest.raises(RuntimeError):
        guard.require_fresh(now=10.1)


def test_probe_is_strictly_feedback_only_and_gates_every_segment():
    from pathlib import Path
    source = (Path(__file__).resolve().parents[1] / 'd1_fixed_wrist_demo.py').read_text()
    assert "'--direction', 'feedback'" in source
    assert "self.sock.bind(('127.0.0.1', 0))" in source
    assert source.index('raw_feedback.wait_ready()') < source.index('state,current,gripper=feedback()')
    assert 'def send_segment(q, speed):\n            raw_feedback.require_fresh()' in source
