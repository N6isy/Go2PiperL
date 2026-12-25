"""Fake-port integration and partial-send faults. No SDK or CAN connection."""
import math
import pytest
from piper_l_task.lifecycle import Intent, Lifecycle, Snapshot, State
from piper_l_task.sdk_dispatch import SdkDispatcher, DispatchError, flush_pending

Q = (0., .1, -.1, 0., .3, 0.)


class Port:
    def __init__(self, fail=()):
        self.calls = []
        self.fail = fail

    def call(self, name, *args):
        self.calls.append((name, args))
        if name in self.fail:
            raise OSError('injected send failure')
        return True  # Cached SDK success must not complete a lifecycle phase.

    def set_speed_percent(self, x): return self.call('set_speed_percent', x)
    def set_motion_mode(self, x): return self.call('set_motion_mode', x)
    def move_j(self, x): return self.call('move_j', x)
    def enable(self, x): return self.call('enable', x)
    def reset(self): return self.call('reset')
    def electronic_emergency_stop(self): return self.call('electronic_emergency_stop')


def observe(life, t, enabled=True, mode=1, q=Q):
    life.observe(Snapshot((t,)*16, q, q, (0.,)*6, (enabled,)*6,
                          ctrl_mode=1, motion_mode=mode), t)


def ready():
    life, port = Lifecycle(), Port()
    dispatch = SdkDispatcher(port)
    for t in (1., 1.2, 1.4, 1.6):
        observe(life, t)
        flush_pending(life, dispatch, t)
    assert port.calls == []
    return life, port, dispatch


def test_complete_fake_probe_requires_feedback_and_no_auto_return():
    life, port, dispatch = ready()
    life.prepare_motion(1.6, authorized=True)
    flush_pending(life, dispatch, 1.6)
    assert life.state == State.CONFIGURING
    observe(life, 1.7, mode=255)
    assert len(port.calls) == 2
    for t in (1.8, 2., 2.2, 2.4): observe(life, t)
    assert life.state == State.ARMED
    target = (math.radians(1),)+Q[1:]
    life.request_probe(target, 2.4, authorized=True)
    flush_pending(life, dispatch, 2.4)
    assert life.state == State.MOVING
    for t in (2.5, 2.7, 2.9, 3.1):
        observe(life, t, q=target)
        flush_pending(life, dispatch, t)
    assert life.state == State.ARMED
    assert [x[0] for x in port.calls] == ['set_speed_percent', 'set_motion_mode', 'move_j']
    assert not life.report()['holding_force_verified']


@pytest.mark.parametrize('batch', [
    (Intent('set_speed_percent', 1),),
    (Intent('set_speed_percent', 10), Intent('set_motion_mode', 'j')),
    (Intent('reset'), Intent('move_j', Q)),
    (Intent('move_j', (0.,)*5),),
    (Intent('move_j', (0., -.1, 0., 0., 0., 0.)),),
    (Intent('disable'),), (Intent('enable', True),),
])
def test_reject_whole_bad_batch_before_any_write(batch):
    port = Port()
    with pytest.raises(ValueError): SdkDispatcher(port).submit(batch)
    assert port.calls == []


@pytest.mark.parametrize('failure', ['set_speed_percent', 'set_motion_mode'])
def test_partial_submission_latches_both_layers_and_never_replays(failure):
    life, _, _ = ready()
    port = Port((failure,))
    dispatch = SdkDispatcher(port)
    life.prepare_motion(1.6, authorized=True)
    with pytest.raises(DispatchError): flush_pending(life, dispatch, 1.6)
    assert life.state == State.FAULT and dispatch.failed
    before = list(port.calls)
    flush_pending(life, dispatch, 1.7)
    with pytest.raises(DispatchError): dispatch.submit((Intent('move_j', Q),))
    assert port.calls == before
    assert sum(name == 'electronic_emergency_stop' for name, _ in port.calls) == 1


def test_stop_send_failure_is_reported_not_retried():
    port = Port(('move_j', 'electronic_emergency_stop'))
    dispatch = SdkDispatcher(port)
    with pytest.raises(DispatchError, match='unconfirmed'):
        dispatch.submit((Intent('move_j', Q),))
    with pytest.raises(DispatchError, match='unconfirmed'):
        dispatch.submit((Intent('electronic_emergency_stop'),))
    assert len(port.calls) == 2


@pytest.mark.parametrize('phase', [State.ENABLING, State.CONFIGURING, State.MOVING, State.PAUSING])
def test_feedback_loss_cancels_unsent_command_without_waiting_phase_timeout(phase):
    life, port, dispatch = ready()
    life.prepare_motion(1.6, authorized=True)
    life.drain()
    life.state = phase
    life.intents.append(Intent('move_j', Q))
    flush_pending(life, dispatch, 1.91)
    assert life.state == State.FAULT
    assert [name for name, _ in port.calls] == ['electronic_emergency_stop']
