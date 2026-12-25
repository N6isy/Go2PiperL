import math
import struct
import threading
import time
import pytest

from piper_l_task.feedback import (FeedbackStore, FeedbackMonitor, SOURCE_IDS,
                                   GRIPPER_ID, decode)
from piper_l_task.watchdog import DeadlineWatchdog
from piper_l_task.sdk_dispatch import SdkDispatcher, DispatchError
from piper_l_task.lifecycle import Intent


def payload(i):
    if i == 0x2A1: return bytes((1, 0, 1, 0, 0, 0, 0, 0))
    if i in (0x2A5, 0x2A6, 0x2A7): return struct.pack('>ii', 1000, -2000)
    if 0x251 <= i <= 0x256: return struct.pack('>hhi', -12, 150, -500)
    if 0x261 <= i <= 0x266: return struct.pack('>HhbBH', 240, 38, 29, 64, 500)
    return struct.pack('>ihBB', 99500, 300, 64, 0)


def feed(store, i, t=10.1, **kwargs):
    store.ingest(i, payload(i), kernel_wall=1000+t-10,
                 now_mono=t, now_wall=1000+t-10, **kwargs)


def full():
    store = FeedbackStore(started_mono=10., started_wall=1000.)
    for i in SOURCE_IDS+(GRIPPER_ID,): feed(store, i)
    return store


def test_snapshot_units_axis_order_and_enable_not_driver_fault():
    s = full().snapshot(10.2)
    assert s.joints == pytest.approx((math.radians(1), math.radians(-2))*3)
    assert s.motors == (-.5,)*6 and s.velocities == (-.012,)*6
    assert s.enabled == (True,)*6 and not s.driver_fault
    assert (s.ctrl_mode, s.motion_mode, s.arm_status) == (1, 1, 0)
    assert len(s.source_times) == 16


def test_motor_packet_continuity_is_measured_by_receiver_not_snapshot_polling():
    store=full()
    for tick in range(1,11):
        for i in range(0x251,0x257):feed(store,i,10.1+tick*.01)
    # No snapshot reader ran during these100ms; raw reception remained10ms.
    s=store.snapshot(10.2)
    assert s.motor_interval_max_s==pytest.approx((.01,)*6,abs=1e-9)


def test_raw_motor_gap_is_retained_even_after_reception_resumes():
    store=full()
    for i in range(0x251,0x257):
        feed(store,i,10.11);feed(store,i,10.16);feed(store,i,10.17)
    assert store.snapshot(10.17).motor_interval_max_s==pytest.approx((.05,)*6,abs=1e-9)


@pytest.mark.parametrize('missing', SOURCE_IDS+(GRIPPER_ID,))
def test_each_source_is_required_even_when_other_frames_keep_arriving(missing):
    store = full()
    monitor = FeedbackMonitor(store)
    monitor.poll(10.2)
    for i in SOURCE_IDS+(GRIPPER_ID,):
        if i != missing: feed(store, i, 10.5)
    report = monitor.poll(10.5)
    assert report['stale'] == [f'{missing:03X}']
    assert 'timeout' in report['fault']
    feed(store, missing, 10.6)
    assert monitor.poll(10.6)['fault'] == report['fault']
    with pytest.raises(ValueError): store.snapshot(10.6)


def test_startup_missing_and_no_fake_zero_snapshot():
    store = FeedbackStore(started_mono=10., started_wall=1000.)
    m = FeedbackMonitor(store)
    assert m.poll(12.9)['fault'] is None
    with pytest.raises(ValueError): store.snapshot(12.9)
    assert 'startup timeout' in m.poll(13.)['fault']


@pytest.mark.parametrize('flags', [dict(extended=True), dict(remote=True), dict(fd=True), dict(received=False)])
def test_reject_nonphysical_feedback_formats(flags):
    store = full()
    feed(store, 0x2A1, 10.2, **flags)
    assert store.fault


@pytest.mark.parametrize('kernel,mono,wall', [
    (999., 10.2, 1000.2), (1000.1, 10.5, 1000.5),
    (1000.3, 10.2, 1000.2), (1000.2, 10.2, 1100.2),
    (float('nan'), 10.2, 1000.2),
])
def test_backlog_future_bad_clocks_never_refresh_source(kernel, mono, wall):
    store = full()
    before = store.view(10.2)[0][0x2A1]
    store.ingest(0x2A1, payload(0x2A1), kernel_wall=kernel, now_mono=mono, now_wall=wall)
    assert store.fault and store.view(10.2)[0][0x2A1] == before


def test_repeated_source_timestamp_and_short_payload_latch():
    store = full()
    feed(store, 0x2A1)
    assert 'did not advance' in store.fault
    store = full()
    store.ingest(0x2A1, b'\x00', kernel_wall=1000.2, now_mono=10.2, now_wall=1000.2)
    assert 'DLC' in store.fault


@pytest.mark.parametrize('bit', [0,1,2,3,4,5,7])
def test_driver_protection_bits_are_faults(bit):
    store = full()
    data = struct.pack('>HhbBH', 240, 38, 29, 64 | (1<<bit), 500)
    store.ingest(0x261, data, kernel_wall=1000.2, now_mono=10.2, now_wall=1000.2)
    assert store.snapshot(10.2).driver_fault


def test_error_frame_unknown_id_and_gripper_mode():
    store = full()
    store.ingest(0x001, b'', kernel_wall=0, now_mono=0, now_wall=0)
    assert not store.fault
    store.ingest(0x001, b'', kernel_wall=0, now_mono=0, now_wall=0, error=True)
    assert store.fault == 'CAN error frame'
    gripper = decode(GRIPPER_ID, payload(GRIPPER_ID))
    assert gripper[0] == 'width' and gripper[1:] == pytest.approx((.0995, .3, 64))
    assert decode(GRIPPER_ID, struct.pack('>ihBB', 12000, 300, 64, 1)) == ('angle', 12., .3, 64)
    with pytest.raises(ValueError): decode(GRIPPER_ID, b'\0'*7+b'\x02')


def test_watchdog_late_heartbeat_cannot_hide_timeout():
    w = DeadlineWatchdog(started=10.)
    w.heartbeat(10.3)
    assert w.poll(10.3) == 'control heartbeat timeout'
    with pytest.raises(RuntimeError): w.begin('move_j', 10.3)


def test_delayed_sdk_call_cannot_release_second_mode_command():
    clock = [10.]
    w = DeadlineWatchdog(started=10., heartbeat_timeout=1., call_timeout=.2)
    calls = []
    class Port:
        def set_speed_percent(self, value):
            calls.append('speed')
            clock[0] = 10.3
        def set_motion_mode(self, value): calls.append('mode')
        def electronic_emergency_stop(self): calls.append('stop')
    d = SdkDispatcher(Port(), watchdog=w, clock=lambda: clock[0])
    with pytest.raises(DispatchError):
        d.submit((Intent('set_speed_percent', 1), Intent('set_motion_mode', 'j')))
    assert calls == ['speed', 'stop'] and 'SDK call timeout' in w.fault


def test_independent_monitor_detects_while_worker_is_blocked():
    entered, release = threading.Event(), threading.Event()
    start = time.monotonic()
    w = DeadlineWatchdog(started=start, heartbeat_timeout=2., call_timeout=.03)
    def blocked():
        w.begin('fake_blocking_send', time.monotonic())
        entered.set()
        release.wait(1.)
    worker = threading.Thread(target=blocked)
    worker.start()
    try:
        assert entered.wait(.5)
        until = time.monotonic()+.5
        while not w.poll(time.monotonic()) and time.monotonic() < until:
            time.sleep(.005)
        assert w.fault == 'SDK call timeout: fake_blocking_send'
        assert worker.is_alive()  # Detection is not cancellation or stopping.
    finally:
        release.set()
        worker.join(.5)


def test_feedback_monitor_runs_when_can_reader_is_blocked():
    # The monitor does not need the receive worker to return or publish again.
    release = threading.Event()
    store = full()
    monitor = FeedbackMonitor(store)
    worker = threading.Thread(target=lambda: release.wait(1.))
    worker.start()
    try:
        assert monitor.poll(10.2)['fault'] is None
        assert monitor.poll(10.5)['fault'].startswith('feedback source timeout')
        assert worker.is_alive()
    finally:
        release.set()
        worker.join(.5)


def test_receiver_exception_is_latched_without_hardware_or_send():
    import importlib.util
    from pathlib import Path
    path = Path(__file__).resolve().parents[1]/'tools'/'monitor_feedback.py'
    spec = importlib.util.spec_from_file_location('passive_monitor_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    class BrokenBus:
        def recv(self, timeout): raise OSError('interface disappeared')
        def send(self, *args): pytest.fail('passive reader must never send')
    from collections import deque
    store = full()
    module.receive_loop(BrokenBus(), store, threading.Event(), deque(maxlen=1), threading.Lock())
    assert 'interface disappeared' in store.fault
