"""Passive PiPER-L v189 feedback, pinned against pyAgxArm 1.0.0 codecs.

No CAN connection or send function. Every CAN ID has its own receive timestamp.
Kernel wall timestamps are checked before mapping to the monotonic clock.
"""
from dataclasses import dataclass
from collections import deque
import math
import struct
import threading
import time

from .lifecycle import Snapshot

SOURCE_IDS = (0x2A1, 0x2A5, 0x2A6, 0x2A7, *range(0x251, 0x257),
              *range(0x261, 0x267))
GRIPPER_ID = 0x2A8


@dataclass(frozen=True)
class Sample:
    timestamp: float
    values: tuple
    raw: str


def decode(can_id, data):
    """Only standard, eight-byte feedback payloads; radians/metres/seconds."""
    if len(data) != 8:
        raise ValueError('feedback DLC must be 8')
    if can_id == 0x2A1:
        return tuple(data[:6]) + (int.from_bytes(data[6:], 'big'),)
    if can_id in (0x2A5, 0x2A6, 0x2A7):
        return tuple(math.radians(v*.001) for v in struct.unpack('>ii', data))
    if 0x251 <= can_id <= 0x256:
        velocity, current, position = struct.unpack('>hhi', data)
        return position*.001, velocity*.001, current*.001
    if 0x261 <= can_id <= 0x266:
        voltage, driver_temp, motor_temp, flags, current = struct.unpack('>HhbBH', data)
        return voltage*.1, driver_temp, motor_temp, flags, current*.001
    if can_id == GRIPPER_ID:
        value, force, flags, mode = struct.unpack('>ihBB', data)
        if mode not in (0, 1):
            raise ValueError('unreviewed gripper mode')
        return ('angle' if mode else 'width', value*(.001 if mode else .000001),
                force*.001, flags)
    raise ValueError('unsupported feedback ID')


class FeedbackStore:
    """Atomic immutable copies, one writer or many; first fault stays latched."""
    def __init__(self, *, started_mono, started_wall, require_gripper=True,clock_uncertainty_s=0.):
        if not all(math.isfinite(x) for x in (started_mono, started_wall)):
            raise ValueError('finite clock anchors required')
        self.started = started_mono
        self.wall_anchor = started_wall
        if not math.isfinite(clock_uncertainty_s) or not 0<=clock_uncertainty_s<=.0001:
            raise ValueError('bounded measured clock uncertainty required')
        self.clock_uncertainty_s=clock_uncertainty_s
        self.required = SOURCE_IDS + ((GRIPPER_ID,) if require_gripper else ())
        self._lock = threading.Lock()
        self._samples = {}
        self.fault = None
        self.can_recovery_probe = None
        self.last_transport_notice = None
        self._motor_intervals={i:deque() for i in range(0x251,0x257)}

    def fail(self, reason):
        with self._lock:
            if self.fault is None:
                self.fault = str(reason)

    def ingest(self, can_id, data, *, kernel_wall, now_mono, now_wall,
               extended=False, remote=False, error=False, fd=False, received=True,
               receive_clock_uncertainty_s=0.):
        if error:
            # A recovery state notification does not supply robot feedback,
            # clear a previous fault, or relax any freshness/enable checks.
            from .can_transport import recovery_shape
            if (recovery_shape(can_id,data) and self.can_recovery_probe is not None
                    and not (extended or remote or fd) and received):
                try:
                    age=now_wall-kernel_wall
                    if (all(math.isfinite(t) for t in (kernel_wall,now_mono,now_wall))
                            and kernel_wall>=self.wall_anchor and -1e-6<=age<=.3
                            and abs((now_wall-self.wall_anchor)-(now_mono-self.started))<=.05
                            and self.can_recovery_probe() is True):
                        self.last_transport_notice=dict(kind='GS_USB_ERROR_ACTIVE_RECOVERY_CONFIRMED',
                            can_id=can_id,data=bytes(data).hex(),received_mono=now_mono,
                            tx_error_count=data[6],rx_error_count=data[7])
                        return
                except (OSError,ValueError,KeyError,struct.error):
                    pass  # Unknown transport status retains fail-closed behaviour.
            self.fail('CAN error frame')
            return
        if can_id not in SOURCE_IDS + (GRIPPER_ID,):
            return
        try:
            if extended or remote or fd or not received:
                raise ValueError('unexpected CAN frame format/direction')
            if not all(math.isfinite(t) for t in (kernel_wall, now_mono, now_wall)):
                raise ValueError('invalid receive clock')
            if not math.isfinite(receive_clock_uncertainty_s) or not 0<=receive_clock_uncertainty_s<=.0001:
                raise ValueError('invalid measured receive-clock uncertainty')
            if abs((now_wall-self.wall_anchor)-(now_mono-self.started)) > .05:
                raise ValueError('wall clock jumped; restart passive capture')
            timestamp = self.started + (kernel_wall-self.wall_anchor)
            # Epoch floats lose sub-microsecond precision. Allow rounding only,
            # then clamp that numerical future to receipt time (never backlog).
            age_wall=now_wall-kernel_wall
            mapping_error=self.clock_uncertainty_s+receive_clock_uncertainty_s+1e-6
            if (timestamp < self.started or not -1e-6<=age_wall<=.3
                or not -mapping_error<=now_mono-timestamp<=.3):
                raise ValueError('queued/stale/future CAN frame '
                    f'(wall_age_s={age_wall:.9f}, mapped_age_s={now_mono-timestamp:.9f}, clock_budget_s={mapping_error:.9f})')
            timestamp = min(timestamp, now_mono)
            values = decode(can_id, data)
            with self._lock:
                previous = self._samples.get(can_id)
                if previous is not None and timestamp <= previous.timestamp:
                    raise ValueError('per-source timestamp did not advance')
                if can_id in self._motor_intervals and previous is not None:
                    history=self._motor_intervals[can_id]
                    history.append((timestamp,timestamp-previous.timestamp))
                    while history and timestamp-history[0][0]>.2:history.popleft()
                self._samples[can_id] = Sample(timestamp, values, bytes(data).hex())
        except (ValueError, TypeError, struct.error) as exc:
            self.fail(f'{can_id:03X}: {exc}')

    def view(self, now=None):
        with self._lock:
            samples, fault = dict(self._samples), self.fault
            if now is None:
                now = time.monotonic()
            motor_intervals=tuple(max((gap for at,gap in self._motor_intervals[i] if now-at<=.2),default=0.)
                                  for i in range(0x251,0x257))
        missing = [f'{i:03X}' for i in self.required if i not in samples]
        # A concurrent reader can publish after a caller sampled `now`.
        # Ingest already rejects true future kernel timestamps.
        ages = {f'{i:03X}': max(0., now-s.timestamp) for i, s in samples.items()}
        stale = [name for name, age in ages.items()
                 if int(name, 16) in self.required and not 0 <= age <= .3]
        return samples, dict(fault=fault, missing=missing, stale=stale, ages_s=ages,
                             motor_interval_max_s=motor_intervals)

    def snapshot(self, now=None):
        samples, health = self.view(now)
        if health['fault'] or health['missing'] or health['stale']:
            raise ValueError(f'feedback unavailable: {health}')
        status = samples[0x2A1].values
        q = sum((samples[i].values for i in (0x2A5, 0x2A6, 0x2A7)), ())
        motors = [samples[i].values for i in range(0x251, 0x257)]
        flags = [samples[i].values[3] for i in range(0x261, 0x267)]
        return Snapshot(tuple(samples[i].timestamp for i in SOURCE_IDS), q,
                        tuple(m[0] for m in motors), tuple(m[1] for m in motors),
                        tuple(bool(f & 0x40) for f in flags),
                        ctrl_mode=status[0], arm_status=status[1],
                        motion_mode=status[2], teach_status=status[3],
                        driver_fault=any(f & 0xBF for f in flags),
                        joint_fault=bool(status[6]),motor_interval_max_s=health['motor_interval_max_s'],
                        motion_status=status[4])


class FeedbackMonitor:
    """Call from a thread independent of the reader; does not send a stop."""
    def __init__(self, store, *, startup_timeout=3.):
        if not math.isfinite(startup_timeout) or startup_timeout <= 0:
            raise ValueError('positive startup deadline required')
        self.store = store
        self.deadline = store.started+startup_timeout
        self.complete_seen = False
        self.last_now = store.started

    def poll(self, now):
        if not math.isfinite(now) or now < self.last_now:
            self.store.fail('monitor monotonic clock regressed')
        self.last_now = now
        _, health = self.store.view(now)
        if not health['missing']:
            self.complete_seen = True
        if health['stale']:
            self.store.fail('feedback source timeout: '+','.join(health['stale']))
        if health['missing'] and (self.complete_seen or now >= self.deadline):
            self.store.fail('feedback startup timeout: '+','.join(health['missing']))
        return self.store.view(now)[1]
