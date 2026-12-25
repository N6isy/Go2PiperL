"""Independent polling watchdog: latch and gate writes, never claim a stop.

The polling thread must be independent of SDK calls. Python cannot cancel a
blocked SDK/CAN call or guarantee physical stopping after CAN/process failure.
"""
import math
import threading
import time


class DeadlineWatchdog:
    def __init__(self, *, started, heartbeat_timeout=.2, call_timeout=.2):
        if not all(math.isfinite(v) for v in (started, heartbeat_timeout, call_timeout)) or min(heartbeat_timeout, call_timeout) <= 0:
            raise ValueError('finite clocks and positive timeouts required')
        self._lock = threading.Lock()
        self._heartbeat = self._last = started
        self.heartbeat_timeout = heartbeat_timeout
        self.call_timeout = call_timeout
        self.active = None
        self.fault = None

    def _poll(self, now):
        if not math.isfinite(now) or now < self._last:
            self.fault = self.fault or 'watchdog monotonic clock regressed'
        self._last = now
        if now-self._heartbeat > self.heartbeat_timeout:
            self.fault = self.fault or 'control heartbeat timeout'
        if self.active and now-self.active[1] > self.call_timeout:
            self.fault = self.fault or 'SDK call timeout: '+self.active[0]
        return self.fault

    def poll(self, now=None):
        with self._lock:
            return self._poll(time.monotonic() if now is None else now)

    def heartbeat(self, now=None):
        with self._lock:
            now = time.monotonic() if now is None else now
            self._poll(now)  # A late heartbeat cannot erase a missed deadline.
            self._heartbeat = now

    def begin(self, name, now=None):
        with self._lock:
            now = time.monotonic() if now is None else now
            self._poll(now)
            if self.fault or self.active:
                raise RuntimeError(self.fault or 'another SDK call is active')
            self.active = name, now

    def end(self, now=None):
        with self._lock:
            now = time.monotonic() if now is None else now
            self._poll(now)
            self.active = None
            if self.fault:
                raise RuntimeError(self.fault)
