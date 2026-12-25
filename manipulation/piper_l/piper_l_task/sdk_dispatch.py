"""SDK public-call adapter, tested with injected fake ports only.

No SDK import, connection factory, background thread or hardware entry point.
The caller owns feedback collection and the independent watchdog. A returned
SDK call is only a submission, never evidence of enable/position/holding force.
"""
from .lifecycle import Intent, bounded


class DispatchError(RuntimeError):
    """A command may already have reached the device; never replay the batch."""


def validate_batch(batch):
    batch = tuple(batch)
    if not batch:
        return batch
    names = tuple(item.api for item in batch)
    if names == ('set_speed_percent', 'set_motion_mode'):
        speed, mode = (item.value for item in batch)
        if type(speed) is not int or not 1 <= speed <= 5 or mode != 'j':
            raise ValueError('invalid bounded J-mode preparation')
    elif len(batch) == 1:
        item = batch[0]
        if item.api in ('reset', 'electronic_emergency_stop'):
            if item.value is not None:
                raise ValueError('unexpected argument')
        elif item.api == 'enable':
            if type(item.value) is not int or item.value != 255:
                raise ValueError('only explicit six-axis enable supported')
        elif item.api == 'move_j':
            batch = (Intent('move_j', bounded(item.value)),)
        else:
            raise ValueError('unsupported SDK operation')
    else:
        raise ValueError('targets cannot share a preparation/recovery batch')
    return batch


class SdkDispatcher:
    """Single-owner adapter. Instantiate only with a fake port in this release.

    It is deliberately not a hardware authorization boundary. Lifecycle owns
    authorization and small-probe constraints; this adapter validates API shape.
    Failure permanently closes this instance to ordinary writes. At most one
    best-effort damping stop is attempted, with failure reported explicitly.
    """
    def __init__(self, port, *, watchdog=None, clock=None):
        if (watchdog is None) != (clock is None):
            raise ValueError('watchdog and monotonic clock must be supplied together')
        self.port = port
        self.watchdog = watchdog
        self.clock = clock
        self.failed = False
        self.stop_attempted = False
        self.submitted = []
        self.stop_error = None

    def _invoke(self, item):
        # The watchdog is polled independently by its owner. Check each public
        # API boundary too, so a delayed first call cannot release the next.
        if self.watchdog:
            self.watchdog.begin(item.api, self.clock())
        try:
            if item.api == 'set_speed_percent':
                self.port.set_speed_percent(item.value)
            elif item.api == 'set_motion_mode':
                self.port.set_motion_mode(item.value)
            elif item.api == 'enable':
                self.port.enable(item.value)
            elif item.api == 'reset':
                self.port.reset()
            elif item.api == 'move_j':
                self.port.move_j(list(item.value))
        finally:
            if self.watchdog:
                self.watchdog.end(self.clock())

    def _stop(self):
        if self.stop_attempted:
            return
        self.stop_attempted = True
        try:
            self.port.electronic_emergency_stop()
            self.submitted.append(Intent('electronic_emergency_stop'))
        except Exception as error:
            self.stop_error = repr(error)

    def submit(self, batch):
        # Validate the WHOLE batch before any call. Never dynamic-dispatch an
        # arbitrary name, and never infer completion from the SDK return value.
        batch = validate_batch(batch)
        if not batch:
            return
        if batch == (Intent('electronic_emergency_stop'),):
            self.failed = True
            self._stop()
            if self.stop_error:
                raise DispatchError('stop delivery unconfirmed: '+self.stop_error)
            return
        if self.failed:
            raise DispatchError('dispatcher fault latched; no replay or recovery')
        try:
            for item in batch:
                self._invoke(item)
                self.submitted.append(item)
        except Exception as error:
            self.failed = True
            self._stop()
            detail = 'stop delivery unconfirmed: '+self.stop_error if self.stop_error else 'stop call returned; physical stop unverified'
            raise DispatchError(f'partial submission; never replay; {detail}') from error


def flush_pending(lifecycle, dispatcher, now):
    """Offline integration seam; caller must observe feedback and tick regularly.

    Recheck time BEFORE draining so an expired pending goal is cancelled. This
    synchronous helper is not an independent watchdog for a blocking SDK call.
    """
    lifecycle.tick(now)
    pending = lifecycle.drain()
    try:
        dispatcher.submit(pending)
    except (ValueError, DispatchError):
        if pending:
            lifecycle.emergency_stop(authorized=True)
            # Adapter owns the single best-effort stop on dispatch failure.
            dispatcher.submit(lifecycle.drain())
        raise
